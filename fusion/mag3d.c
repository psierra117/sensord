/*
	sensord - Sensor Interface for XCSoar Glide Computer - http://www.openvario.org/
    Copyright (C) 2014-2026  The openvario project
    A detailed list of copyright holders can be found in the file "AUTHORS"

    This program is free software; you can redistribute it and/or
    modify it under the terms of the GNU General Public License
    as published by the Free Software Foundation; either version 3
    of the License, or (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program; if not, see <http://www.gnu.org/licenses/>.
*/


/*
 * 3D magnetometer calibration for the heading filter, see mag3d.h. The
 * calibrator is the one of the Larus firmware (Dr. Klaus Schaefer,
 * GPL-3.0), unchanged in larus/, used through larus_nav.cpp.
 */

#include "mag3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "larus_nav.h"

#define DEG (M_PI / 180.0)
#define M3_RATE_MIN (8.0 * DEG)     // rad/s, circling
#define M3_RATE_END (4.0 * DEG)     // rad/s, circle ended
#define M3_PSI_KNOWN (3.0 * DEG)    // heading of the filter good enough
#define M3_GAIN_MIN 0.6f            // plausible result: diagonal
#define M3_GAIN_MAX 1.6f
#define M3_CROSS_MAX 0.3f           // ... cross coupling
#define M3_OFFSET_MAX 150.0f        // ... offset, uT

void m3_init(t_mag3d *m)
{
	memset(m, 0, sizeof(*m));
	m->enabled = true;
	m->psi_known = (float)M3_PSI_KNOWN;
	larus_mag3d_reset();
}

void m3_set(t_mag3d *m, const float p[12], float field)
{
	memcpy(m->p, p, sizeof(m->p));
	m->field = field;
	m->have = true;
	larus_mag3d_set(p);
	snprintf(m->msg, sizeof(m->msg), "stored calibration in use");
}

/* the earth field the calibration maps to: direction of the model at the
 * position, else the direction the filter learned; strength m->field */
static bool m3_expected_ned(const t_mag3d *m, const t_heading_wind *hw, double ned[3])
{
	double r;
	int k;

	if (hw->earth_have) {
		ned[0] = m->field * cos(hw->earth_incl) * cos(hw->earth_decl);
		ned[1] = m->field * cos(hw->earth_incl) * sin(hw->earth_decl);
		ned[2] = m->field * sin(hw->earth_incl);
		return true;
	}
	r = sqrt(hw->x[HW_MN] * hw->x[HW_MN] + hw->x[HW_ME] * hw->x[HW_ME] + hw->x[HW_MD] * hw->x[HW_MD]);
	if (r < 1.0)
		return false;
	for (k = 0; k < 3; k++)
		ned[k] = hw->x[HW_MN + k] * m->field / r;
	return true;
}

static bool plausible(const float p[12])
{
	int i, k;

	for (i = 0; i < 3; i++) {
		if (!isfinite(p[4 * i]) || fabsf(p[4 * i]) > M3_OFFSET_MAX)
			return false;
		for (k = 0; k < 3; k++) {
			float c = p[4 * i + 1 + k];
			if (!isfinite(c))
				return false;
			if (i == k ? (c < M3_GAIN_MIN || c > M3_GAIN_MAX) : fabsf(c) > M3_CROSS_MAX)
				return false;
		}
	}
	return true;
}

static void calibrate(const t_mag3d *m, const float in[3], float out[3])
{
	int i;

	for (i = 0; i < 3; i++)
		out[i] = m->p[4 * i] + m->p[4 * i + 1] * in[0] + m->p[4 * i + 2] * in[1] + m->p[4 * i + 3] * in[2];
}

static void calculate(t_mag3d *m, t_heading_wind *hw)
{
	double ned[3];
	float p[12];

	m->complete = false;
	m->sectors_seen = 0;
	if (!larus_mag3d_calculate() || !larus_mag3d_get(p))
		return;
	if (!plausible(p)) {
		m->rejected++;
		snprintf(m->msg, sizeof(m->msg), "result not plausible, not used (%u so far)", m->rejected);
		// back to the parameters in use (the calibrator averages with them)
		if (m->have)
			larus_mag3d_set(m->p);
		return;
	}
	memcpy(m->p, p, sizeof(m->p));
	m->have = true;
	m->calcs++;
	m->changed = true;
	m3_expected_ned(m, hw, ned);
	hw_mag_frame_changed(hw, ned);
	snprintf(m->msg, sizeof(m->msg), "new calibration in use (%u in this flight), gains %.2f %.2f %.2f",
		 m->calcs, p[1], p[6], p[11]);
}

void m3_step(t_mag3d *m, t_heading_wind *hw, const float raw[3], float out[3])
{
	double ned[3], body[3], psi;
	float expected[3];
	int k;

	if (m->have)
		calibrate(m, raw, out);
	else
		memcpy(out, raw, 3 * sizeof(float));
	if (!m->enabled || !hw->mag_init || !hw->init)
		return;

	m->circling = fabsf(hw->rate) > (m->circling ? M3_RATE_END : M3_RATE_MIN);
	if (!m->circling) {
		// calculate when the circle has ended: no frame change within it
		if (m->complete)
			calculate(m, hw);
		return;
	}
	if (m->complete || hw->P[HW_PSI][HW_PSI] > m->psi_known * m->psi_known)
		return;
	// the field strength the calibration maps to: the one the filter
	// learned (once; it stays with the parameters)
	if (m->field <= 0.0f) {
		if (hw->mag_state != HW_MAG_ON)
			return;
		m->field = sqrt(hw->x[HW_MN] * hw->x[HW_MN] + hw->x[HW_ME] * hw->x[HW_ME] +
				hw->x[HW_MD] * hw->x[HW_MD]);
		if (m->field < 10.0f || m->field > 100.0f) {
			m->field = 0;
			return;
		}
	}
	if (!m3_expected_ned(m, hw, ned))
		return;
	// the magnetometer heading offset belongs to the sensor: it is in the
	// fitted matrix, so the reference is the true heading
	psi = hw->x[HW_PSI];
	hw_ned_to_body(psi, hw->pitch, hw->roll, ned, body);
	for (k = 0; k < 3; k++)
		expected[k] = body[k];
	if (psi < 0)
		psi += 2 * M_PI;
	m->sectors_seen++;
	if (larus_mag3d_learn(raw, expected, (float)psi, hw->rate > 0, (float)sqrt(hw->P[HW_PSI][HW_PSI])))
		m->complete = true;
}

int m3_prior(t_mag3d *m, t_heading_wind *hw, const t_imu_cal *cal, bool earth, float decl, float incl)
{
	float b[3], field, dm = 0, p[12], ned[3];
	bool vertical = true, have3d = false, flight;

	if (earth)
		hw_set_earth_model(hw, decl, incl);
	flight = imu_cal_mag_flight(cal, b, &field, &dm, p, &have3d);
	if (!flight && !imu_cal_mag(cal, b, &vertical, &field))
		return M3_PRIOR_NONE;
	if (have3d)
		m3_set(m, p, field);
	earth = earth && vertical;
	if (earth) {
		ned[0] = field * cosf(incl) * cosf(decl);
		ned[1] = field * cosf(incl) * sinf(decl);
		ned[2] = field * sinf(incl);
	}
	hw_set_mag_prior(hw, b, vertical, earth ? ned : NULL);
	if (flight)
		hw_set_mag_prior_offset(hw, dm);
	return flight ? M3_PRIOR_FLIGHT : M3_PRIOR_GROUND;
}

bool m3_store(const t_mag3d *m, const t_heading_wind *hw, t_imu_cal *cal)
{
	float b[3], field;
	int k;

	if (hw->mag_state != HW_MAG_ON || hw->P[HW_BX][HW_BX] > 1.5 * 1.5 || hw->P[HW_BY][HW_BY] > 1.5 * 1.5 ||
	    hw->P[HW_BZ][HW_BZ] > 3.0 * 3.0)
		return false;
	for (k = 0; k < 3; k++)
		b[k] = (float)hw->x[HW_BX + k];
	field = (float)sqrt(hw->x[HW_MN] * hw->x[HW_MN] + hw->x[HW_ME] * hw->x[HW_ME] + hw->x[HW_MD] * hw->x[HW_MD]);
	if (field < 10.0f || field > 100.0f)
		return false;
	// with a 3D calibration the earth field is the one it maps to
	if (m->have)
		field = m->field;
	imu_cal_set_mag_flight(cal, b, field, (float)hw->x[HW_DM], m->have ? m->p : NULL);
	return true;
}

bool m3_seed_larus(const t_mag3d *m, const t_heading_wind *hw, const t_imu_cal *cal)
{
	float b[3], field;
	bool vertical;

	// Larus needs the field of the raw sensor: our 3D calibration, else
	// the ground calibration with the vertical part, else our model
	if (m->have)
		return larus_nav_seed_mag3d(m->p, m->field);
	if (imu_cal_mag(cal, b, &vertical, &field) && vertical)
		return larus_nav_seed_mag(b, field);
	if (hw->mag_state == HW_MAG_ON) {
		for (int k = 0; k < 3; k++)
			b[k] = (float)hw->x[HW_BX + k];
		return larus_nav_seed_mag(b, (float)sqrt(hw->x[HW_MN] * hw->x[HW_MN] + hw->x[HW_ME] * hw->x[HW_ME] +
							 hw->x[HW_MD] * hw->x[HW_MD]));
	}
	return false;
}
