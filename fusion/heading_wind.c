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

#include "heading_wind.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define DEG (M_PI / 180.0)

// GNSS: initialise only in flight
#define TAS_MIN 15.0f
#define GS_MIN 8.0f
#define GNSS_GATE 25.0        // chi^2, 2 degrees of freedom
#define MAG_GATE 30.0         // chi^2, 3 degrees of freedom
#define MAG_HEADING_GATE 16.0 // chi^2, 1 degree of freedom
#define TURN_RATE_MIN (4.0 * DEG)  // rad/s, below: straight flight
#define LATENCY_MAX 1.5            // s
#define SIG_LATENCY0 0.3           // s, initial uncertainty of the latency
#define SIG_LATENCY_RW 0.001       // s/sqrt(s)

// convergence limits
#define PSI_KNOWN (6.0 * DEG)
#define HEADING_VALID (10.0 * DEG)
#define WIND_VALID 1.5        // m/s per component
#define WIND_MAX 60.0f        // m/s, above: not sent
#define WIND_GNSS_MAX_AGE 30.0  // s without GNSS (FLARM lost): wind not valid
#define MAG_BIAS_KNOWN 3.0    // uT per horizontal axis
#define MAG_PRIOR_SIG 1.5     // uT, cockpit field from the ground calibration
#define MAG_PRIOR_DM (4.0 * DEG)
#define MAG3D_SIG 1.0         // uT, cockpit field left after a 3D calibration  // heading offset with the ground calibration (mounting)

// low pass time constants for the magnetometer health
#define MAG_ERR_TAU 5.0f
#define MAG_NORM_TAU 5.0f
#define MAG_NORM_MAX 0.25f    // allowed relative deviation of the field strength

static double wrap_pi(double a)
{
	while (a > M_PI) a -= 2 * M_PI;
	while (a < -M_PI) a += 2 * M_PI;
	return a;
}

void hw_init(t_heading_wind *hw)
{
	memset(hw, 0, sizeof(*hw));
	hw->gnss_latency = 0.3f;
	hw->latency_adapt = true;
	hw->sig_gnss = 1.0f;
	hw->sig_psi = 0.002f;
	hw->sig_bpsi = 0.0002f;
	hw->sig_wind = 0.1f;
	hw->sig_mag = 1.5f;
	hw->sig_mag_earth = 0.005f;
	hw->sig_mag_bias = 0.02f;
	hw->sig_mag_heading = 3.0f * DEG;
	hw->sig_dm = 0.0005f;
	hw->sig_earth_dir = 2.0f * DEG;
	hw->dm_turn = 0.2f;
	hw->mag_off_deg = 15.0f;
	hw->mag_on_deg = 5.0f;
	hw->mag_on_time = 30.0f;
	hw->mag_relearn_time = 120.0f;
	hw->use_mag = true;
	hw->mag_state = HW_MAG_NONE;
	hw->mag_norm_lp = 1.0f;
	hc_init(&hw->check_out);
	hc_init(&hw->check_dual);
	hc_init(&hw->check_ext);
	/* a wrong antenna heading costs little to drop (the GNSS vectors and
	 * the gyro carry the heading), a wrong filter heading means no heading
	 * and no wind: the antennas are checked more strictly. Offsets above
	 * about 4 deg the filter rejects sample by sample anyway (chi^2 gate). */
	hw->check_dual.bad_deg = 5.0f;
	hw->check_dual.ok_deg = 3.0f;
}

bool hw_heading_bad(const t_heading_wind *hw)
{
	return hw->check_out.state == HC_BAD;
}

void hw_set_ext_heading(t_heading_wind *hw, float heading)
{
	if (!isfinite(heading)) {
		if (hw->ext_seen)
			hc_init(&hw->check_ext);
		hw->ext_seen = false;
		return;
	}
	hw->ext_heading = heading;
	hw->ext_t = hw->t;
	hw->ext_psi_int = hw->psi_int;
	hw->ext_seen = true;
}

bool hw_ext_heading_bad(const t_heading_wind *hw)
{
	return hw->check_ext.state == HC_BAD;
}

const char *hw_mag_state_name(int state)
{
	switch (state) {
	case HW_MAG_LEARN: return "learning";
	case HW_MAG_ON: return "on";
	case HW_MAG_OFF: return "off";
	default: return "none";
	}
}

void hw_wind_from(const t_heading_wind *hw, float *dir_deg, float *speed_kmh)
{
	double d = atan2(-hw->wind_e, -hw->wind_n) / DEG;

	if (d < 0)
		d += 360.0;
	*dir_deg = (float)d;
	*speed_kmh = (float)(sqrt(hw->wind_n * hw->wind_n + hw->wind_e * hw->wind_e) * 3.6);
}

/*
 * Air velocity (no sideslip) in the heading frame: body velocity
 * (v cos a, 0, v sin a), rotated by roll and pitch; x along the heading,
 * y to the right, horizontal components only.
 */
static void air_heading_frame(float roll, float pitch, float aoa, float tas, float *ax, float *ay)
{
	double vx = tas * cos(aoa), vz = tas * sin(aoa);
	double y1 = -sin(roll) * vz;
	double z1 = cos(roll) * vz;

	*ax = (float)(cos(pitch) * vx + sin(pitch) * z1);
	*ay = (float)y1;
}

static void symmetrize(t_heading_wind *hw)
{
	int i, j;

	for (i = 0; i < HW_NX; i++)
		for (j = i + 1; j < HW_NX; j++)
			hw->P[i][j] = hw->P[j][i] = 0.5 * (hw->P[i][j] + hw->P[j][i]);
}

/*
 * Kalman update with m (<= 3) measurements, diagonal noise R. Only the
 * states with update[i] set (all if NULL) are corrected; the covariance is
 * updated in Joseph form, so it stays consistent for the others. Returns
 * the normalised innovation squared, or -1 if above the gate (no update).
 */
static double kf_update(t_heading_wind *hw, int m, double H[][HW_NX], const double *y, const double *R,
			double gate, const bool *update)
{
	double PHt[HW_NX][3], S[3][3], Si[3][3], K[HW_NX][3], nis = 0;
	double A[HW_NX][HW_NX], AP[HW_NX][HW_NX];
	int i, j, k;

	for (i = 0; i < HW_NX; i++)
		for (j = 0; j < m; j++) {
			PHt[i][j] = 0;
			for (k = 0; k < HW_NX; k++)
				PHt[i][j] += hw->P[i][k] * H[j][k];
		}
	for (i = 0; i < m; i++)
		for (j = 0; j < m; j++) {
			S[i][j] = (i == j) ? R[i] : 0.0;
			for (k = 0; k < HW_NX; k++)
				S[i][j] += H[i][k] * PHt[k][j];
		}

	// inverse of the (symmetric, positive definite) innovation covariance
	if (m == 1) {
		Si[0][0] = 1.0 / S[0][0];
	} else if (m == 2) {
		double d = S[0][0] * S[1][1] - S[0][1] * S[1][0];
		if (fabs(d) < 1e-12)
			return -1;
		Si[0][0] = S[1][1] / d; Si[1][1] = S[0][0] / d;
		Si[0][1] = -S[0][1] / d; Si[1][0] = -S[1][0] / d;
	} else {
		double d = S[0][0] * (S[1][1] * S[2][2] - S[1][2] * S[2][1])
			 - S[0][1] * (S[1][0] * S[2][2] - S[1][2] * S[2][0])
			 + S[0][2] * (S[1][0] * S[2][1] - S[1][1] * S[2][0]);
		if (fabs(d) < 1e-12)
			return -1;
		Si[0][0] = (S[1][1] * S[2][2] - S[1][2] * S[2][1]) / d;
		Si[0][1] = (S[0][2] * S[2][1] - S[0][1] * S[2][2]) / d;
		Si[0][2] = (S[0][1] * S[1][2] - S[0][2] * S[1][1]) / d;
		Si[1][0] = (S[1][2] * S[2][0] - S[1][0] * S[2][2]) / d;
		Si[1][1] = (S[0][0] * S[2][2] - S[0][2] * S[2][0]) / d;
		Si[1][2] = (S[0][2] * S[1][0] - S[0][0] * S[1][2]) / d;
		Si[2][0] = (S[1][0] * S[2][1] - S[1][1] * S[2][0]) / d;
		Si[2][1] = (S[0][1] * S[2][0] - S[0][0] * S[2][1]) / d;
		Si[2][2] = (S[0][0] * S[1][1] - S[0][1] * S[1][0]) / d;
	}

	for (i = 0; i < m; i++)
		for (j = 0; j < m; j++)
			nis += y[i] * Si[i][j] * y[j];
	if (gate > 0 && nis > gate)
		return -1;

	for (i = 0; i < HW_NX; i++)
		for (j = 0; j < m; j++) {
			K[i][j] = 0;
			if (update && !update[i])
				continue;
			for (k = 0; k < m; k++)
				K[i][j] += PHt[i][k] * Si[k][j];
		}
	for (i = 0; i < HW_NX; i++)
		for (j = 0; j < m; j++)
			hw->x[i] += K[i][j] * y[j];

	// Joseph form: P = A P A^T + K R K^T with A = I - K H
	for (i = 0; i < HW_NX; i++)
		for (j = 0; j < HW_NX; j++) {
			A[i][j] = (i == j) ? 1.0 : 0.0;
			for (k = 0; k < m; k++)
				A[i][j] -= K[i][k] * H[k][j];
		}
	for (i = 0; i < HW_NX; i++)
		for (j = 0; j < HW_NX; j++) {
			AP[i][j] = 0;
			for (k = 0; k < HW_NX; k++)
				AP[i][j] += A[i][k] * hw->P[k][j];
		}
	for (i = 0; i < HW_NX; i++)
		for (j = 0; j < HW_NX; j++) {
			double v = 0;
			for (k = 0; k < HW_NX; k++)
				v += AP[i][k] * A[j][k];
			for (k = 0; k < m; k++)
				v += K[i][k] * R[k] * K[j][k];
			hw->P[i][j] = v;
		}
	symmetrize(hw);
	hw->x[HW_PSI] = wrap_pi(hw->x[HW_PSI]);
	return nis;
}

static void update_outputs(t_heading_wind *hw)
{
	double psi = hw->x[HW_PSI];

	if (psi < 0)
		psi += 2 * M_PI;
	hw->heading = (float)psi;
	hw->wind_n = (float)hw->x[HW_WN];
	hw->wind_e = (float)hw->x[HW_WE];
	hw->heading_valid = hw->init && hw->P[HW_PSI][HW_PSI] < HEADING_VALID * HEADING_VALID;
	if (hw->init) {
		bool lost = hw->t - hw->t_gnss >= WIND_GNSS_MAX_AGE;
		if (lost != hw->gnss_lost) {
			hw->gnss_lost = lost;
			fprintf(stderr, "heading/wind: t=%.0f s GNSS %s\n", hw->t,
				lost ? "lost (FLARM?), wind no longer sent, heading from gyro/magnetometer"
				     : "back");
		}
	}
	// without GNSS the wind is only the last measured one: not sent
	hw->wind_valid = hw->init && hw->t - hw->t_gnss < WIND_GNSS_MAX_AGE &&
		hw->P[HW_WN][HW_WN] < WIND_VALID * WIND_VALID &&
		hw->P[HW_WE][HW_WE] < WIND_VALID * WIND_VALID;
	// never send nonsense
	if (!isfinite(hw->wind_n) || !isfinite(hw->wind_e) || hypotf(hw->wind_n, hw->wind_e) > WIND_MAX)
		hw->wind_valid = false;
	if (!isfinite(hw->heading))
		hw->heading_valid = false;
}

void hw_predict(t_heading_wind *hw, float roll, float pitch, float aoa,
		float tas, bool tas_valid, const float gyro_body[3], float dt)
{
	double rate, Q[HW_NX];
	int i, j;

	if (dt <= 0.0f || dt > 0.5f)
		return;

	hw->roll = roll;
	hw->pitch = pitch;
	hw->aoa = aoa;
	hw->tas = tas;
	hw->tas_valid = tas_valid;
	hw->t += dt;

	// heading rate from the body rates (Euler kinematics)
	rate = (sin(roll) * gyro_body[1] + cos(roll) * gyro_body[2]) / fmax(cos(pitch), 0.2);
	hw->psi_int += rate * dt;
	hw->rate = (float)rate;

	// history for the delayed GNSS measurement
	{
		float ax, ay;
		air_heading_frame(roll, pitch, aoa, tas, &ax, &ay);
		hw->hist[hw->hist_pos].t = hw->t;
		hw->hist[hw->hist_pos].psi_int = hw->psi_int;
		hw->hist[hw->hist_pos].ax = ax;
		hw->hist[hw->hist_pos].ay = ay;
		hw->hist[hw->hist_pos].rate = (float)rate;
		hw->hist_pos = (hw->hist_pos + 1) % HW_HIST;
		if (hw->hist_n < HW_HIST)
			hw->hist_n++;
	}

	if (!hw->init)
		return;

	hw->x[HW_PSI] = wrap_pi(hw->x[HW_PSI] + (rate - hw->x[HW_BPSI]) * dt);

	// P = F P F^T + Q, F = I except F[psi][bpsi] = -dt
	for (j = 0; j < HW_NX; j++)
		hw->P[HW_PSI][j] -= dt * hw->P[HW_BPSI][j];
	for (i = 0; i < HW_NX; i++)
		hw->P[i][HW_PSI] -= dt * hw->P[i][HW_BPSI];

	memset(Q, 0, sizeof(Q));
	Q[HW_PSI] = hw->sig_psi * hw->sig_psi * dt;
	Q[HW_BPSI] = hw->sig_bpsi * hw->sig_bpsi * dt;
	Q[HW_WN] = Q[HW_WE] = hw->sig_wind * hw->sig_wind * dt;
	Q[HW_MN] = Q[HW_ME] = Q[HW_MD] = hw->sig_mag_earth * hw->sig_mag_earth * dt;
	Q[HW_BX] = Q[HW_BY] = Q[HW_BZ] = hw->sig_mag_bias * hw->sig_mag_bias * dt;
	Q[HW_LAT] = hw->latency_adapt ? SIG_LATENCY_RW * SIG_LATENCY_RW * dt : 0.0;
	// the magnetometer heading offset changes with the heading
	// (turns only: small yaw motions in turbulence are not counted)
	{
		double turn = fmax(0.0, fabs(rate) - TURN_RATE_MIN);
		Q[HW_DM] = hw->sig_dm * hw->sig_dm * dt + hw->dm_turn * hw->dm_turn * turn * dt;
		if (hw->mag_state == HW_MAG_LEARN)
			hw->mag_turn += turn * dt;
	}
	for (i = 0; i < HW_NX; i++)
		hw->P[i][i] += Q[i];

	update_outputs(hw);
}

/* history entry closest to t (the newest if t is in the future) */
static int hist_find(const t_heading_wind *hw, double t)
{
	int k, best = -1;
	double best_d = 1e9;

	for (k = 0; k < hw->hist_n; k++) {
		int i = (hw->hist_pos - 1 - k + HW_HIST) % HW_HIST;
		double d = fabs(hw->hist[i].t - t);
		if (d < best_d) {
			best_d = d;
			best = i;
		}
		if (hw->hist[i].t < t)
			break;
	}
	return best;
}

int hw_update_gnss(t_heading_wind *hw, float vn, float ve)
{
	double H[2][HW_NX], y[2], R[2], psi_then, c, s, pn, pe, nis;
	int i;

	if (hw->hist_n == 0 || !hw->tas_valid || hw->tas < TAS_MIN)
		return 0;

	i = hist_find(hw, hw->t - (hw->init ? hw->x[HW_LAT] : hw->gnss_latency));
	if (i < 0)
		return 0;

	if (!hw->init) {
		double gs = sqrt(vn * vn + ve * ve);

		if (gs < GS_MIN)
			return 0;
		// assume no wind: the air velocity points along the ground track
		memset(hw->x, 0, sizeof(hw->x));
		memset(hw->P, 0, sizeof(hw->P));
		hw->x[HW_PSI] = wrap_pi(atan2(ve, vn) - atan2(hw->hist[i].ay, hw->hist[i].ax)
					+ (hw->psi_int - hw->hist[i].psi_int));
		hw->P[HW_PSI][HW_PSI] = (40 * DEG) * (40 * DEG);
		hw->P[HW_BPSI][HW_BPSI] = (0.5 * DEG) * (0.5 * DEG);
		hw->P[HW_WN][HW_WN] = hw->P[HW_WE][HW_WE] = 7.0 * 7.0;
		hw->x[HW_LAT] = hw->gnss_latency;
		hw->P[HW_LAT][HW_LAT] = hw->latency_adapt ? SIG_LATENCY0 * SIG_LATENCY0 : 0.0;
		hw->init = true;
		hw->mag_init = false;
		update_outputs(hw);
		return 1;
	}

	// heading at the time of the measurement
	psi_then = hw->x[HW_PSI] - (hw->psi_int - hw->hist[i].psi_int);
	c = cos(psi_then);
	s = sin(psi_then);
	pn = c * hw->hist[i].ax - s * hw->hist[i].ay;
	pe = s * hw->hist[i].ax + c * hw->hist[i].ay;

	memset(H, 0, sizeof(H));
	H[0][HW_PSI] = -pe;
	H[1][HW_PSI] = pn;
	H[0][HW_WN] = 1;
	H[1][HW_WE] = 1;
	// an older measurement sees the heading of rate * dL earlier
	H[0][HW_LAT] = hw->hist[i].rate * pe;
	H[1][HW_LAT] = -hw->hist[i].rate * pn;
	y[0] = vn - (pn + hw->x[HW_WN]);
	y[1] = ve - (pe + hw->x[HW_WE]);
	R[0] = R[1] = hw->sig_gnss * hw->sig_gnss;

	nis = kf_update(hw, 2, H, y, R, GNSS_GATE, NULL);
	if (nis < 0) {
		hw->gnss_rejected++;
		// a run of rejects means the filter is off: start again
		if (++hw->gnss_reject_run >= 20) {
			hw->init = false;
			hw->gnss_reject_run = 0;
			fprintf(stderr, "heading/wind: t=%.0f s GNSS rejected repeatedly, restarting\n", hw->t);
		}
		return 0;
	}
	hw->gnss_reject_run = 0;
	hw->gnss_used++;

	/* check the headings against the GNSS vectors: the filter heading
	 * before this update, and the last heading of two antennas, carried
	 * to the time of the velocity by the gyro */
	{
		double t_then = hw->hist[i].t;
		hc_add(&hw->check_out, t_then, psi_then, hw->hist[i].ax, hw->hist[i].ay, vn, ve);
		if (hw->dual_seen && fabs(hw->dual_t - t_then) <= 0.5)
			hc_add(&hw->check_dual, t_then,
			       hw->dual_heading + (hw->hist[i].psi_int - hw->dual_psi_int),
			       hw->hist[i].ax, hw->hist[i].ay, vn, ve);
		// the other heading is current: carried back by the gyro
		if (hw->ext_seen && fabs(hw->ext_t - t_then) <= 2.0)
			hc_add(&hw->check_ext, t_then,
			       hw->ext_heading + (hw->hist[i].psi_int - hw->ext_psi_int),
			       hw->hist[i].ax, hw->hist[i].ay, vn, ve);
	}
	hw->t_gnss = hw->t;
	hw->x[HW_LAT] = fmax(0.0, fmin(LATENCY_MAX, hw->x[HW_LAT]));
	update_outputs(hw);
	return 1;
}

int hw_update_heading(t_heading_wind *hw, float heading, float latency, float sigma)
{
	double H[1][HW_NX], y, R = (double)sigma * sigma;
	int i;

	if (!hw->init || hw->hist_n == 0)
		return 0;
	i = hist_find(hw, hw->t - latency);
	if (i < 0)
		return 0;
	hw->dual_heading = heading;
	hw->dual_t = hw->hist[i].t;
	hw->dual_psi_int = hw->hist[i].psi_int;
	hw->dual_seen = true;
	// deviates from the GNSS vectors (antenna mounting, wrong fix): not used
	if (hw->check_dual.state == HC_BAD)
		return 0;
	memset(H, 0, sizeof(H));
	H[0][HW_PSI] = 1;
	y = wrap_pi(heading - (hw->x[HW_PSI] - (hw->psi_int - hw->hist[i].psi_int)));
	if (kf_update(hw, 1, H, &y, &R, MAG_HEADING_GATE, NULL) < 0)
		return 0;
	update_outputs(hw);
	return 1;
}

/* R^T(psi, pitch, roll) * v_ned, the body components of a NED vector */
void hw_ned_to_body(double psi, double pitch, double roll, const double v[3], double out[3])
{
	double u0 = cos(psi) * v[0] + sin(psi) * v[1];
	double u1 = -sin(psi) * v[0] + cos(psi) * v[1];
	double u2 = v[2];
	double w0 = cos(pitch) * u0 - sin(pitch) * u2;
	double w2 = sin(pitch) * u0 + cos(pitch) * u2;

	out[0] = w0;
	out[1] = cos(roll) * u1 + sin(roll) * w2;
	out[2] = -sin(roll) * u1 + cos(roll) * w2;
}

/* heading from the corrected magnetometer (rad), and |field| / |earth field| */
static double mag_heading(const t_heading_wind *hw, const float m_body[3], double *ratio)
{
	double mc[3], l0, l1, x1, y1, z1, decl, earth;
	double cr = cos(hw->roll), sr = sin(hw->roll), cp = cos(hw->pitch), sp = sin(hw->pitch);
	int k;

	for (k = 0; k < 3; k++)
		mc[k] = m_body[k] - hw->x[HW_BX + k];
	// level the corrected field: body -> heading frame (Ry(pitch) Rx(roll))
	x1 = mc[0];
	y1 = cr * mc[1] - sr * mc[2];
	z1 = sr * mc[1] + cr * mc[2];
	l0 = cp * x1 + sp * z1;
	l1 = y1;
	decl = atan2(hw->x[HW_ME], hw->x[HW_MN]);
	earth = sqrt(hw->x[HW_MN] * hw->x[HW_MN] + hw->x[HW_ME] * hw->x[HW_ME] + hw->x[HW_MD] * hw->x[HW_MD]);
	*ratio = earth > 1.0 ? sqrt(mc[0] * mc[0] + mc[1] * mc[1] + mc[2] * mc[2]) / earth : 1.0;
	return wrap_pi(decl - atan2(l1, l0));
}

static void set_mag_state(t_heading_wind *hw, int state, const char *why)
{
	hw->mag_state = state;
	hw->mag_timer = 0;
	hw->mag_good_time = 0;
	hw->mag_turn = 0;
	fprintf(stderr, "heading/wind: t=%.0f s magnetometer %s (%s, deviation %.1f deg, field %.0f %%)\n",
		hw->t, hw_mag_state_name(state), why, hw->mag_err_lp / DEG, hw->mag_norm_lp * 100);
}

static void mag_health(t_heading_wind *hw, double err, double ratio, float dt)
{
	bool known = hw->P[HW_PSI][HW_PSI] < PSI_KNOWN * PSI_KNOWN &&
		hw->P[HW_BX][HW_BX] < MAG_BIAS_KNOWN * MAG_BIAS_KNOWN &&
		hw->P[HW_BY][HW_BY] < MAG_BIAS_KNOWN * MAG_BIAS_KNOWN &&
		hw->P[HW_DM][HW_DM] < PSI_KNOWN * PSI_KNOWN;

	hw->mag_err = (float)err;
	hw->mag_timer += dt;
	if (!known) {
		// nothing reliable to compare with
		hw->mag_err_lp = 0;
		hw->mag_norm_lp = 1;
		hw->mag_good_time = 0;
		return;
	}
	hw->mag_err_lp += (float)(wrap_pi(err - hw->mag_err_lp)) * dt / (MAG_ERR_TAU + dt);
	hw->mag_norm_lp += (float)(ratio - hw->mag_norm_lp) * dt / (MAG_NORM_TAU + dt);

	switch (hw->mag_state) {
	case HW_MAG_LEARN:
		// at least one full circle (not with the ground calibration), then consistent
		if ((hw->mag_turn > 2 * M_PI || hw->mag_prior) && fabsf(hw->mag_err_lp) < hw->mag_on_deg * DEG &&
		    fabsf(hw->mag_norm_lp - 1.0f) < 0.5f * MAG_NORM_MAX)
			set_mag_state(hw, HW_MAG_ON, "learned");
		break;
	case HW_MAG_ON:
		if (fabsf(hw->mag_err_lp) > hw->mag_off_deg * DEG)
			set_mag_state(hw, HW_MAG_OFF, "heading deviates from GNSS");
		else if (fabsf(hw->mag_norm_lp - 1.0f) > MAG_NORM_MAX)
			set_mag_state(hw, HW_MAG_OFF, "field strength disturbed");
		break;
	case HW_MAG_OFF:
		if (fabsf(hw->mag_err_lp) < hw->mag_on_deg * DEG &&
		    fabsf(hw->mag_norm_lp - 1.0f) < 0.5f * MAG_NORM_MAX)
			hw->mag_good_time += dt;
		else
			hw->mag_good_time = 0;
		if (hw->mag_good_time > hw->mag_on_time)
			set_mag_state(hw, HW_MAG_ON, "consistent again");
		break;
	default:
		break;
	}
}

/* vector measurement: learns earth field and cockpit field, heading fixed */
static void mag_learn(t_heading_wind *hw, const float m_body[3])
{
	static const bool learn_only[HW_NX] = { false, false, false, false, true, true, true, true, true, true, false, false };
	double H[3][HW_NX], y[3], R[3], pred[3], mned[3];
	double psi = hw->x[HW_PSI];
	int i, k;

	mned[0] = hw->x[HW_MN];
	mned[1] = hw->x[HW_ME];
	mned[2] = hw->x[HW_MD];
	hw_ned_to_body(psi, hw->pitch, hw->roll, mned, pred);

	memset(H, 0, sizeof(H));
	for (k = 0; k < 3; k++) {
		double u[3] = { 0, 0, 0 }, col[3];
		u[k] = 1;
		// ned_to_body is linear in the NED vector: columns of R^T
		hw_ned_to_body(psi, hw->pitch, hw->roll, u, col);
		for (i = 0; i < 3; i++)
			H[i][HW_MN + k] = col[i];
	}
	for (i = 0; i < 3; i++) {
		H[i][HW_BX + i] = 1;
		y[i] = m_body[i] - (pred[i] + hw->x[HW_BX + i]);
		// the heading uncertainty is not corrected here, add it as noise
		R[i] = hw->sig_mag * hw->sig_mag;
	}
	{
		// d(pred)/dpsi * sigma_psi as extra noise
		double d0 = -sin(psi) * mned[0] + cos(psi) * mned[1];
		double d1 = -cos(psi) * mned[0] - sin(psi) * mned[1];
		double e[3], sp2 = hw->P[HW_PSI][HW_PSI];
		e[0] = cos(hw->pitch) * d0;
		e[1] = cos(hw->roll) * d1 + sin(hw->roll) * sin(hw->pitch) * d0;
		e[2] = -sin(hw->roll) * d1 + cos(hw->roll) * sin(hw->pitch) * d0;
		for (i = 0; i < 3; i++)
			R[i] += e[i] * e[i] * sp2;
	}
	if (kf_update(hw, 3, H, y, R, MAG_GATE, learn_only) < 0)
		hw->mag_rejected++;
}

/*
 * Direction of the learned earth field against the earth field model:
 * declination and inclination as two measurements of the field states
 * (with the cockpit field through their correlation). The model error is
 * constant, so it is applied only every EARTH_MODEL_EVERY seconds against
 * the random walk of the field states.
 */
#define EARTH_MODEL_EVERY 10.0f
static void mag_earth_model(t_heading_wind *hw)
{
	static const bool learn_only[HW_NX] = { false, false, false, false, true, true, true, true, true, true, false, false };
	double H[2][HW_NX], y[2], R[2];
	double mn = hw->x[HW_MN], me = hw->x[HW_ME], md = hw->x[HW_MD];
	double h2 = mn * mn + me * me, h = sqrt(h2), r2 = h2 + md * md;

	if (h < 1.0)
		return;
	memset(H, 0, sizeof(H));
	y[0] = wrap_pi(hw->earth_decl - atan2(me, mn));
	H[0][HW_MN] = -me / h2;
	H[0][HW_ME] = mn / h2;
	y[1] = wrap_pi(hw->earth_incl - atan2(md, h));
	H[1][HW_MN] = -md * mn / (h * r2);
	H[1][HW_ME] = -md * me / (h * r2);
	H[1][HW_MD] = h / r2;
	R[0] = R[1] = hw->sig_earth_dir * hw->sig_earth_dir;
	if (kf_update(hw, 2, H, y, R, MAG_GATE, learn_only) < 0)
		hw->mag_rejected++;
}

void hw_set_earth_model(t_heading_wind *hw, float decl, float incl)
{
	hw->earth_have = true;
	hw->earth_decl = decl;
	hw->earth_incl = incl;
}

void hw_set_mag_prior_offset(t_heading_wind *hw, float dm)
{
	hw->mag_prior_dm_set = true;
	hw->mag_prior_dm = dm;
}

void hw_mag_frame_changed(t_heading_wind *hw, const double earth_ned[3])
{
	int i, k;

	if (!hw->mag_init)
		return;
	// the calibrated field is the earth field the calibration was fitted
	// to: no cockpit field and no heading offset left
	for (k = HW_MN; k <= HW_DM; k++)
		for (i = 0; i < HW_NX; i++)
			if (i != k)
				hw->P[k][i] = hw->P[i][k] = 0;
	for (k = 0; k < 3; k++) {
		hw->x[HW_MN + k] = earth_ned[k];
		hw->x[HW_BX + k] = 0;
		hw->P[HW_MN + k][HW_MN + k] = 2.0 * 2.0;
		hw->P[HW_BX + k][HW_BX + k] = MAG3D_SIG * MAG3D_SIG;
	}
	hw->x[HW_DM] = 0;
	hw->P[HW_DM][HW_DM] = MAG_PRIOR_DM * MAG_PRIOR_DM;
}

int hw_update_mag(t_heading_wind *hw, const float m_body[3])
{
	static const bool offset_only[HW_NX] = { false, false, false, false, false, false, false, false, false, false, true, false };
	double H[1][HW_NX], y[1], R[1], ratio, psi_m, err;
	const float dt = 0.1f;
	int i, k;

	if (!hw->use_mag || !hw->init)
		return 0;

	if (!hw->mag_init) {
		// earth field from this sample with the current heading, cockpit
		// field unknown: both are separated while the aircraft turns.
		// With the ground calibration the cockpit field is known.
		double mb[3] = { m_body[0], m_body[1], m_body[2] };
		if (hw->mag_prior)
			for (k = 0; k < 3; k++)
				mb[k] -= hw->mag_prior_bias[k];
		double psi = hw->x[HW_PSI];
		double cr = cos(hw->roll), sr = sin(hw->roll), cp = cos(hw->pitch), sp = sin(hw->pitch);
		double x1 = mb[0], y1 = cr * mb[1] - sr * mb[2], z1 = sr * mb[1] + cr * mb[2];
		double l0 = cp * x1 + sp * z1, l2 = -sp * x1 + cp * z1;

		hw->x[HW_MN] = cos(psi) * l0 - sin(psi) * y1;
		hw->x[HW_ME] = sin(psi) * l0 + cos(psi) * y1;
		hw->x[HW_MD] = l2;
		for (k = HW_MN; k <= HW_DM; k++) {
			hw->x[k] = k >= HW_MN && k <= HW_MD ? hw->x[k] : 0;
			for (i = 0; i < HW_NX; i++)
				hw->P[k][i] = hw->P[i][k] = 0;
			hw->P[k][k] = 20.0 * 20.0;
		}
		if (hw->mag_prior) {
			for (k = 0; k < 3; k++)
				hw->x[HW_BX + k] = hw->mag_prior_bias[k];
			hw->P[HW_BX][HW_BX] = hw->P[HW_BY][HW_BY] = MAG_PRIOR_SIG * MAG_PRIOR_SIG;
			hw->P[HW_BZ][HW_BZ] = hw->mag_prior_vertical ? MAG_PRIOR_SIG * MAG_PRIOR_SIG : 20.0 * 20.0;
			for (k = HW_MN; k <= HW_MD; k++)
				hw->P[k][k] = 3.0 * 3.0;
		}
		if (hw->mag_prior && hw->mag_prior_earth) {
			// absolute: the magnetometer gives the heading at once, the
			// check against the GNSS heading switches it off if wrong
			for (k = 0; k < 3; k++) {
				hw->x[HW_MN + k] = hw->mag_prior_ned[k];
				hw->P[HW_MN + k][HW_MN + k] = 2.0 * 2.0;
			}
			hw->x[HW_DM] = hw->mag_prior_dm_set ? hw->mag_prior_dm : 0;
			hw->P[HW_DM][HW_DM] = MAG_PRIOR_DM * MAG_PRIOR_DM;
			hw->mag_init = true;
			set_mag_state(hw, HW_MAG_ON, "ground calibration");
			return 0;
		}
		hw->P[HW_DM][HW_DM] = M_PI * M_PI;
		hw->mag_init = true;
		hw->mag_state = HW_MAG_LEARN;
		hw->mag_timer = 0;
		hw->mag_turn = 0;
		return 0;
	}

	if (hw->mag_state == HW_MAG_OFF && hw->mag_timer > hw->mag_relearn_time &&
	    hw->P[HW_PSI][HW_PSI] < PSI_KNOWN * PSI_KNOWN) {
		// learn the cockpit field again (it may have changed for good)
		for (k = 0; k < 3; k++) {
			hw->P[HW_BX + k][HW_BX + k] += 10.0 * 10.0;
			hw->P[HW_MN + k][HW_MN + k] += 3.0 * 3.0;
		}
		hw->P[HW_DM][HW_DM] += 0.5;
		set_mag_state(hw, HW_MAG_LEARN, "relearning");
	}

	// 1. field model: only while turning, where GNSS fixes the heading; in
	// straight flight the magnetometer is the heading reference itself
	if (hw->P[HW_PSI][HW_PSI] < PSI_KNOWN * PSI_KNOWN && fabs(hw->rate) > TURN_RATE_MIN)
		mag_learn(hw, m_body);
	// direction of the earth field from the model
	hw->earth_timer += dt;
	if (hw->earth_have && hw->earth_timer >= EARTH_MODEL_EVERY) {
		hw->earth_timer = 0;
		mag_earth_model(hw);
	}

	// 2. heading from the corrected field, through the offset state
	psi_m = mag_heading(hw, m_body, &ratio);
	err = wrap_pi(psi_m - hw->x[HW_DM] - hw->x[HW_PSI]);
	mag_health(hw, err, ratio, dt);
	if (hw->mag_state == HW_MAG_OFF)
		return 0;

	memset(H, 0, sizeof(H));
	H[0][HW_PSI] = 1;
	H[0][HW_DM] = 1;
	y[0] = err;
	R[0] = hw->sig_mag_heading * hw->sig_mag_heading;
	if (kf_update(hw, 1, H, y, R, MAG_HEADING_GATE,
		      hw->mag_state == HW_MAG_ON ? NULL : offset_only) < 0) {
		hw->mag_rejected++;
		return 0;
	}
	update_outputs(hw);
	return 1;
}

void hw_set_mag_prior(t_heading_wind *hw, const float bias[3], bool vertical, const float earth_ned[3])
{
	int k;

	hw->mag_prior = true;
	hw->mag_prior_vertical = vertical;
	hw->mag_prior_earth = earth_ned != NULL;
	for (k = 0; k < 3; k++) {
		hw->mag_prior_bias[k] = bias[k];
		hw->mag_prior_ned[k] = earth_ned ? earth_ned[k] : 0.0f;
	}
}
