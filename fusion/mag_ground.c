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

#include "mag_ground.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define MG_TURN (2.0 * M_PI + 0.35)  // rad: a full turn and 20 deg
#define MG_TIME_MAX 400.0            // s
#define MG_RATIO_MAX 1.25            // axis ratio: more is a disturbance
#define MG_RMS_MAX 2.0               // uT about the ellipse
#define MG_FIELD_MIN 5.0             // uT horizontal earth field

void mg_set_inclination(t_mag_ground *mg, float inclination)
{
	mg->incl = inclination;
}

void mg_start(t_mag_ground *mg)
{
	memset(mg, 0, sizeof(*mg));
	mg->state = MG_MEASURING;
	mg->incl = NAN;
}

void mg_cancel(t_mag_ground *mg)
{
	if (mg->state == MG_MEASURING) {
		mg->state = MG_FAILED;
		mg->why = "cancelled";
	}
}

static void fail(t_mag_ground *mg, const char *why)
{
	mg->state = MG_FAILED;
	mg->why = why;
}

void mg_imu(t_mag_ground *mg, const float f[3], const float w[3], float dt, bool on_ground)
{
	double d[3], n;
	int k;

	if (mg->state != MG_MEASURING)
		return;
	if (!on_ground) {
		fail(mg, "not on the ground (airspeed)");
		return;
	}
	for (k = 0; k < 3; k++)
		mg->f_sum[k] += f[k];
	mg->f_n++;
	n = sqrt(mg->f_sum[0] * mg->f_sum[0] + mg->f_sum[1] * mg->f_sum[1] + mg->f_sum[2] * mg->f_sum[2]);
	if (n <= 0.0)
		return;
	// down = -f at rest; turned about the vertical
	for (k = 0; k < 3; k++)
		d[k] = -mg->f_sum[k] / n;
	mg->turned += (w[0] * d[0] + w[1] * d[1] + w[2] * d[2]) * dt;
	mg->time += dt;
	if (mg->time > MG_TIME_MAX)
		fail(mg, "no full turn within 400 s");
}

/* Gaussian elimination with pivoting, n <= 5; 0 if singular */
static int solve(double a[5][6], int n, double x[5])
{
	int i, j, k;

	for (i = 0; i < n; i++) {
		int p = i;
		for (k = i + 1; k < n; k++)
			if (fabs(a[k][i]) > fabs(a[p][i]))
				p = k;
		if (fabs(a[p][i]) < 1e-12)
			return 0;
		if (p != i)
			for (j = 0; j <= n; j++) {
				double t = a[i][j];
				a[i][j] = a[p][j];
				a[p][j] = t;
			}
		for (k = i + 1; k < n; k++) {
			double c = a[k][i] / a[i][i];
			for (j = i; j <= n; j++)
				a[k][j] -= c * a[i][j];
		}
	}
	for (i = n - 1; i >= 0; i--) {
		double s = a[i][n];
		for (j = i + 1; j < n; j++)
			s -= a[i][j] * x[j];
		x[i] = s / a[i][i];
	}
	return 1;
}

static void compute(t_mag_ground *mg)
{
	double d[3], e1[3], e2[3], n, mx = 0, my = 0, vbar = 0, a[5][6], c[5];
	double cx, cy, det, l1, l2, tr, R = 0, rms = 0, bd = 0;
	int i, j, k;

	n = sqrt(mg->f_sum[0] * mg->f_sum[0] + mg->f_sum[1] * mg->f_sum[1] + mg->f_sum[2] * mg->f_sum[2]);
	for (k = 0; k < 3; k++)
		d[k] = -mg->f_sum[k] / n;
	// horizontal basis: forward and right projected
	n = 1.0 - d[0] * d[0];
	if (n < 0.1) {
		fail(mg, "device not level enough");
		return;
	}
	n = sqrt(n);
	e1[0] = (1.0 - d[0] * d[0]) / n;
	e1[1] = -d[0] * d[1] / n;
	e1[2] = -d[0] * d[2] / n;
	e2[0] = d[1] * e1[2] - d[2] * e1[1];
	e2[1] = d[2] * e1[0] - d[0] * e1[2];
	e2[2] = d[0] * e1[1] - d[1] * e1[0];

	for (i = 0; i < mg->n; i++) {
		const float *m = mg->m[i];
		mx += m[0] * e1[0] + m[1] * e1[1] + m[2] * e1[2];
		my += m[0] * e2[0] + m[1] * e2[1] + m[2] * e2[2];
		vbar += m[0] * d[0] + m[1] * d[1] + m[2] * d[2];
	}
	mx /= mg->n;
	my /= mg->n;
	vbar /= mg->n;

	// conic A x^2 + B xy + C y^2 + D x + E y = 1, about the mean
	memset(a, 0, sizeof(a));
	for (i = 0; i < mg->n; i++) {
		const float *m = mg->m[i];
		double x = m[0] * e1[0] + m[1] * e1[1] + m[2] * e1[2] - mx;
		double y = m[0] * e2[0] + m[1] * e2[1] + m[2] * e2[2] - my;
		double r[5] = { x * x, x * y, y * y, x, y };
		for (j = 0; j < 5; j++) {
			for (k = 0; k < 5; k++)
				a[j][k] += r[j] * r[k];
			a[j][5] += r[j];
		}
	}
	if (!solve(a, 5, c)) {
		fail(mg, "no circle found");
		return;
	}
	det = 4.0 * c[0] * c[2] - c[1] * c[1];
	if (det <= 0.0) {
		fail(mg, "no circle found (not an ellipse)");
		return;
	}
	cx = (-2.0 * c[2] * c[3] + c[1] * c[4]) / det;
	cy = (-2.0 * c[0] * c[4] + c[1] * c[3]) / det;
	tr = c[0] + c[2];
	l1 = 0.5 * (tr + sqrt((c[0] - c[2]) * (c[0] - c[2]) + c[1] * c[1]));
	l2 = 0.5 * (tr - sqrt((c[0] - c[2]) * (c[0] - c[2]) + c[1] * c[1]));
	if (l2 <= 0.0) {
		fail(mg, "no circle found (not an ellipse)");
		return;
	}
	mg->ratio = (float)sqrt(l1 / l2);
	for (i = 0; i < mg->n; i++) {
		const float *m = mg->m[i];
		double x = m[0] * e1[0] + m[1] * e1[1] + m[2] * e1[2] - mx - cx;
		double y = m[0] * e2[0] + m[1] * e2[1] + m[2] * e2[2] - my - cy;
		R += sqrt(x * x + y * y);
	}
	R /= mg->n;
	for (i = 0; i < mg->n; i++) {
		const float *m = mg->m[i];
		double x = m[0] * e1[0] + m[1] * e1[1] + m[2] * e1[2] - mx - cx;
		double y = m[0] * e2[0] + m[1] * e2[1] + m[2] * e2[2] - my - cy;
		double e = sqrt(x * x + y * y) - R;
		rms += e * e;
	}
	mg->rms = (float)sqrt(rms / mg->n);
	mg->field_h = (float)R;
	cx += mx;
	cy += my;

	if (R < MG_FIELD_MIN) {
		fail(mg, "horizontal field too weak");
		return;
	}
	if (mg->ratio > MG_RATIO_MAX) {
		fail(mg, "field distorted (steel or a disturbance nearby?)");
		return;
	}
	if (mg->rms > MG_RMS_MAX) {
		fail(mg, "field not steady (moving disturbance?)");
		return;
	}
	mg->bias_vertical = isfinite(mg->incl) && fabsf(mg->incl) < 1.4f;
	if (mg->bias_vertical) {
		bd = vbar - R * tan(mg->incl);
		mg->field = (float)(R / cos(mg->incl));
	}
	for (k = 0; k < 3; k++)
		mg->bias[k] = (float)(cx * e1[k] + cy * e2[k] + bd * d[k]);
	mg->state = MG_DONE;
}

int mg_mag(t_mag_ground *mg, const float m[3])
{
	if (mg->state != MG_MEASURING || mg->f_n == 0)
		return mg->state;
	if (mg->n >= MG_MAX_SAMPLES) {
		fail(mg, "too long");
		return mg->state;
	}
	memcpy(mg->m[mg->n++], m, sizeof(mg->m[0]));
	if (fabs(mg->turned) >= MG_TURN)
		compute(mg);
	return mg->state;
}

void mg_describe(const t_mag_ground *mg, char *s, int size)
{
	switch (mg->state) {
	case MG_IDLE:
		snprintf(s, (size_t)size, "magnetometer ground calibration: not started");
		break;
	case MG_MEASURING:
		snprintf(s, (size_t)size, "magnetometer ground calibration: turned %.0f of 380 deg, %.0f s "
			 "(turn the aircraft slowly on its main wheel)", fabs(mg->turned) * 180.0 / M_PI, mg->time);
		break;
	case MG_DONE:
		if (mg->bias_vertical)
			snprintf(s, (size_t)size, "magnetometer ground calibration: done, cockpit field %.1f %.1f %.1f uT, "
				 "earth field %.1f uT, circle %.2f, scatter %.1f uT", mg->bias[0], mg->bias[1],
				 mg->bias[2], mg->field, mg->ratio, mg->rms);
		else
			snprintf(s, (size_t)size, "magnetometer ground calibration: done, cockpit field %.1f %.1f (vertical "
				 "learned in flight, no position) uT, circle %.2f, scatter %.1f uT",
				 mg->bias[0], mg->bias[1], mg->ratio, mg->rms);
		break;
	default:
		snprintf(s, (size_t)size, "magnetometer ground calibration: failed (%s)", mg->why ? mg->why : "?");
		break;
	}
}
