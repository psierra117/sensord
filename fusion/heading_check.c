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

#include "heading_check.h"

#include <math.h>
#include <string.h>

#define DEG (M_PI / 180.0)
#define W_MIN 15.0     // samples (weighted) before the check says anything
#define CORR 5.0       // the 1 Hz residuals are correlated (gusts, turns): variance factor
#define SIGMAS 3.0     // a bad heading also has to be this many sigma off

void hc_init(t_heading_check *hc)
{
	memset(hc, 0, sizeof(*hc));
	hc->tau = 30.0f;
	hc->bad_deg = 8.0f;
	hc->ok_deg = 4.0f;
	hc->hold = 10.0f;
	hc->coverage_max = 0.5f;
	hc->scale = 1.0f;
	hc->state = HC_UNKNOWN;
}

const char *hc_state_name(int state)
{
	switch (state) {
	case HC_OK: return "ok";
	case HC_BAD: return "bad";
	default: return "unknown";
	}
}

/* solves A x = b (4x4, symmetric positive definite) and gives A^-1; 0 if singular */
static int solve4(const double A[4][4], const double b[4], double x[4], double inv[4][4])
{
	double m[4][9];
	int i, j, k;

	for (i = 0; i < 4; i++) {
		for (j = 0; j < 4; j++) {
			m[i][j] = A[i][j];
			m[i][4 + j] = i == j;
		}
		m[i][8] = b[i];
	}
	for (i = 0; i < 4; i++) {
		int p = i;
		for (k = i + 1; k < 4; k++)
			if (fabs(m[k][i]) > fabs(m[p][i]))
				p = k;
		if (fabs(m[p][i]) < 1e-9)
			return 0;
		if (p != i)
			for (j = 0; j < 9; j++) {
				double t = m[i][j];
				m[i][j] = m[p][j];
				m[p][j] = t;
			}
		for (j = 8; j >= i; j--)
			m[i][j] /= m[i][i];
		for (k = 0; k < 4; k++)
			if (k != i && m[k][i] != 0.0)
				for (j = 8; j >= i; j--)
					m[k][j] -= m[k][i] * m[i][j];
	}
	for (i = 0; i < 4; i++) {
		x[i] = m[i][8];
		for (j = 0; j < 4; j++)
			inv[i][j] = m[i][4 + j];
	}
	return 1;
}

static void decide(t_heading_check *hc, double t, double dt)
{
	double dev = fabs(hc->offset) / DEG;
	bool bad = dev > hc->bad_deg && dev > SIGMAS * hc->sigma / DEG;
	bool good = dev < hc->ok_deg;
	int want = bad ? HC_BAD : good ? HC_OK : hc->state;

	if (hc->state == HC_UNKNOWN && good) {
		// the first agreement needs no wait
		hc->state = HC_OK;
		hc->t_state = t;
		hc->timer = 0.0f;
		return;
	}
	if (want == hc->state) {
		hc->timer = 0.0f;
		return;
	}
	hc->timer += (float)dt;
	if (hc->timer >= hc->hold) {
		hc->state = want;
		hc->t_state = t;
		hc->timer = 0.0f;
	}
}

void hc_add(t_heading_check *hc, double t, double psi, double ax, double ay, double vn, double ve)
{
	double c = cos(psi), s = sin(psi), pn, pe, h[2][4], y[2], dt, f;
	double x[4], inv[4][4];
	int i, j, r;

	if (!isfinite(psi) || !isfinite(vn) || !isfinite(ve))
		return;
	pn = c * ax - s * ay;
	pe = s * ax + c * ay;

	dt = hc->started ? t - hc->t_last : 0.0;
	if (dt < 0.0 || dt > 30.0) {
		// time jump or long gap: start again
		double tau = hc->tau, bad = hc->bad_deg, ok = hc->ok_deg, hold = hc->hold, cov = hc->coverage_max;
		int state = hc->state;
		hc_init(hc);
		hc->tau = (float)tau;
		hc->bad_deg = (float)bad;
		hc->ok_deg = (float)ok;
		hc->hold = (float)hold;
		hc->coverage_max = (float)cov;
		hc->state = state;
		dt = 0.0;
	}
	hc->started = true;
	hc->t_last = t;
	f = exp(-dt / hc->tau);
	for (i = 0; i < 4; i++) {
		for (j = 0; j < 4; j++)
			hc->A[i][j] *= f;
		hc->b[i] *= f;
	}
	hc->yy *= f;
	hc->w *= f;
	hc->wc *= f;
	hc->ws *= f;

	h[0][0] = pn; h[0][1] = pe;  h[0][2] = 1; h[0][3] = 0;
	h[1][0] = pe; h[1][1] = -pn; h[1][2] = 0; h[1][3] = 1;
	y[0] = vn;
	y[1] = ve;
	for (r = 0; r < 2; r++) {
		for (i = 0; i < 4; i++) {
			for (j = 0; j < 4; j++)
				hc->A[i][j] += h[r][i] * h[r][j];
			hc->b[i] += h[r][i] * y[r];
		}
		hc->yy += y[r] * y[r];
	}
	hc->w += 1.0;
	hc->wc += c;
	hc->ws += s;

	// observable once the headings are spread (circling)
	hc->observable = hc->w >= W_MIN && hypot(hc->wc, hc->ws) / hc->w < hc->coverage_max &&
		solve4(hc->A, hc->b, x, inv);
	if (!hc->observable)
		return;
	{
		double k2 = x[0] * x[0] + x[1] * x[1], ssr = hc->yy, r2, var;

		for (i = 0; i < 4; i++)
			ssr -= x[i] * hc->b[i];
		r2 = fmax(ssr, 0.0) / fmax(2.0 * hc->w - 4.0, 1.0) * CORR;
		var = r2 * (x[1] * x[1] * inv[0][0] + x[0] * x[0] * inv[1][1] - 2 * x[0] * x[1] * inv[0][1]) /
			fmax(k2 * k2, 1e-6);
		hc->offset = (float)atan2(x[1], x[0]);
		hc->scale = (float)sqrt(k2);
		hc->sigma = (float)sqrt(fmax(var, 0.0));
		hc->t_observable = t;
	}
	decide(hc, t, dt);
}
