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

#include "larus_guard.h"

#include <math.h>
#include <string.h>

// as vf_supervise() for the vario
#define FAST_TAU 3.0f           // s
#define SLOW_TAU 30.0f          // s
#define AGREE_TIME 5.0f         // s
#define VARIO_AGREE 1.0f        // m/s, fast difference
#define VARIO_LIMIT 3.0f        // m/s, slow difference
// attitude against our fusion (ours: about 1 to 2 deg rms in the simulator)
#define ATT_AGREE 5.0f          // deg, fast difference
#define ATT_LIMIT 10.0f         // deg, slow difference
#define ATT_HOLD 8.0f           // deg, fast difference: held back at once

#define DEG (float)(180.0 / M_PI)

static float wrap(float a)
{
	while (a > (float)M_PI)
		a -= 2.0f * (float)M_PI;
	while (a < -(float)M_PI)
		a += 2.0f * (float)M_PI;
	return a;
}

void lg_init(t_larus_guard *g)
{
	memset(g, 0, sizeof(*g));
}

int lg_start_mode(const t_larus_guard *g, const t_lg_ours *o, bool dgnss)
{
	if (g->running || g->off)
		return LG_WAIT;
	if (!o->airborne)
		return LG_START_GROUND;
	if (o->aligned && o->released && (dgnss || o->heading_valid))
		return LG_START_OURS;
	if (o->aligned && o->straight)
		return LG_START_STRAIGHT;
	return LG_WAIT;
}

static void reset_checks(t_larus_guard *g)
{
	g->released = false;
	g->vario_fast = g->vario_slow = 0.0f;
	g->roll_fast = g->roll_slow = g->pitch_fast = g->pitch_slow = 0.0f;
	g->agree = 0.0f;
}

void lg_started(t_larus_guard *g, int mode)
{
	g->running = true;
	g->start_mode = mode;
	reset_checks(g);
}

void lg_stop(t_larus_guard *g)
{
	g->running = false;
	g->off = false;
	g->trips = 0;
	reset_checks(g);
}

static void lp(float *x, float v, float tau, float dt)
{
	*x += (v - *x) * dt / (tau + dt);
}

int lg_check(t_larus_guard *g, const t_larus_out *l, float te_classic, const t_lg_ours *o, float dt)
{
	bool att = o->aligned;      // our attitude to compare with
	float dv, dr = 0.0f, dp = 0.0f;

	if (!g->running || !isfinite(te_classic) || !isfinite(l->vario) ||
	    !isfinite(l->roll) || !isfinite(l->pitch))
		return 0;
	dv = l->vario - te_classic;
	lp(&g->vario_fast, dv, FAST_TAU, dt);
	lp(&g->vario_slow, dv, SLOW_TAU, dt);
	if (att) {
		dr = wrap(l->roll - o->roll) * DEG;
		dp = wrap(l->pitch - o->pitch) * DEG;
		lp(&g->roll_fast, dr, FAST_TAU, dt);
		lp(&g->roll_slow, dr, SLOW_TAU, dt);
		lp(&g->pitch_fast, dp, FAST_TAU, dt);
		lp(&g->pitch_slow, dp, SLOW_TAU, dt);
	}

	// released: a fast attitude difference holds Larus back at once (our
	// values go out); it is released again after 5 s of agreement
	if (g->released && att && (fabsf(g->roll_fast) > ATT_HOLD || fabsf(g->pitch_fast) > ATT_HOLD)) {
		g->released = false;
		g->agree = 0.0f;
		g->holds++;
	}
	if (!g->released) {
		// without our attitude no release: nothing to check the attitude with;
		// one antenna: not without a magnetometer calibration (the heading
		// and, at the start of a turn, the attitude are wrong then)
		bool ok = att && fabsf(g->vario_fast) < VARIO_AGREE &&
			  fabsf(g->roll_fast) < ATT_AGREE && fabsf(g->pitch_fast) < ATT_AGREE &&
			  (l->heading_dgnss || l->mag_source != LARUS_MAG_NONE);
		g->agree = ok ? g->agree + dt : 0.0f;
		if (g->agree >= AGREE_TIME) {
			g->released = true;
			g->vario_slow = g->vario_fast;
			g->roll_slow = g->roll_fast;
			g->pitch_slow = g->pitch_fast;
		}
		return 0;
	}
	if (fabsf(g->vario_slow) > VARIO_LIMIT)
		g->why = "lasting vario difference to the classic vario";
	else if (att && (fabsf(g->roll_slow) > ATT_LIMIT || fabsf(g->pitch_slow) > ATT_LIMIT))
		g->why = "lasting attitude difference to our fusion";
	else
		return 0;
	reset_checks(g);
	g->running = false;     // the next start decides how
	if (++g->trips >= LG_MAX_TRIPS) {
		g->off = true;
		return 2;
	}
	return 1;
}
