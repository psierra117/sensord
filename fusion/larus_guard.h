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
 * When the Larus navigator (larus_nav.h) may start and when its results
 * may be used; the same code runs in sensord_fusion and in fusion_replay.
 *
 * Start:
 * - on the ground: as the Larus firmware (attitude from acceleration and
 *   magnetometer, or the D-GNSS heading with roll and pitch 0)
 * - in flight (receiver plugged in, or the USB GNSS is in use again): from
 *   the attitude of our fusion once it is released, with the D-GNSS
 *   heading or the heading of our filter; else in steady straight flight
 *   as on the ground (the acceleration is gravity then); else it waits.
 *   The firmware start in a turn or in turbulence would take a wrong
 *   attitude.
 * Release: the Larus vario agrees with the classic vario AND its roll and
 * pitch agree with our fusion, for 5 s.
 * Supervision: a lasting difference of the vario (classic) or of roll or
 * pitch (our fusion) restarts Larus from our attitude; after
 * LG_MAX_TRIPS restarts it is off until the USB GNSS is in use again.
 * Hold back: released, a fast attitude difference (8 deg over 3 s) sends
 * our values at once until Larus agrees for 5 s again. With one antenna
 * Larus is not released without a magnetometer calibration.
 * Heading (heading_ok): with two antennas Larus is the reference; with one
 * antenna Larus is used only while its heading agrees with ours (3 deg for
 * 5 s, ours again above 6 deg). Its GNSS/INS vario uses its wind for the
 * speed compensation, so a heading error also spoils the vario: in the
 * simulator one antenna gave 4-5 deg heading error in the first flights
 * and the vario got worse (air1s 0.74 against 0.37 m/s of ours).
 */

#pragma once

#include <stdbool.h>

#include "larus_nav.h"

// what our filters know at this moment
typedef struct {
	bool airborne;          // dynamic pressure above the ground limit
	bool aligned;           // our fusion runs (attitude available)
	bool released;          // our fusion agreed with the classic vario
	bool straight;          // straight flight (circling state)
	float roll, pitch;      // rad
	bool heading_valid;
	float heading;          // rad, true
} t_lg_ours;

enum { LG_WAIT, LG_START_GROUND, LG_START_OURS, LG_START_STRAIGHT };

#define LG_MAX_TRIPS 3

typedef struct {
	bool running;
	bool released;
	bool off;               // until the USB GNSS is in use again
	int trips;
	int start_mode;         // LG_START_... of the last start
	float vario_fast, vario_slow;
	float roll_fast, roll_slow, pitch_fast, pitch_slow;
	float agree;            // s of agreement
	unsigned long holds;    // released, then held back (fast attitude difference)
	// heading and wind (one antenna: only while the heading agrees with ours)
	bool heading_ok;
	float heading_fast;     // deg
	float heading_agree;    // s
	unsigned long heading_holds;
	const char *why;        // last stop or restart reason, for the log
} t_larus_guard;

void lg_init(t_larus_guard *g);

// may Larus start now? LG_WAIT or the kind of start; dgnss: the receiver
// has a valid heading of two antennas
int lg_start_mode(const t_larus_guard *g, const t_lg_ours *o, bool dgnss);

// Larus was started (or restarted) with this mode
void lg_started(t_larus_guard *g, int mode);

// USB GNSS no longer in use
void lg_stop(t_larus_guard *g);

// Larus results may be used (vario, attitude, heading, wind): released and,
// with one antenna, its heading agrees with ours
static inline bool lg_in_use(const t_larus_guard *g)
{
	return g->running && g->released && g->heading_ok;
}

// every dt seconds with the classic vario: returns 1 if Larus was stopped
// and starts again through lg_start_mode(), 2 if it is off now (lasting
// difference); g->why tells why
int lg_check(t_larus_guard *g, const t_larus_out *l, float te_classic, const t_lg_ours *o, float dt);
