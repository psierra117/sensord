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
 * Check of a heading against the GNSS velocity vectors (wind triangle).
 *
 * Ground velocity = air velocity turned by the true heading + wind. If the
 * heading under test is off by a constant e, and the airspeed by a factor
 * k, then with p = air velocity turned by the tested heading
 *
 *   vn =  c pn + s pe + wn        c = k cos e
 *   ve = -s pn + c pe + we        s = k sin e
 *
 * which is linear in (c, s, wn, we). The normal equations are summed with
 * exponential forgetting; e = atan2(s, c). It is independent of the
 * source of the heading (two antennas, magnetometer, filter) and of the
 * heading filter itself. e can only be separated from the wind after the
 * heading has changed (circling): before, and long after the last turn,
 * the check says nothing.
 *
 * The method is the wind triangle fit of airspeed calibration with GNSS
 * in turns (e.g. Lenschow 1986; Cho et al. 2011, see
 * docs/sensord_fusion_technik.md); here with the heading offset as the
 * quantity of interest.
 */

#pragma once

#include <stdbool.h>

enum {
	HC_UNKNOWN,   // not enough heading change yet
	HC_OK,        // agrees with the GNSS vectors
	HC_BAD,       // deviates
};

typedef struct {
	// --- parameters ---
	float tau;           // s, forgetting time constant
	float bad_deg;       // deviation above which the heading is bad ...
	float ok_deg;        // ... and below which it is good again
	float hold;          // s a decision has to hold before the state changes
	float coverage_max;  // resultant length of the headings below which it is observable

	// --- sums ---
	double A[4][4], b[4], yy;
	double w, wc, ws;    // weight, weighted cos/sin of the tested heading
	double t_last;
	bool started;

	// --- outputs ---
	bool observable;
	float offset;        // rad, tested heading minus the GNSS vector heading
	float sigma;         // rad, its uncertainty
	float scale;         // k, airspeed factor (GNSS / TAS)
	int state;
	float timer;         // s the current decision holds
	double t_state;      // time of the last state change
	double t_observable; // time the check last was observable
} t_heading_check;

void hc_init(t_heading_check *hc);

// one GNSS velocity: t (s), tested heading (rad), horizontal air velocity
// in the heading frame (m/s, x along the heading, y to the right), ground
// velocity north/east (m/s), all at the same time
void hc_add(t_heading_check *hc, double t, double psi, double ax, double ay, double vn, double ve);

const char *hc_state_name(int state);
