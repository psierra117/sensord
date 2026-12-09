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
 * 3D magnetometer calibration for the heading filter (heading_wind.h):
 * offset, gain and cross coupling of the three axes (hard and soft iron),
 * learned while circling against the earth field the filter expects there.
 *
 * The heading filter itself learns only the cockpit field (offset) and one
 * heading offset; iron close to the board distorts the field depending on
 * the direction, which it cannot follow. This module fits the full sensor
 * transfer matrix with the calibrator of the Larus firmware
 * (compass_calibrator_3D, through larus_nav.h): 2 x 20 heading sectors,
 * circles both ways. The reference heading is the one of the heading
 * filter while circling, where the GNSS vectors fix it; the reference
 * field is the earth field model at the position (direction) with the
 * strength the filter learned.
 *
 * A result is used only if it is plausible (gains, cross coupling,
 * offsets); then the filter input changes its frame (hw_mag_frame_changed).
 */

#pragma once

#include <stdbool.h>

#include "heading_wind.h"
#include "imu_cal.h"

enum { M3_OFF, M3_COLLECTING, M3_IN_USE };

typedef struct {
	bool enabled;
	float psi_known;        // rad, heading of the filter good enough to learn
	bool have;              // parameters in use
	float p[12];            // 3 axes x (offset, x, y, z), raw uT -> uT
	float field;            // uT, earth field strength the parameters map to
	bool complete;          // all sectors full, calculated at the end of the circle
	bool circling;
	unsigned sectors_seen;  // samples taken in this collection (for the status)
	unsigned calcs;         // results used in this session
	unsigned rejected;      // results not plausible
	bool changed;           // new parameters since the last m3_take_changed()
	char msg[160];
} t_mag3d;

void m3_init(t_mag3d *m);
// stored parameters (sensord.cal, learned in an earlier flight)
void m3_set(t_mag3d *m, const float p[12], float field);
// one magnetometer sample (uT, body frame): out is the input for
// hw_update_mag. Calls hw_mag_frame_changed when new parameters are used.
void m3_step(t_mag3d *m, t_heading_wind *hw, const float raw[3], float out[3]);

// start values from the calibration file: the model learned in an earlier
// flight, else the ground calibration (before the first magnetometer
// sample). earth: earth field model at the position known (rad).
// Returns M3_PRIOR_...
enum { M3_PRIOR_NONE, M3_PRIOR_GROUND, M3_PRIOR_FLIGHT };
int m3_prior(t_mag3d *m, t_heading_wind *hw, const t_imu_cal *cal, bool earth, float decl, float incl);

// keep the model of the filter (and the 3D calibration) for the next
// flight, if it is good enough. Returns true if stored in cal.
bool m3_store(const t_mag3d *m, const t_heading_wind *hw, t_imu_cal *cal);

// start the Larus magnetometer calibration from our model (once)
bool m3_seed_larus(const t_mag3d *m, const t_heading_wind *hw, const t_imu_cal *cal);
