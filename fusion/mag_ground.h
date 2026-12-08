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
 * Magnetometer calibration on the ground ("compass swing"): with all
 * instruments and radios switched on as in flight (the radio not
 * transmitting) and a GNSS position, the aircraft is turned slowly on its
 * main wheel, at least one full turn, away from hangars, cars and steel.
 * The aircraft's own fields (instruments, cables, steel parts) are
 * calibrated with it.
 *
 * Turning about the vertical, the field in the body frame moves on a
 * circle in the horizontal plane around the cockpit field (hard iron).
 * Its centre gives the cockpit field in that plane; its axis ratio shows
 * soft iron or a disturbance nearby. Along the vertical the cockpit field
 * cannot be told from the earth field: there the vertical earth field is
 * the measured horizontal field times tan(inclination), the inclination
 * from the earth field model (Larus, from the World Magnetic Model) at the
 * last known position. Without a position the vertical part stays
 * unknown and is learned in flight.
 *
 * The result is the start value of the magnetometer models (our heading
 * filter and the Larus navigator); they refine it in flight.
 */

#pragma once

#include <stdbool.h>

#define MG_MAX_SAMPLES 4000     // 10 Hz, 400 s

enum { MG_IDLE, MG_MEASURING, MG_DONE, MG_FAILED };

typedef struct {
	int state;
	const char *why;            // MG_FAILED: reason
	// samples (body frame): magnetometer (uT) and specific force (m/s^2)
	float m[MG_MAX_SAMPLES][3];
	int n;
	double f_sum[3];
	int f_n;
	double turned;              // rad about the vertical, signed
	double time;                // s since the start
	float incl;                 // rad, inclination at the position (NAN: not known)
	// result (body frame, uT)
	float bias[3];
	bool bias_vertical;         // the vertical part is known (position known)
	float field_h;              // horizontal earth field (circle radius)
	float field;                // total earth field (only with bias_vertical)
	float ratio;                // axis ratio of the ellipse (1 = circle)
	float rms;                  // uT, scatter about the fitted ellipse
} t_mag_ground;

void mg_start(t_mag_ground *mg);
void mg_cancel(t_mag_ground *mg);
// specific force (m/s^2) and angular rate (rad/s), body frame, every IMU sample
void mg_imu(t_mag_ground *mg, const float f[3], const float w[3], float dt, bool on_ground);
// magnetometer sample (uT, body frame); returns the state
int mg_mag(t_mag_ground *mg, const float m[3]);
// inclination (rad, positive north) at the last position, after mg_start
// and before the measurement ends; not called: the vertical stays unknown
void mg_set_inclination(t_mag_ground *mg, float inclination);
// one line of progress or result
void mg_describe(const t_mag_ground *mg, char *s, int size);
