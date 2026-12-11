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
 * Flying or on the ground, from the airspeed and the GNSS ground speed.
 *
 * Flying as soon as either says so: dynamic pressure at or above
 * IMU_CAL_GROUND_PA (about 30 km/h) or a GNSS ground speed at or above
 * FLIGHT_GNSS_MS from a velocity not older than FLIGHT_GNSS_AGE. On the
 * ground again only after both have been below for FLIGHT_GROUND_HOLD
 * (a GNSS velocity that is too old counts as below, so without GNSS the
 * airspeed alone decides, as before).
 *
 * The ground speed covers a blocked or leaking pitot: without it the
 * quick menu would allow the calibrations and the choice of the sensor
 * daemon in flight, and Larus would start as on the ground. Wind alone
 * on a parked glider still reads as flying (airspeed), which only locks
 * the calibrations.
 */

#ifndef FLIGHT_H
#define FLIGHT_H

#include <stdbool.h>

#define FLIGHT_GNSS_MS        5.0f   // ground speed at or above: flying (18 km/h)
#define FLIGHT_GNSS_AGE       5.0f   // s, older GNSS velocity: not used
#define FLIGHT_GROUND_HOLD   10.0f   // s below both limits until on the ground
#define FLIGHT_PITOT_SUSPECT 15.0f   // m/s ground speed with low airspeed: pitot?

typedef struct {
	bool flying;
	bool by_airspeed;        // last step: dynamic pressure above the limit
	bool by_gnss;            // last step: fresh ground speed above the limit
	float gnss_speed;        // m/s, last GNSS ground speed
	float gnss_age;          // s since the last GNSS velocity
	float below;             // s both below the limits
} t_flight;

void flight_init(t_flight *fl);

// a new GNSS velocity (north, east, m/s) from a valid fix
void flight_gnss(t_flight *fl, float vn, float ve);

// one step of dt seconds with the dynamic pressure in Pa; returns flying
bool flight_step(t_flight *fl, float dt, float p_dyn_pa);

// fresh GNSS ground speed above FLIGHT_PITOT_SUSPECT with low airspeed
bool flight_pitot_suspect(const t_flight *fl);

// "on ground", "flying" or "flying (GNSS speed only: pitot?)"
const char *flight_describe(const t_flight *fl);

#endif
