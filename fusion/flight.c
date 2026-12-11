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

#include <math.h>
#include <string.h>

#include "flight.h"
#include "imu_cal.h"

void flight_init(t_flight *fl)
{
	memset(fl, 0, sizeof(*fl));
	fl->gnss_age = 1e9f;
}

void flight_gnss(t_flight *fl, float vn, float ve)
{
	float v = sqrtf(vn * vn + ve * ve);

	if (!isfinite(v))
		return;
	fl->gnss_speed = v;
	fl->gnss_age = 0.0f;
}

bool flight_step(t_flight *fl, float dt, float p_dyn_pa)
{
	bool gnss_fresh;

	if (!(dt > 0.0f))
		dt = 0.0f;
	if (fl->gnss_age < 1e9f)
		fl->gnss_age += dt;
	gnss_fresh = fl->gnss_age <= FLIGHT_GNSS_AGE;
	fl->by_airspeed = p_dyn_pa >= IMU_CAL_GROUND_PA;
	fl->by_gnss = gnss_fresh && fl->gnss_speed >= FLIGHT_GNSS_MS;

	if (fl->by_airspeed || fl->by_gnss) {
		fl->flying = true;
		fl->below = 0.0f;
	} else if (fl->flying) {
		fl->below += dt;
		if (fl->below >= FLIGHT_GROUND_HOLD)
			fl->flying = false;
	}
	return fl->flying;
}

bool flight_pitot_suspect(const t_flight *fl)
{
	return !fl->by_airspeed && fl->gnss_age <= FLIGHT_GNSS_AGE &&
	       fl->gnss_speed >= FLIGHT_PITOT_SUSPECT;
}

const char *flight_describe(const t_flight *fl)
{
	if (!fl->flying)
		return "on ground";
	if (flight_pitot_suspect(fl))
		return "flying (GNSS speed only: pitot?)";
	return "flying";
}
