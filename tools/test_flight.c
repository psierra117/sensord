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

/* flying or on the ground from airspeed and GNSS ground speed: make test_flight */

#include "../fusion/flight.h"
#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s\n", msg); fails++; } else printf("ok: %s\n", msg); } while (0)

#define DT (1.0f / 80.0f)

/* run for s seconds with the dynamic pressure p (Pa); a GNSS velocity
 * (vn, 0) once per second when gnss is set */
static void run(t_flight *fl, float s, float p, bool gnss, float vn)
{
	int i, n = (int)(s / DT + 0.5f);

	for (i = 0; i < n; i++) {
		if (gnss && i % 80 == 0)
			flight_gnss(fl, vn, 0.0f);
		flight_step(fl, DT, p);
	}
}

int main(void)
{
	t_flight fl;

	flight_init(&fl);
	run(&fl, 2.0f, 0.0f, false, 0.0f);
	CHECK(!fl.flying, "start without airspeed and GNSS: on ground");
	CHECK(strcmp(flight_describe(&fl), "on ground") == 0, "status text on ground");

	run(&fl, 30.0f, 0.0f, true, 0.3f);
	CHECK(!fl.flying, "parked, GNSS noise 0.3 m/s: on ground");

	run(&fl, 0.1f, 200.0f, true, 0.3f);
	CHECK(fl.flying, "airspeed above the limit: flying at once");
	CHECK(strcmp(flight_describe(&fl), "flying") == 0, "status text flying");

	/* blocked pitot in flight: the ground speed keeps it flying */
	run(&fl, 120.0f, 0.0f, true, 25.0f);
	CHECK(fl.flying, "blocked pitot, ground speed 25 m/s: flying");
	CHECK(flight_pitot_suspect(&fl), "blocked pitot is reported");
	CHECK(strcmp(flight_describe(&fl), "flying (GNSS speed only: pitot?)") == 0, "status text pitot?");

	/* landed: on the ground only after the hold time */
	run(&fl, 1.0f, 0.0f, true, 0.0f);
	CHECK(fl.flying, "stopped 1 s: still flying (hold)");
	run(&fl, FLIGHT_GROUND_HOLD + 1.0f, 0.0f, true, 0.0f);
	CHECK(!fl.flying, "stopped longer than the hold: on ground");

	/* takeoff roll: the ground speed is first */
	run(&fl, 1.0f, 10.0f, true, 7.0f);
	CHECK(fl.flying, "ground roll 7 m/s, airspeed still low: flying");
	CHECK(!flight_pitot_suspect(&fl), "ground roll is no pitot warning");

	/* GNSS lost with low airspeed: airspeed alone decides after the age */
	flight_init(&fl);
	run(&fl, 1.0f, 0.0f, true, 20.0f);
	CHECK(fl.flying, "ground speed 20 m/s: flying");
	run(&fl, FLIGHT_GNSS_AGE + FLIGHT_GROUND_HOLD + 1.0f, 0.0f, false, 0.0f);
	CHECK(!fl.flying, "no GNSS for longer than age and hold, no airspeed: on ground");

	/* wind on a parked glider: airspeed says flying (calibrations locked) */
	flight_init(&fl);
	run(&fl, 5.0f, 80.0f, true, 0.0f);
	CHECK(fl.flying, "strong wind on the parked glider: flying (as before)");

	/* bad velocity is ignored */
	flight_init(&fl);
	flight_gnss(&fl, 0.0f / 0.0f, 0.0f);
	flight_step(&fl, DT, 0.0f);
	CHECK(!fl.flying, "NaN velocity ignored");

	printf(fails ? "SOME FAILED\n" : "ALL OK\n");
	return fails != 0;
}
