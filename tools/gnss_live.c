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
 * gnss_live - run the own receiver as sensord_fusion does (fusion/usb_gnss.c)
 * on a PC and measure the start: time to the first 3D fix, to the fully
 * resolved UTC (leap seconds) and to "in use".
 *
 * usage: gnss_live [-a aid_file] [-t] [-p lat,lon] [-s seconds] device
 *   -a file     aiding data (almanac, UTC parameters, last position), as
 *               <config>.gnss on the device: loaded at the start, written
 *               while the fix is good
 *   -t          time of the PC clock (NTP) as the FLARM time
 *   -p lat,lon  position as the FLARM position
 *   -s seconds  stop after this time (default: when in use for 10 s)
 * Cold start against aided start: run once long enough (15 min outside) to
 * fill the file, unplug the receiver (VK-162: forgets everything), run again
 * with -a and -t.
 */
#define _GNU_SOURCE
#include "../fusion/usb_gnss.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static double mono(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec * 1e-9;
}

int main(int argc, char **argv)
{
	const char *aid = NULL;
	bool hint_time = false, hint_pos = false;
	double lat = 0, lon = 0, stop = 0, t_fix = -1, t_utc = -1, t_use = -1, last = -1;
	int c;
	t_gnss_usb g;

	while ((c = getopt(argc, argv, "a:tp:s:")) != -1) {
		switch (c) {
		case 'a': aid = optarg; break;
		case 't': hint_time = true; break;
		case 'p': hint_pos = sscanf(optarg, "%lf,%lf", &lat, &lon) == 2; break;
		case 's': stop = atof(optarg); break;
		default:
			fprintf(stderr, "usage: %s [-a aid_file] [-t] [-p lat,lon] [-s seconds] device\n", argv[0]);
			return 1;
		}
	}
	if (optind >= argc) {
		fprintf(stderr, "usage: %s [-a aid_file] [-t] [-p lat,lon] [-s seconds] device\n", argv[0]);
		return 1;
	}
	gnss_usb_init(&g, argv[optind]);
	if (aid)
		gnss_usb_set_aid_file(&g, aid);
	double t0 = mono();
	for (;;) {
		double now = mono(), t = now - t0;
		if (hint_time || hint_pos) {
			struct timespec ts;
			clock_gettime(CLOCK_REALTIME, &ts);
			gnss_usb_hint(&g, now, hint_time, ts.tv_sec + ts.tv_nsec * 1e-9, hint_pos, lat, lon);
		}
		gnss_usb_poll(&g, now);
		const t_gnss_fix *f = &g.fix;
		if (t_fix < 0 && f->fix_type >= 3 && f->fix_ok)
			t_fix = t;
		if (t_utc < 0 && f->time_valid && f->time_resolved)
			t_utc = t;
		if (t_use < 0 && g.active)
			t_use = t;
		if (t - last >= 1.0) {
			char d[200];
			last = t;
			gnss_usb_describe(&g, now, d, sizeof(d));
			printf("%6.0f s  %s, UTC %s, hAcc %.1f m\n", t, d,
			       f->time_resolved ? "resolved" : "not resolved", f->hacc);
			fflush(stdout);
		}
		if ((stop > 0 && t >= stop) || (stop <= 0 && t_use >= 0 && t - t_use >= 10.0))
			break;
		usleep(10000);
	}
	printf("first 3D fix %.0f s, UTC resolved %.0f s, in use %.0f s (-1: not reached)\n", t_fix, t_utc, t_use);
	return 0;
}
