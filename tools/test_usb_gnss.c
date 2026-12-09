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
 * Test of fusion/usb_gnss.c without hardware: a pseudo terminal plays the
 * u-blox receiver (NAV-PVT at 10 and 5 Hz, bad accuracy, unplugging).
 * make test_usb_gnss && ./test_usb_gnss
 */
#define _GNU_SOURCE
#include "../fusion/usb_gnss.h"
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static int fails;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s\n", msg); fails++; } else printf("ok: %s\n", msg); } while (0)

static void put32(unsigned char *p, long v) { for (int i = 0; i < 4; i++) p[i] = (unsigned char)(v >> (8 * i)); }

static int valid_flags = 0x07;   /* validDate, validTime, fullyResolved */

static void send_pvt(int m, int sec, long nano, int sv, long sacc_mm, int fix)
{
	unsigned char p[92] = {0}, f[120];
	p[4] = 2026 & 0xff; p[5] = 2026 >> 8; p[6] = 12; p[7] = 7; p[8] = 13; p[9] = 5; p[10] = (unsigned char)sec;
	p[11] = (unsigned char)valid_flags; put32(p + 16, nano); p[20] = (unsigned char)fix; p[21] = 0x01; p[23] = (unsigned char)sv;
	put32(p + 24, 104479057L);   /* 10.4479057 E */
	put32(p + 28, 484929337L);   /* 48.4929337 N */
	put32(p + 32, 750000); put32(p + 36, 702000); put32(p + 40, 1500); put32(p + 44, 2500);
	put32(p + 48, 20000); put32(p + 52, 15000); put32(p + 56, -1000); put32(p + 60, 25000);
	put32(p + 64, 3686990L); put32(p + 68, sacc_mm); p[76] = 120;
	int n = ubx_frame(f, 1, 7, p, 92);
	if (write(m, f, n) != n) abort();
}

int main(void)
{
	int m = posix_openpt(O_RDWR | O_NOCTTY);
	grantpt(m); unlockpt(m);
	fcntl(m, F_SETFL, O_NONBLOCK);
	t_gnss_usb g;
	gnss_usb_init(&g, ptsname(m));
	double t = 100.0;
	unsigned char buf[4096];

	gnss_usb_poll(&g, t);
	CHECK(g.state == GNSS_SEARCHING, "device opened, searching");
	int k = 0;
	/* 12 s good fixes at 10 Hz */
	for (int i = 0; i < 120; i++, t += 0.1) {
		send_pvt(m, i / 10 % 60, (i % 10) * 100000000L, 12, 150, 3);
		usleep(2000);
		gnss_usb_poll(&g, t);
		if (i == 0) {
			ssize_t n = read(m, buf, sizeof(buf));
			int valset = 0, rate = 0;
			for (ssize_t j = 0; j + 3 < n; j++) {
				if (buf[j] == 0xB5 && buf[j+1] == 0x62 && buf[j+2] == 6 && buf[j+3] == 0x8A) valset++;
				if (buf[j] == 0xB5 && buf[j+1] == 0x62 && buf[j+2] == 6 && buf[j+3] == 0x08) rate++;
			}
			CHECK(g.state == GNSS_RUNNING && valset == 3 && rate == 1, "configured: CFG-RATE and 3x CFG-VALSET sent");
		}
		if (g.active && !k) { k = i; }
	}
	printf("  active after %d fixes (%.1f s), rate %.0f Hz\n", k, k / 10.0, g.rate);
	CHECK(k >= 105 && k <= 110, "in use 10 s after the 8-Hz rate was reached");
	CHECK(g.fix.lat > 48.49 && g.fix.lat < 48.50 && g.fix.vd < -0.99 && g.fix.vd > -1.01, "NAV-PVT decoded");

	char s[128];
	gnss_compose_rmc(s, &g.fix, true); printf("  %s", s);
	CHECK(strstr(s, ",A,4829.57602,N,01026.87434,E,48.60,36.9,071226,,,A*") != NULL, "RMC format (Larus style)");
	gnss_compose_gga(s, &g.fix, true); printf("  %s", s);
	CHECK(strstr(s, ",1,12,1.2,702.0,M,48.0,M,,*") != NULL, "GGA format");
	gnss_compose_rmc(s, &g.fix, false); printf("  %s", s);
	CHECK(strstr(s, ",V,,,,,,,071226,,,N*") != NULL, "void RMC");
	gnss_usb_describe(&g, t, s, sizeof(s)); printf("  %s\n", s);

	/* bad speed accuracy: off after 1 s */
	int off = 0;
	for (int i = 0; i < 20; i++, t += 0.1) {
		send_pvt(m, 30, 0, 12, 900, 3); usleep(2000); gnss_usb_poll(&g, t);
		if (!g.active && !off) off = i + 1;
	}
	printf("  off after %d bad fixes\n", off);
	CHECK(off >= 10 && off <= 12, "back to FLARM 1 s after the fix got bad");
	/* good again, then 5 Hz only: never on */
	int on = 0;
	for (int i = 0; i < 150; i++, t += 0.2) {
		send_pvt(m, 30, 0, 12, 150, 3); usleep(2000); gnss_usb_poll(&g, t);
		if (g.active) on = 1;
	}
	CHECK(!on && g.rate < 8, "5 Hz receiver is not used");
	/* good at 10 Hz, but UTC not resolved (cold start, leap seconds unknown): never on */
	valid_flags = 0x03;
	for (int i = 0; i < 150; i++, t += 0.1) {
		send_pvt(m, 30, 0, 12, 150, 3); usleep(2000); gnss_usb_poll(&g, t);
		if (g.active) on = 1;
	}
	CHECK(!on && g.rate >= 8, "unresolved UTC (leap seconds unknown) is not used");
	valid_flags = 0x07;
	/* good at 10 Hz, then unplugged */
	for (int i = 0; i < 110; i++, t += 0.1) { send_pvt(m, 30, 0, 12, 150, 3); usleep(2000); gnss_usb_poll(&g, t); }
	CHECK(g.active, "on again");
	close(m);
	t += 0.1; gnss_usb_poll(&g, t);
	CHECK(!g.active && g.changed && g.state == GNSS_CLOSED, "unplugged: off at once, device closed");
	printf(fails ? "SOME FAILED\n" : "ALL OK\n");
	return fails != 0;
}
