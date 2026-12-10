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
#include <math.h>
#include <stdint.h>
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

/* frames of class/id in buf; *len_out: payload length of the last one, *pl: its payload */
static int count_frames(const unsigned char *buf, long n, int cls, int id, int *len_out, const unsigned char **pl)
{
	int c = 0;
	for (long j = 0; j + 5 < n; j++)
		if (buf[j] == 0xB5 && buf[j + 1] == 0x62 && buf[j + 2] == cls && buf[j + 3] == id) {
			c++;
			if (len_out) *len_out = buf[j + 4] | buf[j + 5] << 8;
			if (pl) *pl = buf + j + 6;
		}
	return c;
}

static void send_ubx(int m, int cls, int id, const unsigned char *p, int len)
{
	unsigned char f[200];
	int n = ubx_frame(f, cls, id, p, len);
	if (write(m, f, n) != n) abort();
}

/* aiding: stored almanac/UTC/position back to a u-blox 7, FLARM time and
 * position, polls while the fix is good, file written again */
static void test_aiding(void)
{
	char path[256];
	snprintf(path, sizeof(path), "%s/test_usb_gnss_aidXXXXXX", getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp");
	int fd = mkstemp(path);
	FILE *fp = fd >= 0 ? fdopen(fd, "w") : NULL;
	if (fp == NULL) { printf("FAIL: no temporary file %s\n", path); fails++; return; }
	unsigned char hui[72] = {0}, alm[40] = {0}, buf[8192];
	hui[26] = 18; hui[68] = 0x07;
	put32(alm, 5); put32(alm + 4, 2400);
	fprintf(fp, "saved 1796000000\npos 50.000000 8.500000 700\nleap 18\nhui ");
	for (int i = 0; i < 72; i++) fprintf(fp, "%02x", hui[i]);
	fprintf(fp, "\nalm 5 ");
	for (int i = 0; i < 40; i++) fprintf(fp, "%02x", alm[i]);
	fprintf(fp, "\n");
	fclose(fp);

	int m = posix_openpt(O_RDWR | O_NOCTTY);
	grantpt(m); unlockpt(m);
	fcntl(m, F_SETFL, O_NONBLOCK);
	t_gnss_usb g;
	gnss_usb_init(&g, ptsname(m));
	gnss_usb_set_aid_file(&g, path);
	CHECK(g.alm_have[4] && g.hui_have && g.leap_have && g.pos_have, "aiding file loaded");
	double t = 500.0, flarm = 1796300000.0;
	gnss_usb_hint(&g, t, true, flarm, true, 48.49, 10.44);
	gnss_usb_poll(&g, t);
	/* no fix yet, then MON-VER of a u-blox 7 */
	send_pvt(m, 0, 0, 0, 9000, 0);
	usleep(2000); t += 0.1; gnss_usb_poll(&g, t);
	unsigned char ver[40] = {0};
	memcpy(ver, "1.00 (59842)", 12); memcpy(ver + 30, "00070000", 8);
	send_ubx(m, 0x0A, 0x04, ver, 40);
	usleep(2000);
	long n = 0;
	for (int i = 0; i < 20; i++, t += 0.1) {
		gnss_usb_poll(&g, t); usleep(1000);
		ssize_t r = read(m, buf + n, sizeof(buf) - n);
		if (r > 0) n += r;
	}
	int len = 0; const unsigned char *pl = NULL;
	CHECK(g.gen == 7, "u-blox 7 recognised");
	CHECK(count_frames(buf, n, 0x0B, 0x01, &len, &pl) == 1 && len == 48, "AID-INI sent once");
	if (pl) {
		unsigned flags = pl[44] | pl[45] << 8;
		unsigned week = pl[18] | pl[19] << 8;
		long tow = pl[20] | pl[21] << 8 | pl[22] << 16 | (long)pl[23] << 24;
		long lat = pl[0] | pl[1] << 8 | pl[2] << 16 | (long)pl[3] << 24;
		double gps = flarm + 0.1 * 1 - 315964800.0 + 18;
		printf("  AID-INI flags %#x week %u tow %ld ms lat %ld\n", flags, week, tow, lat);
		CHECK(flags == 0x23 && week == (unsigned)(gps / 604800) && labs(tow - (long)(fmod(gps, 604800) * 1000)) < 300 &&
		      lat == 484900000L, "AID-INI: FLARM position (LLA) and GPS time");
	}
	CHECK(count_frames(buf, n, 0x0B, 0x02, &len, NULL) == 1 && len == 72, "AID-HUI (UTC parameters) sent");
	CHECK(count_frames(buf, n, 0x0B, 0x30, &len, NULL) == 1 && len == 40, "AID-ALM sent for the stored satellite");

	/* good fix for 70 s: poll of HUI and ALM */
	n = 0;
	for (int i = 0; i < 700; i++, t += 0.1) {
		if (i == 620) {         /* the receiver answers the poll: satellite 7 new */
			put32(alm, 7);
			send_ubx(m, 0x0B, 0x30, alm, 40);
		}
		send_pvt(m, i / 10 % 60, (i % 10) * 100000000L, 12, 150, 3);
		usleep(300); gnss_usb_poll(&g, t);
		ssize_t r = read(m, buf + n, sizeof(buf) - n);
		if (r > 0 && n + r < (long)sizeof(buf)) n += r;
	}
	CHECK(count_frames(buf, n, 0x0B, 0x30, &len, NULL) == 1 && len == 0 &&
	      count_frames(buf, n, 0x0B, 0x02, &len, NULL) == 1 && len == 0, "almanac and UTC polled once after 60 s good fix");
	CHECK(count_frames(buf, n, 0x0B, 0x01, NULL, NULL) == 0, "no aiding with a fix");
	char line[300]; int alm7 = 0, pos = 0;
	fp = fopen(path, "r");
	while (fp && fgets(line, sizeof(line), fp)) {
		if (strncmp(line, "alm 7 ", 6) == 0) alm7 = 1;
		if (strncmp(line, "pos 48.49", 9) == 0) pos = 1;
	}
	if (fp) fclose(fp);
	if (!(alm7 && pos)) { char c[300]; snprintf(c, sizeof(c), "cat %s", path); if (system(c)) {} }
	CHECK(alm7 && pos, "file written with the new almanac and the position");
	close(m);
	unlink(path);
}


/* RTCM3 frame with CRC-24Q, payload = message number 4072 and some bytes */
static int rtcm_frame(unsigned char *f, int len)
{
	uint32_t crc = 0;
	f[0] = 0xD3; f[1] = (unsigned char)(len >> 8); f[2] = (unsigned char)len;
	for (int i = 0; i < len; i++) f[3 + i] = (unsigned char)(i == 0 ? 0xFE : i == 1 ? 0x80 : i * 7);
	for (int i = 0; i < len + 3; i++) {
		crc ^= (uint32_t)f[i] << 16;
		for (int k = 0; k < 8; k++) { crc <<= 1; if (crc & 0x1000000) crc ^= 0x1864CFB; }
	}
	f[len + 3] = (unsigned char)(crc >> 16); f[len + 4] = (unsigned char)(crc >> 8); f[len + 5] = (unsigned char)crc;
	return len + 6;
}

static void send_uniqid(int m, unsigned char last)
{
	unsigned char p[9] = { 1, 0, 0, 0, 0x12, 0x34, 0x56, 0x78, last };
	send_ubx(m, 0x27, 0x03, p, 9);
}

static void send_relpos(int m, double heading)
{
	unsigned char p[64] = {0};
	p[0] = 1; put32(p + 20, 120); put32(p + 24, (long)(heading * 1e5)); put32(p + 52, 30000);
	put32(p + 60, 0x137);
	send_ubx(m, 1, 0x3C, p, 64);
}

/* two ZED-F9P on USB: roles from the chip ID, RTCM from the base to the
 * rover, order of the antennas from the track over ground */
static void test_pair(void)
{
	char dir[256], l1[300], l2[300], pat[300];
	int ma = posix_openpt(O_RDWR | O_NOCTTY), mb = posix_openpt(O_RDWR | O_NOCTTY);
	unsigned char buf[8192], fr[300];
	t_gnss_usb g, g2;
	double t = 500.0;
	int i;

	grantpt(ma); unlockpt(ma); fcntl(ma, F_SETFL, O_NONBLOCK);
	grantpt(mb); unlockpt(mb); fcntl(mb, F_SETFL, O_NONBLOCK);
	snprintf(dir, sizeof(dir), "%s/test_usb_gnss_pairXXXXXX", getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp");
	if (!mkdtemp(dir)) abort();
	/* a = ttyACM0 (gets the lower ID: base), b = ttyACM1 (rover) */
	snprintf(l1, sizeof(l1), "%s/gnss-ublox-ttyACM0", dir);
	snprintf(l2, sizeof(l2), "%s/gnss-ublox-ttyACM1", dir);
	if (symlink(ptsname(ma), l1) || symlink(ptsname(mb), l2)) abort();
	snprintf(pat, sizeof(pat), "%s/gnss-ublox-*", dir);
	gnss_usb_scan_pattern(pat);
	gnss_usb_init(&g, "/nonexistent/gnss-ublox");
	gnss_usb_pair_init(&g, &g2, true);

	for (i = 0; i < 30; i++, t += 0.1) {
		send_pvt(ma, 1, 0, 12, 150, 3);
		send_pvt(mb, 1, 0, 12, 150, 3);
		if (i == 5) { send_uniqid(ma, 0x01); send_uniqid(mb, 0x02); }
		if (i == 5) { long r = read(ma, buf, sizeof(buf)); r = read(mb, buf, sizeof(buf)); (void)r; }
		usleep(2000);
		gnss_usb_poll(&g, t); gnss_usb_poll(&g2, t); gnss_usb_pair(&g, &g2, t);
	}
	CHECK(g.role == GNSS_ROLE_ROVER && g2.role == GNSS_ROLE_BASE && strcmp(g.device, l2) == 0,
	      "lower chip ID is the base, the other one the rover (main)");
	/* configuration of the roles */
	long na = read(ma, buf, sizeof(buf)), nb;
	int v = count_frames(buf, na, 6, 0x8A, NULL, NULL);
	nb = read(mb, buf, sizeof(buf));
	int vb = count_frames(buf, nb, 6, 0x8A, NULL, NULL);
	printf("  VALSET base %d, rover %d\n", v, vb);
	CHECK(v == 7 && vb == 9, "base: RTCM messages and output on USB; rover: RTCM in and RELPOSNED");

	/* RTCM from the base reaches the rover unchanged, a broken frame does not */
	int n1 = rtcm_frame(fr, 200);
	if (write(ma, fr, n1) != n1) abort();
	fr[50] ^= 1;
	if (write(ma, fr, n1) != n1) abort();
	fr[50] ^= 1;
	usleep(5000);
	t += 0.1; gnss_usb_poll(&g, t); gnss_usb_poll(&g2, t); gnss_usb_pair(&g, &g2, t);
	usleep(5000);
	nb = read(mb, buf, sizeof(buf));
	CHECK(nb == n1 && memcmp(buf, fr, (size_t)n1) == 0 && g2.rtcm_out == 1,
	      "RTCM frame forwarded to the rover, broken frame dropped");

	/* track 36.9 deg, 25 m/s; base-to-rover 216.9 deg: rover antenna behind */
	for (i = 0; i < 30; i++, t += 0.1) {
		send_pvt(mb, 2, 0, 12, 150, 3);
		usleep(1000);
		gnss_usb_poll(&g, t);
		send_relpos(mb, 216.87);
		usleep(1000);
		gnss_usb_poll(&g, t); gnss_usb_poll(&g2, t); gnss_usb_pair(&g, &g2, t);
		if (i == 5)
			CHECK(!g.relpos.valid, "heading of two antennas not used before the order is known");
	}
	printf("  flip %d, heading %.2f\n", g.flip, g.relpos.heading);
	CHECK(g.flip == 1 && g.relpos.valid && fabsf(g.relpos.heading - 36.87f) < 0.01f,
	      "order of the antennas learned from the track, heading turned by 180 deg");
	char s[160];
	gnss_usb_describe(&g2, t, s, sizeof(s)); printf("  %s\n", s);

	/* base unplugged: rover is a single receiver again */
	close(ma);
	for (i = 0; i < 5; i++, t += 0.1) {
		send_pvt(mb, 3, 0, 12, 150, 3); usleep(1000);
		gnss_usb_poll(&g, t); gnss_usb_poll(&g2, t); gnss_usb_pair(&g, &g2, t);
	}
	CHECK(g.role == GNSS_ROLE_SINGLE && g2.state == GNSS_CLOSED, "base unplugged: one receiver");
	close(mb);
	unlink(l1); unlink(l2); rmdir(dir);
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
	test_aiding();
	test_pair();
	printf(fails ? "SOME FAILED\n" : "ALL OK\n");
	return fails != 0;
}
