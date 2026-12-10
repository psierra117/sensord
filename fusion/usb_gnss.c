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

#include "usb_gnss.h"

#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

// good enough to use (Single- or Dual-GNSS)
#define GOOD_MIN_SV       6
#define GOOD_MAX_SACC     0.5f    // m/s
#define GOOD_MAX_HACC     10.0f   // m
#define GOOD_MIN_RATE     8.0f    // Hz
#define GOOD_TIME_ON      10.0    // s good in a row before it is used
#define BAD_TIME_OFF      1.0     // s not good before the FLARM takes over
#define PVT_TIMEOUT       0.5     // s without NAV-PVT: not used any more

#define REOPEN_TIME       2.0     // s between attempts to open the device
#define BAUD_TIME         2.5     // s per baud rate while searching
#define CONFIG_REPEAT     3.0     // s without NAV-PVT: configure again
#define SILENT_TIME       5.0     // s without any u-blox data: search again

#define AID_POLL_FIRST    60.0    // s of good fix before the first poll of the aiding data
#define AID_POLL_EVERY    600.0   // s between polls (the almanac takes 12.5 min to collect)
#define AID_SAVE_DELAY    5.0     // s after a poll: the answers are in, write the file
#define AID_ALM_MAX_AGE   (180.0 * 86400.0)  // s, older almanacs are not sent
#define AID_HINT_MAX_AGE  600.0   // s, time of the FLARM still used
#define AID_FRAMES_PER_LOOP 4     // aiding frames per poll (the USB buffer is small)
#define GPS_EPOCH_UNIX    315964800.0
#define FLIP_SPEED        8.0f    // m/s over ground: track tells which antenna is ahead
#define FLIP_VOTES        20      // agreeing RELPOSNED in a row (2 s at 10 Hz)
#define PAIR_SCAN_TIME    2.0     // s between searches for receivers (gnss_usb auto)
#define GNSS_SCAN_GLOB    "/dev/gnss-ublox-*"   // udev rule 99-sensord-gnss.rules
static const char *scan_glob = GNSS_SCAN_GLOB;
#define GNSS_SCAN_LINK    "/dev/gnss-ublox"     // older rule: one receiver
#define LEAP_DEFAULT      18      // s, GPS - UTC since 2017

static const speed_t baud_codes[] = { B115200, B38400, B9600 };
static const unsigned baud_values[] = { 115200, 38400, 9600 };
#define N_BAUD ((int)(sizeof(baud_values) / sizeof(baud_values[0])))

static uint16_t u16(const unsigned char *p) { return (uint16_t)(p[0] | p[1] << 8); }
static uint32_t u32(const unsigned char *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
static int32_t i32(const unsigned char *p) { return (int32_t)u32(p); }
static void put16(unsigned char *p, uint32_t v) { p[0] = (unsigned char)v; p[1] = (unsigned char)(v >> 8); }
static void put32(unsigned char *p, uint32_t v)
{
	int i;
	for (i = 0; i < 4; i++)
		p[i] = (unsigned char)(v >> (8 * i));
}

/* days since 1970-01-01 of a civil date */
static long days_from_civil(int y, int m, int d)
{
	int era, yoe, doy, doe;

	y -= m <= 2;
	era = (y >= 0 ? y : y - 399) / 400;
	yoe = y - era * 400;
	doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
	doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
	return (long)era * 146097 + doe - 719468;
}

int ubx_frame(unsigned char *out, int cls, int id, const unsigned char *payload, int len)
{
	unsigned char a = 0, b = 0;
	int i;

	out[0] = 0xB5;
	out[1] = 0x62;
	out[2] = (unsigned char)cls;
	out[3] = (unsigned char)id;
	out[4] = (unsigned char)(len & 0xFF);
	out[5] = (unsigned char)(len >> 8);
	if (len > 0)
		memcpy(out + 6, payload, (size_t)len);
	for (i = 2; i < 6 + len; i++) {
		a += out[i];
		b += a;
	}
	out[6 + len] = a;
	out[7 + len] = b;
	return 8 + len;
}

/* CRC-24Q of RTCM3 (polynomial 0x1864CFB) */
static uint32_t crc24q(const unsigned char *p, int n)
{
	uint32_t crc = 0;
	int i, k;

	for (i = 0; i < n; i++) {
		crc ^= (uint32_t)p[i] << 16;
		for (k = 0; k < 8; k++) {
			crc <<= 1;
			if (crc & 0x1000000)
				crc ^= 0x1864CFB;
		}
	}
	return crc & 0xFFFFFF;
}

static void send_frame(t_gnss_usb *g, int cls, int id, const unsigned char *payload, int len)
{
	unsigned char buf[128];
	int n = ubx_frame(buf, cls, id, payload, len);

	// the receiver buffer is large; drop it if the device is busy
	if (write(g->fd, buf, (size_t)n) != n) {
		// nothing to do: the configuration is sent again
	}
}

// UBX-CFG-VALSET, RAM layer only (never the flash of the receiver)
static int valset_key(unsigned char *p, uint32_t key, uint32_t value)
{
	int size, i;

	switch ((key >> 28) & 7) {
	case 1: case 2: size = 1; break;
	case 3: size = 2; break;
	default: size = 4; break;
	}
	for (i = 0; i < 4; i++)
		p[i] = (unsigned char)(key >> (8 * i));
	for (i = 0; i < size; i++)
		p[4 + i] = (unsigned char)(value >> (8 * i));
	return 4 + size;
}

static void send_valset(t_gnss_usb *g, const uint32_t *keys, const uint32_t *values, int n)
{
	unsigned char p[96] = { 0x00, 0x01, 0x00, 0x00 };   // version 0, layer RAM
	int len = 4, i;

	for (i = 0; i < n; i++)
		len += valset_key(p + len, keys[i], values[i]);
	send_frame(g, 0x06, 0x8A, p, len);
}

/*
 * Dual-GNSS with two F9P on USB (CFG-VALSET, RAM, one key per message so
 * that a key a firmware lacks rejects only itself):
 *  - base: RTCM3 4072.0 (moving base position), MSM4 of GPS, GLONASS,
 *    Galileo and BeiDou, 1230 (GLONASS biases) every epoch, RTCM3 output on USB
 *  - rover: RTCM3 input on USB, NAV-RELPOSNED on USB
 *  - otherwise: the RTCM output off again (a former base)
 */
static void configure_role(t_gnss_usb *g)
{
	static const uint32_t k_rtcm[] = {
		0x20910301,     // CFG-MSGOUT-RTCM_3X_TYPE4072_0_USB
		0x20910360,     // ..._TYPE1074_USB
		0x20910365,     // ..._TYPE1084_USB
		0x2091036a,     // ..._TYPE1094_USB
		0x2091036f,     // ..._TYPE1124_USB
		0x20910306,     // ..._TYPE1230_USB
	};
	uint32_t on = g->role == GNSS_ROLE_BASE ? 1 : 0;
	uint32_t k, v;
	int i;

	if (g->role == GNSS_ROLE_SINGLE && !g->uid_have)
		return;         // not an F9 (no SEC-UNIQID): nothing to undo
	for (i = 0; i < (int)(sizeof(k_rtcm) / sizeof(k_rtcm[0])); i++)
		send_valset(g, &k_rtcm[i], &on, 1);
	k = 0x10780004;         // CFG-USBOUTPROT-RTCM3X
	send_valset(g, &k, &on, 1);
	if (g->role == GNSS_ROLE_ROVER) {
		k = 0x10770004; // CFG-USBINPROT-RTCM3X
		v = 1;
		send_valset(g, &k, &v, 1);
		k = 0x20910090; // CFG-MSGOUT-UBX_NAV_RELPOSNED_USB
		send_valset(g, &k, &v, 1);
	}
}

/*
 * Configuration for both generations; each receiver rejects (NAK) the
 * messages it does not know, which does no harm:
 *  - u-blox 6/7/8: CFG-RATE, CFG-MSG, CFG-NAV5
 *  - u-blox 9/10 (F9P, M10): CFG-VALSET, separately per port, because a
 *    key the receiver lacks (USB on a MAX-M10) rejects the whole message
 */
static void configure(t_gnss_usb *g)
{
	static const unsigned char rate[] = { 100, 0, 1, 0, 1, 0 };          // 100 ms, GPS time
	static const unsigned char msg_pvt[] = { 0x01, 0x07, 0, 1, 0, 1, 0, 0 }; // UART1 + USB
	static const unsigned char msg_relpos[] = { 0x01, 0x3C, 0, 1, 0, 1, 0, 0 };
	unsigned char nav5[36] = { 0x01, 0x00, 8 };                           // dynModel airborne < 4 g
	static const uint32_t k_nav[] = { 0x30210001, 0x20110021 };          // RATE-MEAS, NAVSPG-DYNMODEL
	static const uint32_t v_nav[] = { 100, 8 };
	static const uint32_t k_uart[] = { 0x20910007, 0x209100bb, 0x209100ca, 0x209100c0,
					   0x209100c5, 0x209100ac, 0x209100b1 };
	static const uint32_t k_usb[] = { 0x20910009, 0x209100bd, 0x209100cc, 0x209100c2,
					  0x209100c7, 0x209100ae, 0x209100b3 };
	static const uint32_t v_msg[] = { 1, 0, 0, 0, 0, 0, 0 };             // NAV-PVT on, NMEA off
	unsigned char msg_nmea[8] = { 0xF0, 0 };
	int i;

	send_frame(g, 0x06, 0x08, rate, sizeof(rate));
	send_frame(g, 0x06, 0x01, msg_pvt, sizeof(msg_pvt));
	send_frame(g, 0x06, 0x24, nav5, sizeof(nav5));
	for (i = 0; i <= 5; i++) {      // GGA GLL GSA GSV RMC VTG off
		msg_nmea[1] = (unsigned char)i;
		send_frame(g, 0x06, 0x01, msg_nmea, sizeof(msg_nmea));
	}
	send_valset(g, k_nav, v_nav, 2);
	send_valset(g, k_uart, v_msg, 7);
	send_valset(g, k_usb, v_msg, 7);
	// a moving base rover (two F9P) already sends NAV-RELPOSNED if it was
	// set up so; ask for it in case it is not on (others reject it)
	send_frame(g, 0x06, 0x01, msg_relpos, sizeof(msg_relpos));
	// MON-VER: receiver type for the status; SEC-UNIQID: chip ID for the
	// roles of two F9P (others reject it)
	send_frame(g, 0x0A, 0x04, NULL, 0);
	send_frame(g, 0x27, 0x03, NULL, 0);
	configure_role(g);
}

// UART: switch the receiver to 115200 Bd (USB ignores this)
static void switch_baud(t_gnss_usb *g)
{
	unsigned char prt[20] = { 1, 0, 0, 0, 0xD0, 0x08, 0, 0 };   // UART1, 8N1
	static const uint32_t k[] = { 0x40520001 };                // CFG-UART1-BAUDRATE
	static const uint32_t v[] = { 115200 };
	uint32_t b = 115200;
	int i;

	for (i = 0; i < 4; i++)
		prt[8 + i] = (unsigned char)(b >> (8 * i));
	prt[12] = 0x07;         // in: UBX, NMEA, RTCM
	prt[14] = 0x03;         // out: UBX, NMEA
	send_frame(g, 0x06, 0x00, prt, sizeof(prt));
	send_valset(g, k, v, 1);
	tcdrain(g->fd);
}

static int set_baud(t_gnss_usb *g, int index)
{
	struct termios t;

	g->baud_index = index;
	if (tcgetattr(g->fd, &t) != 0)
		return -1;      // not a tty (tests): nothing to set
	cfmakeraw(&t);
	t.c_cflag |= CLOCAL | CREAD;
	// VMIN 1 with O_NONBLOCK: EAGAIN when there is nothing (with VMIN 0 a
	// tty returns 0, which could not be told apart from an unplugged device)
	t.c_cc[VMIN] = 1;
	t.c_cc[VTIME] = 0;
	cfsetispeed(&t, baud_codes[index]);
	cfsetospeed(&t, baud_codes[index]);
	tcflush(g->fd, TCIOFLUSH);
	return tcsetattr(g->fd, TCSANOW, &t);
}

static void close_device(t_gnss_usb *g, double now, const char *why)
{
	if (g->fd >= 0) {
		close(g->fd);
		fprintf(stderr, "USB GNSS: %s closed (%s)\n", g->device, why);
	}
	g->fd = -1;
	g->state = GNSS_CLOSED;
	g->next_open = now + REOPEN_TIME;
	g->rx_len = 0;
	g->good = false;
	g->good_since = g->bad_since = 0.0;
	g->relpos.valid = false;
	g->uid_have = false;
	g->flip_n = 0;
	g->role = GNSS_ROLE_SINGLE;     // found again after the next open
	g->rtcm_to = NULL;
	g->fix.fix_type = 0;
	g->fix.fix_ok = false;
	// a new receiver (or the same after a power cycle) gets the aiding again
	g->gen = 0;
	g->aid_step = 0;
	g->aid_time_sent = false;
	g->aid_poll = 0.0;
}

void gnss_usb_init(t_gnss_usb *g, const char *device)
{
	memset(g, 0, sizeof(*g));
	g->fd = -1;
	g->state = GNSS_CLOSED;
	g->leap = LEAP_DEFAULT;
	g->flip = -1;
	g->role = GNSS_ROLE_SINGLE;
	if (device != NULL)
		snprintf(g->device, sizeof(g->device), "%s", device);
}

static void update_rate(t_gnss_usb *g, double now)
{
	int i, n = 0;

	g->pvt_times[g->pvt_head] = now;
	g->pvt_head = (g->pvt_head + 1) % 16;
	for (i = 0; i < 16; i++)
		if (g->pvt_times[i] > now - 0.95 && g->pvt_times[i] <= now)
			n++;
	g->rate = (float)n;
}

static void handle_pvt(t_gnss_usb *g, const unsigned char *p, int len, double now)
{
	t_gnss_fix *f = &g->fix;
	bool good;

	if (len < 84)
		return;
	f->year = u16(p + 4);
	f->month = p[6];
	f->day = p[7];
	f->hour = p[8];
	f->min = p[9];
	f->sec = p[10] + i32(p + 16) * 1e-9;
	f->date_valid = (p[11] & 0x01) != 0;
	f->time_valid = (p[11] & 0x02) != 0;
	f->time_resolved = (p[11] & 0x04) != 0;
	f->fix_type = p[20];
	f->fix_ok = (p[21] & 0x01) != 0;
	f->num_sv = p[23];
	f->lon = i32(p + 24) * 1e-7;
	f->lat = i32(p + 28) * 1e-7;
	f->h_ell = i32(p + 32) * 1e-3f;
	f->h_msl = i32(p + 36) * 1e-3f;
	f->hacc = u32(p + 40) * 1e-3f;
	f->vacc = u32(p + 44) * 1e-3f;
	f->vn = i32(p + 48) * 1e-3f;
	f->ve = i32(p + 52) * 1e-3f;
	f->vd = i32(p + 56) * 1e-3f;
	f->gspeed = i32(p + 60) * 1e-3f;
	f->track = i32(p + 64) * 1e-5f;
	f->sacc = u32(p + 68) * 1e-3f;
	f->pdop = u16(p + 76) * 0.01f;
	g->fix_new = true;
	g->last_pvt = now;
	update_rate(g, now);

	// UTC must be fully resolved: after a cold start a u-blox 7 sends a
	// time off by the leap seconds it does not know yet (2 s measured, up
	// to 12.5 min until the satellites tell it); XCSoar would see the time
	// jump when it changes to the FLARM
	good = (f->fix_type == 3 || f->fix_type == 4) && f->fix_ok &&
	       f->time_valid && f->time_resolved &&
	       f->num_sv >= GOOD_MIN_SV && f->sacc <= GOOD_MAX_SACC &&
	       f->hacc <= GOOD_MAX_HACC && g->rate >= GOOD_MIN_RATE;
	if (good && !g->good)
		g->good_since = now;
	if (!good && (g->good || g->bad_since == 0.0))
		g->bad_since = now;
	g->good = good;
}

static void handle_relpos(t_gnss_usb *g, const unsigned char *p, int len, double now)
{
	uint32_t flags;

	if (len < 64 || p[0] != 0x01)
		return;
	bool ok;
	float h;

	flags = u32(p + 60);
	g->relpos_raw = i32(p + 24) * 1e-5f;
	g->relpos.length = i32(p + 20) * 0.01f;
	g->relpos.heading_acc = u32(p + 52) * 1e-5f;
	// as Larus (sw_sensor GNSS.cpp): gnssFixOK, diffSoln, relPosValid,
	// fixed carrier solution, isMoving and relPosHeadingValid
	ok = (flags & 0x1ff) == 0x137;

	/*
	 * Rover antenna ahead of the base or behind it: on the take-off run
	 * the heading is the track over ground, in flight it differs by the
	 * drift angle only (well below 45 deg). Learned again whenever the
	 * track says otherwise, so swapped antennas or boards are found.
	 */
	if (ok && g->fix.fix_ok && g->fix.gspeed > FLIP_SPEED && now - g->last_pvt < 0.3) {
		float d = fmodf(g->relpos_raw - g->fix.track + 540.0f, 360.0f) - 180.0f;
		int vote = fabsf(d) < 45.0f ? 0 : fabsf(d) > 135.0f ? 1 : -1;

		if (vote < 0) {
			g->flip_n = 0;
		} else if (vote == g->flip_cand) {
			if (++g->flip_n >= FLIP_VOTES && vote != g->flip) {
				fprintf(stderr, "USB GNSS: two antennas: rover antenna %s the base%s\n",
					vote ? "behind" : "ahead of", g->flip < 0 ? "" : " (changed)");
				g->flip = vote;
				g->aid_dirty = true;
				if (g->aid_save_at == 0.0)
					g->aid_save_at = now + AID_SAVE_DELAY;
			}
		} else {
			g->flip_cand = vote;
			g->flip_n = 1;
		}
	}
	h = g->relpos_raw + (g->flip == 1 ? 180.0f : 0.0f);
	g->relpos.heading = h >= 360.0f ? h - 360.0f : h;
	g->relpos.valid = ok && g->flip >= 0;
	g->relpos.time = now;
}

/* SEC-UNIQID: unique chip ID (5 bytes in version 1, 6 in version 2) */
static void handle_uniqid(t_gnss_usb *g, const unsigned char *p, int len)
{
	int n = len >= 10 && p[0] >= 2 ? 6 : 5, i;

	if (len < 9)
		return;
	g->uid = 0;
	for (i = 0; i < n; i++)
		g->uid = g->uid << 8 | p[4 + i];
	if (!g->uid_have)
		fprintf(stderr, "USB GNSS: %s chip ID %0*llx\n", g->device, 2 * n, g->uid);
	g->uid_have = true;
}

static void handle_monver(t_gnss_usb *g, const unsigned char *p, int len)
{
	char hw[11];
	int off;

	if (len < 40)
		return;
	memcpy(hw, p + 30, 10);
	hw[10] = '\0';
	// u-blox 6/7 send no "MOD=" extension: name the generation from the
	// hardware version
	if (strcmp(hw, "00040007") == 0) {
		snprintf(g->model, sizeof(g->model), "u-blox 6");
		g->gen = 6;
	} else if (strcmp(hw, "00070000") == 0) {
		snprintf(g->model, sizeof(g->model), "u-blox 7");
		g->gen = 7;
	} else {
		if (strcmp(hw, "00080000") == 0)
			snprintf(g->model, sizeof(g->model), "u-blox 8");
		else
			snprintf(g->model, sizeof(g->model), "hw %s", hw);
		g->gen = 8;     // 8 and newer: MGA aiding
	}
	for (off = 40; off + 30 <= len; off += 30) {
		char ext[31];
		memcpy(ext, p + off, 30);
		ext[30] = '\0';
		if (strncmp(ext, "MOD=", 4) == 0) {
			snprintf(g->model, sizeof(g->model), "%s", ext + 4);
			break;
		}
	}
	fprintf(stderr, "USB GNSS: receiver %s\n", g->model);
}

/* ------------------------------------------------------------- aiding -- */

/* AID-ALM answer: almanac of one satellite (40 bytes with data, 8 without) */
static void handle_aid_alm(t_gnss_usb *g, const unsigned char *p, int len)
{
	uint32_t sv;

	if (len != 40 || u32(p + 4) == 0)
		return;
	sv = u32(p);
	if (sv < 1 || sv > 32)
		return;
	if (!g->alm_have[sv - 1] || memcmp(g->alm[sv - 1], p, 40) != 0) {
		memcpy(g->alm[sv - 1], p, 40);
		g->alm_have[sv - 1] = true;
		g->aid_dirty = true;
	}
}

/* AID-HUI answer: health, UTC parameters (leap seconds), ionosphere */
static void handle_aid_hui(t_gnss_usb *g, const unsigned char *p, int len)
{
	int leap;

	if (len != 72 || !(u32(p + 68) & 0x02))      // utcValid
		return;
	leap = (int16_t)u16(p + 26);
	if (leap < 10 || leap > 60)
		return;
	if (!g->hui_have || memcmp(g->hui, p, 72) != 0) {
		memcpy(g->hui, p, 72);
		g->hui_have = true;
		g->aid_dirty = true;
	}
	if (!g->leap_have || g->leap != leap) {
		g->leap = leap;
		g->leap_have = true;
		g->aid_dirty = true;
	}
}

/* NAV-TIMELS (u-blox 8 and newer): leap seconds */
static void handle_timels(t_gnss_usb *g, const unsigned char *p, int len)
{
	int leap;

	if (len != 24 || !(p[23] & 0x01))           // validCurrLs
		return;
	leap = (int8_t)p[9];
	if (leap < 10 || leap > 60)
		return;
	if (!g->leap_have || g->leap != leap) {
		g->leap = leap;
		g->leap_have = true;
		g->aid_dirty = true;
	}
}

static double fix_unix(const t_gnss_fix *f)
{
	return days_from_civil(f->year, f->month, f->day) * 86400.0 + f->hour * 3600.0 + f->min * 60.0 + f->sec;
}

static int hex_in(const char *s, unsigned char *out, int n)
{
	int i;
	unsigned v;

	for (i = 0; i < n; i++) {
		if (sscanf(s + 2 * i, "%2x", &v) != 1)
			return -1;
		out[i] = (unsigned char)v;
	}
	return 0;
}

static void hex_out(FILE *fp, const unsigned char *p, int n)
{
	int i;

	for (i = 0; i < n; i++)
		fprintf(fp, "%02x", p[i]);
}

void gnss_usb_set_aid_file(t_gnss_usb *g, const char *path)
{
	char line[200];
	FILE *fp;
	int alms = 0;

	snprintf(g->aid_file, sizeof(g->aid_file), "%s", path ? path : "");
	if (g->aid_file[0] == '\0' || (fp = fopen(g->aid_file, "r")) == NULL)
		return;
	while (fgets(line, sizeof(line), fp)) {
		double t, lat, lon;
		float alt;
		int sv, leap;

		if (sscanf(line, "saved %lf", &t) == 1) {
			g->aid_file_time = t;
		} else if (sscanf(line, "pos %lf %lf %f", &lat, &lon, &alt) == 3) {
			if (fabs(lat) <= 90.0 && fabs(lon) <= 180.0 && alt > -500.0f && alt < 10000.0f) {
				g->pos_have = true;
				g->pos_lat = lat;
				g->pos_lon = lon;
				g->pos_alt = alt;
			}
		} else if (sscanf(line, "dualflip %d", &sv) == 1) {
			if (sv == 0 || sv == 1)
				g->flip = sv;
		} else if (sscanf(line, "leap %d", &leap) == 1) {
			if (leap >= 10 && leap <= 60) {
				g->leap = leap;
				g->leap_have = true;
			}
		} else if (strncmp(line, "hui ", 4) == 0) {
			g->hui_have = hex_in(line + 4, g->hui, 72) == 0;
		} else if (sscanf(line, "alm %d", &sv) == 1 && sv >= 1 && sv <= 32) {
			char *h = strchr(line + 4, ' ');
			if (h && hex_in(h + 1, g->alm[sv - 1], 40) == 0 && u32(g->alm[sv - 1]) == (uint32_t)sv) {
				g->alm_have[sv - 1] = true;
				alms++;
			}
		}
	}
	fclose(fp);
	if (!g->aid_nosave)
		fprintf(stderr, "USB GNSS: aiding data from %s: %d almanacs%s%s%s%s\n", g->aid_file, alms,
			g->hui_have ? ", UTC parameters" : "", g->leap_have ? ", leap seconds" : "",
			g->pos_have ? ", last position" : "",
			g->flip >= 0 ? ", order of the two antennas" : "");
}

static void aid_save(t_gnss_usb *g, double now)
{
	char tmp[220];
	FILE *fp;
	bool ok;
	int sv;

	if (g->aid_file[0] == '\0' || !g->aid_dirty || g->aid_nosave)
		return;
	g->aid_saved = now;
	snprintf(tmp, sizeof(tmp), "%s.tmp", g->aid_file);
	fp = fopen(tmp, "w");
	if (fp == NULL)
		return;
	g->aid_file_time = fix_unix(&g->fix);
	fprintf(fp, "# sensord_fusion: aiding data of the USB GNSS receiver (almanac, UTC parameters,\n"
		"# last position), written automatically, given to the receiver at the start\n");
	fprintf(fp, "saved %.0f\n", g->aid_file_time);
	if (g->pos_have)
		fprintf(fp, "pos %.6f %.6f %.0f\n", g->pos_lat, g->pos_lon, g->pos_alt);
	if (g->leap_have)
		fprintf(fp, "leap %d\n", g->leap);
	if (g->flip >= 0)
		fprintf(fp, "# two antennas: 0 rover antenna ahead of the base, 1 behind\n"
			"dualflip %d\n", g->flip);
	if (g->hui_have) {
		fprintf(fp, "hui ");
		hex_out(fp, g->hui, 72);
		fprintf(fp, "\n");
	}
	for (sv = 1; sv <= 32; sv++)
		if (g->alm_have[sv - 1]) {
			fprintf(fp, "alm %d ", sv);
			hex_out(fp, g->alm[sv - 1], 40);
			fprintf(fp, "\n");
		}
	ok = !ferror(fp);
	if (fclose(fp) == 0 && ok && rename(tmp, g->aid_file) == 0)
		g->aid_dirty = false;
}

void gnss_usb_hint(t_gnss_usb *g, double now, bool have_time, double unix_time,
		   bool have_pos, double lat, double lon)
{
	if (have_time && unix_time > 1.5e9) {
		g->hint_time = true;
		g->hint_unix = unix_time;
		g->hint_mono = now;
	}
	if (have_pos && fabs(lat) <= 90.0 && fabs(lon) <= 180.0 && !(lat == 0.0 && lon == 0.0)) {
		g->hint_pos = true;
		g->hint_lat = lat;
		g->hint_lon = lon;
	}
}

/* start position and time: AID-INI (u-blox 6/7) or MGA-INI (8 and newer) */
static int aid_send_ini(t_gnss_usb *g, double now)
{
	double lat, lon, t = 0.0;
	float alt = g->pos_have ? g->pos_alt : 0.0f;
	uint32_t acc_cm;
	bool pos = g->hint_pos || g->pos_have;
	bool time = g->hint_time && now - g->hint_mono < AID_HINT_MAX_AGE;
	int sent = 0;

	if (time)
		t = g->hint_unix + (now - g->hint_mono);
	lat = g->hint_pos ? g->hint_lat : g->pos_lat;
	lon = g->hint_pos ? g->hint_lon : g->pos_lon;
	// FLARM position (altitude from the file), else the last one (trailer)
	acc_cm = g->hint_pos ? (g->pos_have ? 50000u : 300000u) : 10000000u;
	if (g->gen <= 7) {
		unsigned char p[48];
		uint32_t flags = 0;

		memset(p, 0, sizeof(p));
		if (pos) {
			put32(p + 0, (uint32_t)(int32_t)lrint(lat * 1e7));
			put32(p + 4, (uint32_t)(int32_t)lrint(lon * 1e7));
			put32(p + 8, (uint32_t)(int32_t)lrint(alt * 100.0));
			put32(p + 12, acc_cm);
			flags |= 0x01 | 0x20;           // position valid, given as LLA
		}
		if (time) {
			double gps = t - GPS_EPOCH_UNIX + g->leap;
			uint32_t week = (uint32_t)(gps / 604800.0);
			double tow = gps - week * 604800.0;
			put16(p + 18, week);
			put32(p + 20, (uint32_t)(tow * 1000.0));
			put32(p + 28, 2000);            // ms: FLARM via XCSoar, about 1 s late
			flags |= 0x02;                  // time valid
		}
		if (!flags)
			return 0;
		put32(p + 44, flags);
		send_frame(g, 0x0B, 0x01, p, sizeof(p));
		return 1;
	}
	if (pos) {
		unsigned char p[20];
		memset(p, 0, sizeof(p));
		p[0] = 0x01;                            // MGA-INI-POS_LLH
		put32(p + 4, (uint32_t)(int32_t)lrint(lat * 1e7));
		put32(p + 8, (uint32_t)(int32_t)lrint(lon * 1e7));
		put32(p + 12, (uint32_t)(int32_t)lrint(alt * 100.0));
		put32(p + 16, acc_cm);
		send_frame(g, 0x13, 0x40, p, sizeof(p));
		sent++;
	}
	if (time) {
		unsigned char p[24];
		long days = (long)floor(t / 86400.0);
		double sod = t - days * 86400.0;
		long z = days + 719468, era = z / 146097, doe = z - era * 146097;
		long yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
		long doy = doe - (365 * yoe + yoe / 4 - yoe / 100), mp = (5 * doy + 2) / 153;
		int d = (int)(doy - (153 * mp + 2) / 5 + 1), m = (int)(mp < 10 ? mp + 3 : mp - 9);
		int y = (int)(yoe + era * 400 + (m <= 2));

		memset(p, 0, sizeof(p));
		p[0] = 0x10;                            // MGA-INI-TIME_UTC
		p[3] = (unsigned char)(g->leap_have ? g->leap : -128);
		put16(p + 4, (uint32_t)y);
		p[6] = (unsigned char)m;
		p[7] = (unsigned char)d;
		p[8] = (unsigned char)(sod / 3600.0);
		p[9] = (unsigned char)(fmod(sod, 3600.0) / 60.0);
		p[10] = (unsigned char)fmod(sod, 60.0);
		put32(p + 12, (uint32_t)((sod - floor(sod)) * 1e9));
		put16(p + 16, 2);                       // s
		send_frame(g, 0x13, 0x40, p, sizeof(p));
		sent++;
	}
	return sent;
}

/*
 * At the start (receiver known, no fix yet): position and time, then the
 * UTC parameters and the almanacs, a few frames per loop. A FLARM time
 * that arrives later is sent once more.
 */
static void aid_start(t_gnss_usb *g, double now)
{
	bool fixed = g->fix.fix_type >= 3 && g->fix.fix_ok;
	bool time = g->hint_time && now - g->hint_mono < AID_HINT_MAX_AGE;
	int n = 0;

	if (g->gen == 0 || fixed) {
		if (fixed)
			g->aid_step = -1;
		return;
	}
	if (g->aid_step < 0) {
		if (time && !g->aid_time_sent) {
			aid_send_ini(g, now);
			g->aid_time_sent = true;
			fprintf(stderr, "USB GNSS: aiding: time of the FLARM\n");
		}
		return;
	}
	if (g->aid_step == 0) {
		aid_send_ini(g, now);
		g->aid_time_sent = time;
		g->aid_step = 1;
		n++;
	}
	if (g->gen >= 8) {
		g->aid_step = -1;
		fprintf(stderr, "USB GNSS: aiding sent:%s%s%s\n", g->hint_pos || g->pos_have ? " position" : "",
			time ? " time" : "", g->leap_have ? " leap seconds" : "");
		return;
	}
	if (g->aid_step == 1) {
		if (g->hui_have)
			send_frame(g, 0x0B, 0x02, g->hui, 72);
		g->aid_step = 2;
		n++;
	}
	// almanacs: only if not too old (known only with a time)
	{
		double t = time ? g->hint_unix + (now - g->hint_mono) : 0.0;
		bool old = time && g->aid_file_time > 0.0 && t - g->aid_file_time > AID_ALM_MAX_AGE;
		int alms = 0, sv;

		while (g->aid_step >= 2 && g->aid_step < 34 && n < AID_FRAMES_PER_LOOP) {
			sv = g->aid_step - 1;
			if (g->alm_have[sv - 1] && !old) {
				send_frame(g, 0x0B, 0x30, g->alm[sv - 1], 40);
				n++;
			}
			g->aid_step++;
		}
		if (g->aid_step < 34)
			return;
		for (sv = 0; sv < 32; sv++)
			alms += g->alm_have[sv];
		fprintf(stderr, "USB GNSS: aiding sent:%s%s%s %d almanacs%s\n",
			g->hint_pos || g->pos_have ? " position" : "", time ? " time" : "",
			g->hui_have ? " UTC parameters," : "", old ? 0 : alms, old ? " (too old)" : "");
		g->aid_step = -1;
	}
}

/* while the fix is good: poll the data to keep, remember the position, save */
static void aid_keep(t_gnss_usb *g, double now)
{
	const t_gnss_fix *f = &g->fix;

	if (g->aid_file[0] == '\0' || g->gen == 0)
		return;
	if (g->good) {
		if (g->aid_poll == 0.0)
			g->aid_poll = now + AID_POLL_FIRST;
		if (now >= g->aid_poll) {
			g->aid_poll = now + AID_POLL_EVERY;
			if (g->gen <= 7) {
				send_frame(g, 0x0B, 0x02, NULL, 0);   // AID-HUI
				send_frame(g, 0x0B, 0x30, NULL, 0);   // AID-ALM, all satellites
			} else {
				send_frame(g, 0x01, 0x26, NULL, 0);   // NAV-TIMELS
			}
			g->aid_save_at = now + AID_SAVE_DELAY;
			// position: changes the file only if it moved more than about 1 km
			if (!g->pos_have || fabs(f->lat - g->pos_lat) > 0.01 || fabs(f->lon - g->pos_lon) > 0.015 ||
			    fabsf(f->h_msl - g->pos_alt) > 500.0f) {
				g->pos_have = true;
				g->pos_lat = f->lat;
				g->pos_lon = f->lon;
				g->pos_alt = f->h_msl;
				g->aid_dirty = true;
			}
		}
		// once per poll, with a resolved time (it is written into the file)
		if (g->aid_save_at > 0.0 && now >= g->aid_save_at) {
			g->aid_save_at = 0.0;
			aid_save(g, now);
		}
	}
}

static void handle_ubx(t_gnss_usb *g, int cls, int id, const unsigned char *p, int len, double now)
{
	if (cls == 0x01 && id == 0x07)
		handle_pvt(g, p, len, now);
	else if (cls == 0x01 && id == 0x3C)
		handle_relpos(g, p, len, now);
	else if (cls == 0x05 && id == 0x00)
		g->naks++;
	else if (cls == 0x0A && id == 0x04)
		handle_monver(g, p, len);
	else if (cls == 0x0B && id == 0x30)
		handle_aid_alm(g, p, len);
	else if (cls == 0x0B && id == 0x02)
		handle_aid_hui(g, p, len);
	else if (cls == 0x01 && id == 0x26)
		handle_timels(g, p, len);
	else if (cls == 0x27 && id == 0x03)
		handle_uniqid(g, p, len);
}

static bool nmea_ok(const unsigned char *s, int n)
{
	unsigned char x = 0;
	unsigned v;
	int i;

	for (i = 1; i < n && s[i] != '*'; i++)
		x ^= s[i];
	if (i + 2 >= n || sscanf((const char *)s + i + 1, "%2x", &v) != 1)
		return false;
	return v == x;
}

/* consume complete frames, returns the number of u-blox frames/sentences */
static int parse(t_gnss_usb *g, double now)
{
	unsigned char *b = g->rx;
	int i = 0, seen = 0;

	while (i < g->rx_len) {
		int left = g->rx_len - i;

		if (b[i] == 0xB5) {
			int len;
			unsigned char ca = 0, cb = 0;
			int k;

			if (left < 6)
				break;
			if (b[i + 1] != 0x62) {
				i++;
				continue;
			}
			len = u16(b + i + 4);
			if (len > (int)sizeof(g->rx) - 8) {
				i++;
				continue;
			}
			if (left < len + 8)
				break;
			for (k = 2; k < 6 + len; k++) {
				ca += b[i + k];
				cb += ca;
			}
			if (ca != b[i + 6 + len] || cb != b[i + 7 + len]) {
				g->bad_frames++;
				i++;
				continue;
			}
			g->frames++;
			seen++;
			handle_ubx(g, b[i + 2], b[i + 3], b + i + 6, len, now);
			i += len + 8;
		} else if (b[i] == 0xD3) {
			// RTCM3 (moving base): checked, then on to the rover
			int len, k;

			if (left < 3)
				break;
			len = (b[i + 1] & 0x03) << 8 | b[i + 2];
			if ((b[i + 1] & 0xFC) != 0 || len + 6 > (int)sizeof(g->rx)) {
				i++;
				continue;
			}
			if (left < len + 6)
				break;
			k = len + 3;
			if (crc24q(b + i, k) != ((uint32_t)b[i + k] << 16 | (uint32_t)b[i + k + 1] << 8 | b[i + k + 2])) {
				i++;
				continue;
			}
			g->rtcm_in++;
			g->rtcm_time = now;
			seen++;
			if (g->role == GNSS_ROLE_BASE && g->rtcm_to != NULL && g->rtcm_to->fd >= 0 &&
			    g->rtcm_to->state == GNSS_RUNNING) {
				if (write(g->rtcm_to->fd, b + i, (size_t)(len + 6)) == len + 6) {
					g->rtcm_out++;
					g->rtcm_to->rtcm_time = now;
				} else {
					g->rtcm_dropped++;
				}
			}
			i += len + 6;
		} else if (b[i] == '$') {
			unsigned char *e = memchr(b + i, '\n', (size_t)(left < 100 ? left : 100));

			if (e == NULL) {
				if (left < 100)
					break;
				i++;
				continue;
			}
			if (nmea_ok(b + i, (int)(e - (b + i))))
				seen++;     // NMEA from the receiver: the baud rate is right
			i = (int)(e - b) + 1;
		} else {
			i++;
		}
	}
	memmove(b, b + i, (size_t)(g->rx_len - i));
	g->rx_len -= i;
	return seen;
}

static void update_active(t_gnss_usb *g, double now)
{
	bool was = g->active;

	if (g->state != GNSS_RUNNING || now - g->last_pvt > PVT_TIMEOUT) {
		g->good = false;
		g->good_since = 0.0;
		g->active = false;
	} else if (!g->active) {
		g->active = g->good && now - g->good_since >= GOOD_TIME_ON;
	} else if (!g->good && now - g->bad_since >= BAD_TIME_OFF) {
		g->active = false;
	}
	g->changed = g->active != was;
	if (g->changed)
		fprintf(stderr, "USB GNSS: %s\n", g->active ?
			"good 3D fix at 10 Hz, used for XCSoar and the fusion" :
			"lost or not good enough, back to the FLARM");
}

void gnss_usb_poll(t_gnss_usb *g, double now)
{
	ssize_t n;

	if (g->device[0] == '\0')
		return;

	if (g->state == GNSS_CLOSED) {
		if (now < g->next_open) {
			update_active(g, now);
			return;
		}
		g->fd = open(g->device, O_RDWR | O_NOCTTY | O_NONBLOCK);
		if (g->fd < 0) {
			g->next_open = now + REOPEN_TIME;
			update_active(g, now);
			return;
		}
		fprintf(stderr, "USB GNSS: %s opened\n", g->device);
		g->state = GNSS_SEARCHING;
		g->state_time = now;
		g->baud_switched = false;
		g->model[0] = '\0';
		set_baud(g, 0);
	}

	for (;;) {
		if (g->rx_len >= (int)sizeof(g->rx))
			g->rx_len = 0;      // garbage: start again
		n = read(g->fd, g->rx + g->rx_len, sizeof(g->rx) - (size_t)g->rx_len);
		if (n > 0) {
			int seen;

			g->rx_len += (int)n;
			seen = parse(g, now);
			if (seen > 0) {
				g->state_time = now;
				if (g->state == GNSS_SEARCHING) {
					if (g->baud_index != 0 && !g->baud_switched) {
						fprintf(stderr, "USB GNSS: u-blox at %u Bd, switching to 115200\n",
							baud_values[g->baud_index]);
						switch_baud(g);
						g->baud_switched = true;
						set_baud(g, 0);
					} else {
						g->state = GNSS_RUNNING;
						g->last_config = now;
						configure(g);
					}
				}
			}
			continue;
		}
		if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
			close_device(g, now, n == 0 ? "end of data" : strerror(errno));
			update_active(g, now);
			return;
		}
		break;
	}

	if (g->state == GNSS_SEARCHING && now - g->state_time > BAUD_TIME) {
		// nothing recognised: next baud rate
		set_baud(g, (g->baud_index + 1) % N_BAUD);
		g->state_time = now;
	} else if (g->state == GNSS_RUNNING) {
		if (now - g->state_time > SILENT_TIME) {
			fprintf(stderr, "USB GNSS: no data, searching again\n");
			g->state = GNSS_SEARCHING;
			g->baud_switched = false;
			g->state_time = now;
			set_baud(g, 0);
		} else if (now - g->last_pvt > CONFIG_REPEAT && now - g->last_config > CONFIG_REPEAT) {
			// receiver restarted (no flash on a VK-162) or ignored us
			g->last_config = now;
			configure(g);
		}
	}
	if (g->relpos.valid && now - g->relpos.time > PVT_TIMEOUT)
		g->relpos.valid = false;
	if (g->state == GNSS_RUNNING) {
		aid_start(g, now);
		aid_keep(g, now);
	}
	update_active(g, now);
}

static unsigned char nmea_xor(const char *s)
{
	unsigned char x = 0;

	for (s++; *s && *s != '*'; s++)
		x ^= (unsigned char)*s;
	return x;
}

static void finish(char *s)
{
	size_t n = strlen(s);

	sprintf(s + n, "*%02X\r\n", nmea_xor(s));
}

static void fmt_time(char *out, const t_gnss_fix *f)
{
	long cs;

	if (!f->time_valid) {
		out[0] = '\0';
		return;
	}
	cs = lround((f->hour * 3600.0 + f->min * 60.0 + f->sec) * 100.0);
	if (cs < 0)
		cs += 8640000;
	cs %= 8640000;
	sprintf(out, "%02ld%02ld%02ld.%02ld", cs / 360000, cs / 6000 % 60, cs / 100 % 60, cs % 100);
}

static void fmt_angle(char *out, double deg, int deg_digits)
{
	// ddmm.mmmmm / dddmm.mmmmm, rounded without a 60.00000 minute
	long m = lround(fabs(deg) * 60.0 * 100000.0);

	sprintf(out, "%0*ld%02ld.%05ld", deg_digits, m / 6000000, m % 6000000 / 100000, m % 100000);
}

void gnss_compose_rmc(char *s, const t_gnss_fix *f, bool valid)
{
	char t[32], date[16] = "", lat[32], lon[32];

	fmt_time(t, f);
	if (f->date_valid)
		sprintf(date, "%02d%02d%02d", f->day % 100, f->month % 100, f->year % 100);
	if (!valid) {
		sprintf(s, "$GPRMC,%s,V,,,,,,,%s,,,N", t, date);
	} else {
		fmt_angle(lat, f->lat, 2);
		fmt_angle(lon, f->lon, 3);
		sprintf(s, "$GPRMC,%s,A,%s,%c,%s,%c,%.2f,%.1f,%s,,,A", t,
			lat, f->lat < 0 ? 'S' : 'N', lon, f->lon < 0 ? 'W' : 'E',
			f->gspeed * 1.943844f, f->track < 0 ? f->track + 360.0f : f->track, date);
	}
	finish(s);
}

void gnss_compose_gga(char *s, const t_gnss_fix *f, bool valid)
{
	char t[32], lat[32], lon[32];

	fmt_time(t, f);
	if (!valid) {
		sprintf(s, "$GPGGA,%s,,,,,0,00,,,M,,M,,", t);
	} else {
		fmt_angle(lat, f->lat, 2);
		fmt_angle(lon, f->lon, 3);
		sprintf(s, "$GPGGA,%s,%s,%c,%s,%c,1,%02d,%.1f,%.1f,M,%.1f,M,,", t,
			lat, f->lat < 0 ? 'S' : 'N', lon, f->lon < 0 ? 'W' : 'E',
			f->num_sv > 99 ? 99 : f->num_sv, f->pdop, f->h_msl, f->h_ell - f->h_msl);
	}
	finish(s);
}

void gnss_usb_describe(const t_gnss_usb *g, double now, char *s, int size)
{
	const t_gnss_fix *f = &g->fix;
	const char *fix;
	int n;

	if (g->device[0] == '\0') {
		snprintf(s, (size_t)size, "USB GNSS: off");
		return;
	}
	if (g->state == GNSS_CLOSED) {
		snprintf(s, (size_t)size, "USB GNSS: not connected");
		return;
	}
	if (g->state == GNSS_SEARCHING) {
		snprintf(s, (size_t)size, "USB GNSS: no u-blox data yet");
		return;
	}
	fix = now - g->last_pvt > PVT_TIMEOUT ? "no data" :
	      f->fix_type >= 3 && f->fix_ok ? "3D" : f->fix_type == 2 ? "2D" : "no";
	n = snprintf(s, (size_t)size, "USB GNSS%s%s: %s fix, %d sats, %.0f Hz, %.2f m/s, %s",
		     g->model[0] ? " " : "", g->model, fix, f->num_sv, g->rate, f->sacc,
		     g->active ? (g->relpos.valid ? "in use (Dual-GNSS)" : "in use (Single-GNSS)") :
		     g->good ? "good, waiting 10 s" :
		     f->fix_type >= 3 && f->fix_ok && !f->time_resolved ? "waiting for UTC (leap seconds)" :
		     "not good enough");
	if (n <= 0 || n >= size)
		return;
	if (g->role == GNSS_ROLE_BASE)
		snprintf(s + n, (size_t)(size - n), ", moving base, %lu RTCM frames to the rover%s",
			 g->rtcm_out, g->rtcm_dropped ? " (some lost)" : "");
	else if (g->relpos.valid)
		snprintf(s + n, (size_t)(size - n), ", 2 antennas %.1f deg", g->relpos.heading);
	else if (g->role == GNSS_ROLE_ROVER || (g->rtcm_time > 0.0 && now - g->rtcm_time < 2.0))
		snprintf(s + n, (size_t)(size - n), ", 2 antennas: %s",
			 now - g->rtcm_time > 2.0 ? "no RTCM from the base" :
			 g->flip < 0 ? "order not known yet (take-off run)" : "no fixed solution yet");
}

/* ------------------------------------------- two receivers (Dual-GNSS) -- */

void gnss_usb_scan_pattern(const char *pattern)
{
	scan_glob = pattern;
}

void gnss_usb_pair_init(t_gnss_usb *main, t_gnss_usb *second, bool auto_scan)
{
	gnss_usb_init(second, NULL);
	second->aid_nosave = true;
	// auto: the devices come from the search; named device: one receiver
	second->pair_scan = auto_scan && main->device[0] != '\0';
}

static bool device_used(const t_gnss_usb *g, const char *dev)
{
	return g->device[0] != '\0' && strcmp(g->device, dev) == 0;
}

/* /dev/gnss-ublox-* (one per receiver), else the old single link */
static void scan(t_gnss_usb *main, t_gnss_usb *second)
{
	glob_t gl;
	size_t i;

	if (glob(scan_glob, 0, NULL, &gl) != 0) {
		if (main->state == GNSS_CLOSED)
			snprintf(main->device, sizeof(main->device), "%s", GNSS_SCAN_LINK);
		return;
	}
	// a closed device whose link is gone: free it for another one
	for (i = 0; i < gl.gl_pathc; i++)
		if (device_used(main, gl.gl_pathv[i]))
			break;
	if (main->state == GNSS_CLOSED && i == gl.gl_pathc) {
		for (i = 0; i < gl.gl_pathc; i++)
			if (!device_used(second, gl.gl_pathv[i]) || second->state == GNSS_CLOSED) {
				if (strcmp(main->device, gl.gl_pathv[i]) != 0)
					main->next_open = 0.0;
				snprintf(main->device, sizeof(main->device), "%s", gl.gl_pathv[i]);
				break;
			}
	}
	if (second->state == GNSS_CLOSED) {
		second->device[0] = '\0';
		for (i = 0; i < gl.gl_pathc; i++)
			if (!device_used(main, gl.gl_pathv[i])) {
				snprintf(second->device, sizeof(second->device), "%s", gl.gl_pathv[i]);
				second->next_open = 0.0;
				break;
			}
	}
	globfree(&gl);
}

static void swap_receivers(t_gnss_usb *main, t_gnss_usb *second)
{
	t_gnss_usb t = *main;
	int flip = main->flip;

	*main = *second;
	*second = t;
	main->pair_scan = false;
	second->pair_scan = true;
	// what belongs to the aircraft stays with the receiver that is used
	main->flip = flip;
	main->flip_n = 0;
	second->flip = -1;
	main->aid_nosave = false;
	second->aid_nosave = true;
	// the former one was in use: XCSoar must drop it at once (void RMC)
	main->changed = t.active != main->active;
	second->active = false;
}

static void set_role(t_gnss_usb *g, int role, t_gnss_usb *to)
{
	g->rtcm_to = to;
	if (g->role == role)
		return;
	g->role = role;
	if (g->state == GNSS_RUNNING)
		configure_role(g);
}

void gnss_usb_pair(t_gnss_usb *main, t_gnss_usb *second, double now)
{
	static double next_scan;
	bool pair;

	if (!second->pair_scan)
		return;         // a named device: one receiver only
	if (now >= next_scan) {
		next_scan = now + PAIR_SCAN_TIME;
		scan(main, second);
	}
	pair = main->state == GNSS_RUNNING && second->state == GNSS_RUNNING &&
	       main->uid_have && second->uid_have && main->uid != second->uid;
	if (!pair) {
		if (main->role != GNSS_ROLE_SINGLE)
			fprintf(stderr, "USB GNSS: one receiver only, no RTCM\n");
		set_role(main, GNSS_ROLE_SINGLE, NULL);
		set_role(second, GNSS_ROLE_SINGLE, NULL);
		return;
	}
	// lower chip ID = moving base; the rover is the one that is used
	if (main->uid < second->uid) {
		fprintf(stderr, "USB GNSS: %s is the moving base, %s the rover\n",
			main->device, second->device);
		swap_receivers(main, second);
		main->role = second->role = GNSS_ROLE_SINGLE;   // configured again below
	}
	if (main->role != GNSS_ROLE_ROVER)
		fprintf(stderr, "USB GNSS: two receivers, RTCM from %s to %s\n",
			second->device, main->device);
	set_role(main, GNSS_ROLE_ROVER, NULL);
	set_role(second, GNSS_ROLE_BASE, main);
}
