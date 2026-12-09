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
#include <math.h>
#include <stdint.h>
#include <stdio.h>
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

static const speed_t baud_codes[] = { B115200, B38400, B9600 };
static const unsigned baud_values[] = { 115200, 38400, 9600 };
#define N_BAUD ((int)(sizeof(baud_values) / sizeof(baud_values[0])))

static uint16_t u16(const unsigned char *p) { return (uint16_t)(p[0] | p[1] << 8); }
static uint32_t u32(const unsigned char *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
static int32_t i32(const unsigned char *p) { return (int32_t)u32(p); }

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
	// MON-VER: receiver type for the status
	send_frame(g, 0x0A, 0x04, NULL, 0);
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
}

void gnss_usb_init(t_gnss_usb *g, const char *device)
{
	memset(g, 0, sizeof(*g));
	g->fd = -1;
	g->state = GNSS_CLOSED;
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
	flags = u32(p + 60);
	g->relpos.heading = i32(p + 24) * 1e-5f;
	g->relpos.length = i32(p + 20) * 0.01f;
	g->relpos.heading_acc = u32(p + 52) * 1e-5f;
	// as Larus (sw_sensor GNSS.cpp): gnssFixOK, diffSoln, relPosValid,
	// fixed carrier solution, isMoving and relPosHeadingValid
	g->relpos.valid = (flags & 0x1ff) == 0x137;
	g->relpos.time = now;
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
	if (strcmp(hw, "00040007") == 0)
		snprintf(g->model, sizeof(g->model), "u-blox 6");
	else if (strcmp(hw, "00070000") == 0)
		snprintf(g->model, sizeof(g->model), "u-blox 7");
	else if (strcmp(hw, "00080000") == 0)
		snprintf(g->model, sizeof(g->model), "u-blox 8");
	else
		snprintf(g->model, sizeof(g->model), "hw %s", hw);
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
	if (n > 0 && n < size && g->relpos.valid)
		snprintf(s + n, (size_t)(size - n), ", 2 antennas %.1f deg", g->relpos.heading);
}
