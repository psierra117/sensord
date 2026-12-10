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
 * Own GNSS receiver (u-blox, USB or USB-UART adapter) for sensord_fusion.
 *
 * The receiver is configured in RAM only (never in its flash): 10 Hz,
 * UBX NAV-PVT, dynamic model airborne < 4 g, NMEA output off. NAV-RELPOSNED
 * (heading from two antennas, ZED-F9P moving base) is read when the
 * receiver sends it.
 *
 * USB GNSS in use (Single- or Dual-GNSS): while the receiver delivers a good 3D fix at 8 Hz or more
 * (gnss_usb_good), sensord_fusion sends its position to XCSoar on the LARUS
 * connection ($GPRMC, $GPGGA as a LARUS does) and uses it instead of the
 * FLARM. Without it XCSoar and sensord_fusion use the FLARM as before.
 * Non-blocking: called every loop, never waits.
 *
 * Aiding: a receiver without flash or backup battery (VK-162) starts cold
 * every time. sensord_fusion keeps almanac, UTC parameters (leap seconds)
 * and the last position in a file next to sensord.conf and gives them
 * back at the start, with the time and position of the FLARM if it sends
 * them. Ephemerides are not kept (valid a few hours only).
 *  - u-blox 6/7: AID-ALM, AID-HUI polled while the fix is good, AID-INI,
 *    AID-HUI, AID-ALM at the start
 *  - u-blox 8 and newer: leap seconds from NAV-TIMELS, MGA-INI-POS_LLH and
 *    MGA-INI-TIME_UTC at the start
 *
 * Dual-GNSS with two ZED-F9P boards, both on USB (gnss_usb auto): the one
 * with the lower unique chip ID (SEC-UNIQID) is the moving base and sends
 * RTCM3 (4072.0, MSM4 of GPS, GLONASS, Galileo, BeiDou, 1230) on USB;
 * sensord_fusion checks each frame (CRC-24Q) and writes it to the other,
 * the rover, which sends NAV-PVT and NAV-RELPOSNED. No cable between the
 * boards, both configured in RAM at every plug-in like a single receiver.
 * Whether the rover antenna is ahead of the base or behind it is learned
 * from the track over ground above 8 m/s (take-off run: heading = track)
 * and kept in the aiding file; until then the heading of two antennas is
 * not used.
 */

#pragma once

#include <stdbool.h>

typedef struct {
	// time (UTC)
	bool time_valid, date_valid;
	bool time_resolved;        // UTC fully resolved (leap seconds known)
	int year, month, day, hour, min;
	double sec;                // incl. fraction
	// position
	double lat, lon;           // deg
	float h_msl, h_ell;        // m
	// velocity
	float vn, ve, vd;          // m/s
	float gspeed;              // m/s
	float track;               // deg
	// quality
	int fix_type;              // 0 none, 2 2D, 3 3D, 4 GNSS + dead reckoning
	bool fix_ok;               // gnssFixOK
	int num_sv;
	float hacc, vacc;          // m
	float sacc;                // m/s
	float pdop;
} t_gnss_fix;

typedef struct {
	bool valid;                // heading valid and accurate
	float heading;             // deg, from the base to the rover antenna
	float heading_acc;         // deg
	float length;              // m
	double time;               // monotonic s of the last message
} t_gnss_relpos;

enum {
	GNSS_ROLE_SINGLE,          // the only receiver (or not a pair of F9P)
	GNSS_ROLE_ROVER,           // gets the RTCM of the base, sends NAV-RELPOSNED
	GNSS_ROLE_BASE,            // moving base: RTCM3 to the rover
};

enum {
	GNSS_CLOSED,               // device not there
	GNSS_SEARCHING,            // open, looking for u-blox data (baud rate)
	GNSS_RUNNING,              // u-blox data seen, configured
};

typedef struct gnss_usb {
	char device[64];           // "" = off
	int fd;
	int state;
	double next_open;          // monotonic s
	double state_time;         // s, start of the current state / baud
	double last_config;
	double last_pvt;
	int baud_index;
	bool baud_switched;
	unsigned char rx[4096];    // an RTCM3 frame has up to 1029 bytes
	int rx_len;
	char model[40];            // from MON-VER, "" = not known yet

	t_gnss_fix fix;
	bool fix_new;              // set by gnss_usb_poll, cleared by the caller
	t_gnss_relpos relpos;      // heading of the aircraft (flip applied)
	float relpos_raw;          // deg, from the base to the rover antenna
	int flip;                  // rover antenna: -1 not known, 0 ahead of the base, 1 behind
	int flip_cand, flip_n;     // votes from the track over ground
	// Dual-GNSS with two receivers on USB
	int role;                  // GNSS_ROLE_*
	bool uid_have;
	unsigned long long uid;    // unique chip ID (SEC-UNIQID)
	struct gnss_usb *rtcm_to;  // base: the rover its RTCM goes to
	unsigned long rtcm_in, rtcm_out, rtcm_dropped;
	double rtcm_time;          // monotonic s of the last RTCM frame (base) or forwarded one (rover)
	bool aid_nosave;           // second receiver: reads the aiding file, never writes it
	bool pair_scan;            // second receiver: search /dev/gnss-ublox-* (gnss_usb auto)

	double pvt_times[16];      // receive times of the last NAV-PVT
	int pvt_head;
	float rate;                // Hz over the last second

	bool good;                 // this message: good enough to use (Single- or Dual-GNSS)
	double good_since, bad_since;
	bool active;               // in use (Single-/Dual-GNSS): XCSoar and the fusion use it
	bool changed;              // active changed in the last poll

	unsigned long frames, bad_frames, naks;

	// aiding (see above)
	char aid_file[200];        // "" = none
	int gen;                   // receiver generation from MON-VER: 0 not known, 6, 7, 8 = 8 or newer
	int aid_step;              // next aiding frame to send at the start, -1 done
	bool aid_time_sent;        // the start time went out with it
	double aid_poll;           // monotonic s of the next poll
	double aid_saved;          // monotonic s of the last save
	double aid_save_at;        // monotonic s to write the file (after a poll)
	bool aid_dirty;            // new data to save
	double aid_file_time;      // Unix time the data were saved (0: none)
	bool alm_have[32];
	unsigned char alm[32][40]; // AID-ALM payloads (u-blox 6/7)
	bool hui_have;
	unsigned char hui[72];     // AID-HUI payload (u-blox 6/7)
	bool leap_have;
	int leap;                  // s, GPS - UTC
	bool pos_have;             // last good position
	double pos_lat, pos_lon;
	float pos_alt;
	// time and position from another source (FLARM): for the start
	bool hint_time;
	double hint_unix, hint_mono;
	bool hint_pos;
	double hint_lat, hint_lon;
} t_gnss_usb;

void gnss_usb_init(t_gnss_usb *g, const char *device);
// two receivers on USB (gnss_usb auto): main is the one XCSoar and the
// fusion use (rover or single), second a possible moving base. With
// auto_scan the devices are found as /dev/gnss-ublox-* (udev rule).
void gnss_usb_pair_init(t_gnss_usb *main, t_gnss_usb *second, bool auto_scan);
// after gnss_usb_poll of both: device search, roles, RTCM forwarding
void gnss_usb_pair(t_gnss_usb *main, t_gnss_usb *second, double now);
// tests: glob pattern of the receivers instead of /dev/gnss-ublox-*
void gnss_usb_scan_pattern(const char *pattern);

// call every loop with the monotonic time
void gnss_usb_poll(t_gnss_usb *g, double now);

// $GPRMC / $GPGGA as a LARUS sends them; void = "no fix" sentences that make
// XCSoar drop this source at once (FLARM takes over)
void gnss_compose_rmc(char *s, const t_gnss_fix *f, bool valid);
void gnss_compose_gga(char *s, const t_gnss_fix *f, bool valid);

// file for the aiding data (loads it); "" = none
void gnss_usb_set_aid_file(t_gnss_usb *g, const char *path);
// UTC (Unix time) and position from another receiver (FLARM RMC), now =
// monotonic time it arrived
void gnss_usb_hint(t_gnss_usb *g, double now, bool have_time, double unix_time,
		   bool have_pos, double lat, double lon);

// one line for the status
void gnss_usb_describe(const t_gnss_usb *g, double now, char *s, int size);

// UBX frame with checksum (for the configuration and the tests)
int ubx_frame(unsigned char *out, int cls, int id, const unsigned char *payload, int len);
