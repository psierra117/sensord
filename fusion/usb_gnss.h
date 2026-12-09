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
	GNSS_CLOSED,               // device not there
	GNSS_SEARCHING,            // open, looking for u-blox data (baud rate)
	GNSS_RUNNING,              // u-blox data seen, configured
};

typedef struct {
	char device[64];           // "" = off
	int fd;
	int state;
	double next_open;          // monotonic s
	double state_time;         // s, start of the current state / baud
	double last_config;
	double last_pvt;
	int baud_index;
	bool baud_switched;
	unsigned char rx[1024];
	int rx_len;
	char model[40];            // from MON-VER, "" = not known yet

	t_gnss_fix fix;
	bool fix_new;              // set by gnss_usb_poll, cleared by the caller
	t_gnss_relpos relpos;

	double pvt_times[16];      // receive times of the last NAV-PVT
	int pvt_head;
	float rate;                // Hz over the last second

	bool good;                 // this message: good enough to use (Single- or Dual-GNSS)
	double good_since, bad_since;
	bool active;               // in use (Single-/Dual-GNSS): XCSoar and the fusion use it
	bool changed;              // active changed in the last poll

	unsigned long frames, bad_frames, naks;
} t_gnss_usb;

void gnss_usb_init(t_gnss_usb *g, const char *device);

// call every loop with the monotonic time
void gnss_usb_poll(t_gnss_usb *g, double now);

// $GPRMC / $GPGGA as a LARUS sends them; void = "no fix" sentences that make
// XCSoar drop this source at once (FLARM takes over)
void gnss_compose_rmc(char *s, const t_gnss_fix *f, bool valid);
void gnss_compose_gga(char *s, const t_gnss_fix *f, bool valid);

// one line for the status
void gnss_usb_describe(const t_gnss_usb *g, double now, char *s, int size);

// UBX frame with checksum (for the configuration and the tests)
int ubx_frame(unsigned char *out, int cls, int id, const unsigned char *payload, int len);
