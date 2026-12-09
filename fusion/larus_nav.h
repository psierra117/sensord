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
 * The navigator of the Larus flight sensor (larus/, unchanged sources of
 * larus-breeze/sw_algorithms_lib, Dr. Klaus Schaefer, GPL-3.0) for the
 * Single- or Dual-GNSS (own receiver on USB): AHRS with GNSS acceleration
 * (single antenna) or D-GNSS heading (two antennas), 3D magnetometer
 * calibration with the earth field model, GNSS/INS vario and wind.
 *
 * This adapter does what organizer_t does in the Larus firmware, with
 * sensord's own accelerometer calibration and mounting: the IMU data come
 * in the body frame (front, right, down) already.
 */

#pragma once

#include <stdbool.h>

#include "usb_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	float roll, pitch, heading;     // rad, heading true 0 .. 2 pi
	bool heading_dgnss;             // heading from two antennas
	float vario;                    // m/s, GNSS/INS vario (speed compensated)
	float vario_average;            // m/s
	float wind_n, wind_e;           // m/s, the air moves towards (instant)
	float wind_avg_n, wind_avg_e;   // m/s, average
	bool circling;
	bool airborne;
	float magnetic_disturbance;     // Larus: > 0.1 bad
	float air_density;              // kg/m^3, from GNSS altitude and pressure
	int mag_source;                 // LARUS_MAG_...
} t_larus_out;

// where the magnetometer calibration in use comes from
enum { LARUS_MAG_NONE, LARUS_MAG_SEED, LARUS_MAG_STORED, LARUS_MAG_LEARNED };

// store: file for the magnetometer calibration ("" = none); loads it
void larus_nav_init(const char *store);

/*
 * 3D magnetometer calibration of our heading filter (mag3d.h): a second
 * instance of the Larus calibrator (compass_calibrator_3D, unchanged),
 * independent of the one of the navigator. Per axis it fits
 * expected = c0 + c1 mx + c2 my + c3 mz over 2 x 20 heading sectors
 * (circles both ways), i.e. offset, gain and cross coupling (soft iron).
 */
void larus_mag3d_reset(void);           // forget the collected data
// one sample while circling: raw and expected field (uT, body frame), the
// reference heading (rad), its uncertainty (rad). true: all sectors full
bool larus_mag3d_learn(const float observed[3], const float expected[3], float heading,
		       bool turning_right, float error);
bool larus_mag3d_calculate(void);       // new parameters from the data, true if done
bool larus_mag3d_available(void);
void larus_mag3d_calibrate(const float in[3], float out[3]);
bool larus_mag3d_get(float p[12]);      // 3 axes x (c0, c1, c2, c3)
void larus_mag3d_set(const float p[12]);

// earth field model of Larus (from the World Magnetic Model, worldwide):
// declination (east) and inclination (down in the north), rad
bool larus_earth_field(double latitude, double longitude, float *declination, float *inclination);

// No Larus calibration stored yet: start from our magnetometer model
// (ground calibration or our heading filter: cockpit field in the body
// frame and earth field strength, uT) instead of the identity. Larus then
// treats it as an old calibration (circling both ways, averaged with the
// new result). Returns false if a stored Larus calibration is in use.
bool larus_nav_seed_mag(const float bias_ut[3], float field_ut);
// the same from our 3D calibration (mag3d.h): calibrated = p0 + p1..3 * m (uT)
bool larus_nav_seed_mag3d(const float p[12], float field_ut);

// first data after the receiver delivers a fix, as the firmware (on the
// ground or in steady straight flight, see larus_guard.h): altitude, earth
// field at the position, attitude from acceleration and magnetometer or
// the D-GNSS heading
void larus_nav_start(const t_gnss_fix *f, const t_gnss_relpos *r,
		     const float acc[3], const float mag_ut[3], float p_static_pa);

// start in flight from a known attitude (rad; heading true)
void larus_nav_start_from(const t_gnss_fix *f, const t_gnss_relpos *r,
			  float roll, float pitch, float heading, float p_static_pa);

// every NAV-PVT (10 Hz)
void larus_nav_gnss(const t_gnss_fix *f, const t_gnss_relpos *r);

// every IMU sample (100 Hz): specific force m/s^2, rate rad/s, body frame;
// magnetometer uT body frame (last sample); pressures Pa
void larus_nav_100hz(const float acc[3], const float gyro[3], const float mag_ut[3],
		     float p_static_pa, float p_pitot_pa);

// every 10th IMU sample; true when a landing was detected. A new
// magnetometer calibration is saved at once (Larus: after the landing; an
// OpenVario is often switched off before the landing is detected)
bool larus_nav_10hz(const t_gnss_fix *f, float p_static_pa);

void larus_nav_output(t_larus_out *o);

// write the magnetometer calibration if it changed since the last save
// (also called when the USB GNSS is no longer used)
void larus_nav_save(void);

#ifdef __cplusplus
}
#endif
