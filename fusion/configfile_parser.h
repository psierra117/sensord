/*
	sensord - Sensor Interface for XCSoar Glide Computer - http://www.openvario.org/
    Copyright (C) 2014  The openvario project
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

#pragma once

#include "ms5611.h"
#include "ams5915.h"
#include "ads1110.h"
#include "ds2482.h"
#include "mpu9150.h"
#include "vario_fusion.h"

#include <stdio.h>

// vario sent to XCSoar, chosen by the pilot (vario_fusion classic|fusion|larus)
enum { VARIO_CLASSIC, VARIO_FUSION, VARIO_LARUS };

// "vario_fusion" value to VARIO_*: classic (also "on"), fusion (also "te"), larus
int vario_source_parse(const char *mode);
const char *vario_source_name(int source);

// attitude, heading and wind sent to XCSoar (nav_source fusion|larus)
enum { NAV_FUSION, NAV_LARUS };

typedef struct {
	char output_POV_E;
	char output_POV_P_Q;
	char output_POV_V;
	char output_POV_T;
	char output_POV_H;
	char output_POV_A_G;
	char raw_log_dir[160];
	char fusion_enabled;
	char vario_source;      // VARIO_CLASSIC, VARIO_FUSION or VARIO_LARUS (vario_fusion)
	int xcsoar_port;        // classic sensord only (OpenVario driver), not used here
	int larus_port;         // XCSoar device A, driver Larus: everything sensord_fusion sends
	float glider_mass;      // kg without water ballast (0: ballast from XCSoar not used)
	float ballast_max;      // kg water ballast at 100 %
	int gnss_port;          // GNSS from XCSoar (NmeaOut device, 0 = off)
	float gnss_latency;     // s, start value (adapted in flight)
	char gnss_usb[48];      // own u-blox receiver: device, "auto" or "off"
	char plane[160];        // aircraft: "auto" (XCSoar/OpenSoar profile), "off" or a .xcp file
	bool aoa_coeff_set;     // fusion_aoa_coeff given in sensord.conf (wins over the plane)
	char larus_nav;         // USB GNSS: Larus navigator for vario, attitude, heading, wind
	char nav_source;        // NAV_FUSION or NAV_LARUS: attitude, heading and wind sent
	char mag_3d;            // 3D magnetometer calibration of our heading filter (mag3d.h)
	char imu_autocal;       // IMU self calibration (imu_cal.h), default on
	char imu_require_cal;   // attitude and wind to XCSoar only with a calibrated accelerometer
	float vario_x_accel;
	double timing_log;
	double timing_mult;
	double timing_off;
} t_config;

int cfgfile_parser(FILE *, t_ms5611 *, t_ms5611 *, t_ams5915 *, t_ads1110 *, t_ds2482 *, t_mpu9150 *, t_vario_fusion *, t_config *);
