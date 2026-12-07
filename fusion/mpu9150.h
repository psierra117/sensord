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
 * Driver for the InvenSense MPU-9150 (MPU-6050 accelerometer/gyro core)
 * on the OpenVario sensorboard (U1, I2C address 0x68).
 *
 * The INT pin of the MPU-9150 is not routed to the UEXT connector, so the
 * chip samples into its internal FIFO and sensord drains the FIFO from its
 * regular 12.5 ms measurement loop.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "imu_cal.h"

#define MPU9150_DEFAULT_ADDRESS 0x68
#define MPU9150_SAMPLE_RATE_HZ  100

#define IMU_ROTATION_AUTO  -1
#define IMU_ROTATION_OFF   -2

// Assembly orientation of the standard OpenVario with the sensorboard,
// device in landscape (rotation 0): board flat at the top of the housing,
// component side facing down, the edge with the pressure ports and
// connectors (low X in the layout) pointing in flight direction. U1 is
// placed rotated by 180 deg (pick and place): chip +X = layout -X = forward;
// turned upside down, chip +Z (out of the component side) = down and
// chip +Y = right.
#define MPU9150_DEFAULT_ORIENTATION "+x", "+y", "+z"


typedef struct {
	int fd;
	unsigned char address;
	unsigned char bus;

	// set by the config file: enable the driver at all
	bool enabled;
	// chip answered and was initialised
	bool present;

	// Effective mounting orientation: body axis i (X forward, Y right, Z down)
	// = axis_sign[i] * sensor axis axis_index[i]. It is composed of the
	// assembly orientation (base_*, sensorboard in the housing, device in
	// landscape) and the rotation of the whole device in the panel (90 deg
	// steps about body X), which is detected from gravity at startup.
	bool aligned;
	int axis_index[3];
	int axis_sign[3];

	int base_index[3];
	int base_sign[3];
	bool base_from_config;     // imu_orientation given (device assembled differently)

	// IMU_ROTATION_AUTO = detected from gravity, 0..3 = fixed,
	// IMU_ROTATION_OFF = imu_orientation is used as is
	int rotation_setting;
	int rotation;              // rotation in use, 0..3
	char rotation_source[24];  // how it was determined

	// gyro bias in the sensor frame, deg/s
	float gyro_bias[3];
	bool gyro_bias_from_config;

	// gyro bias estimation at startup
	double cal_sum[3];
	float cal_min[3];
	float cal_max[3];
	double cal_acc_sum[3];
	int cal_n;
	float cal_spread;       // largest gyro spread during the calibration (deg/s)

	// self calibration (accelerometer in the sensor frame, mounting trim
	// in the body frame), NULL = none
	const t_imu_cal *cal;
	// 1 g as the accelerometer shows it, for the startup checks
	float g_ref;
	// mean of the samples read by the last mpu9150_read_fifo() call,
	// sensor frame, without bias correction
	float acc[3];   // m/s^2, calibrated
	float acc_raw[3];   // m/s^2, as read (raw log)
	float gyro[3];  // deg/s
	int samples;

	// accumulators for the NMEA output period, sensor frame, bias corrected
	double acc_sum[3];
	double gyro_sum[3];
	int sum_n;

	unsigned long overflows;
	unsigned long errors;

	// AK8975 magnetometer inside the MPU-9150 (I2C bypass, address 0x0C),
	// single measurements at 10 Hz, values in the accelerometer/gyro sensor
	// frame (the AK8975 axes are swapped/inverted on the die), in uT
	bool mag_enabled;
	bool mag_present;
	float mag_asa[3];
	float mag[3];
	bool mag_new;
	unsigned mag_counter;
	unsigned long mag_errors;
} t_mpu9150;

int mpu9150_open(t_mpu9150 *sensor);
int mpu9150_init(t_mpu9150 *sensor);
int mpu9150_read_fifo(t_mpu9150 *sensor);
// Defaults before the config file: standard assembly, rotation from gravity
void mpu9150_defaults(t_mpu9150 *sensor);

// Assembly orientation (display in landscape): sensor axis (with sign) along
// body X, Y and Z, e.g. "+z" "+x" "+y". Returns 0 if valid.
int mpu9150_parse_orientation(t_mpu9150 *sensor, const char *x, const char *y, const char *z);

// Compose the effective orientation from the assembly and the rotation 0..3
// (device turned by rotation * 90 deg counter-clockwise as the pilot sees it)
void mpu9150_set_rotation(t_mpu9150 *sensor, int rotation, const char *source);

// After the startup calibration (IMU_ROTATION_AUTO): find the rotation of
// the device in the panel from the mean specific force, which points up
// (body -Z) on the ground and also in coordinated flight. A wing on the
// ground or a low tail tilt it by some 10 deg; up to 40 deg are accepted.
// Returns 0 = rotation set, 2 = no rotation fits (IMU axes not used),
// -1 = no data (IMU axes not used).
int mpu9150_detect_rotation(t_mpu9150 *sensor);

void mpu9150_calibration_start(t_mpu9150 *sensor);
void mpu9150_calibration_add(t_mpu9150 *sensor);
void mpu9150_set_gyro_bias(t_mpu9150 *sensor, const float bias[3]);
int mpu9150_calibration_finish(t_mpu9150 *sensor);

// Mean of the samples of the last mpu9150_read_fifo() call in the body frame:
// specific force in m/s^2, angular rate in rad/s with the gyro bias removed.
// Returns the number of samples, 0 if none or no orientation is set.
int mpu9150_last_body(const t_mpu9150 *sensor, float acc[3], float gyro_rad[3]);

// Magnetometer: init after mpu9150_init (enables the I2C bypass), returns 0
// if found. mpu9150_mag_poll() is called once per measurement loop and
// returns 1 when a new sample is in sensor->mag.
int mpu9150_mag_init(t_mpu9150 *sensor);
int mpu9150_mag_poll(t_mpu9150 *sensor);
// last magnetometer sample in the body frame (uT), 0 if not available
int mpu9150_mag_body(const t_mpu9150 *sensor, float m[3]);

// Mean over the NMEA output period in the body frame, bias corrected.
// Returns the number of samples (0 = nothing available) and resets the accumulators.
int mpu9150_take_mean(t_mpu9150 *sensor, float acc[3], float gyro[3]);
