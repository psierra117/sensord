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

#define MPU9150_DEFAULT_ADDRESS 0x68
#define MPU9150_SAMPLE_RATE_HZ  100

#define IMU_ROTATION_AUTO  -1
#define IMU_ROTATION_OFF   -2

// Assembly orientation of the standard OpenVario with the sensorboard,
// display in landscape (rotation 0): board flat at the top of the housing,
// component side facing down, the edge with the pressure ports and
// connectors (low X in the layout) pointing in flight direction. U1 is
// placed rotated by 180 deg (pick and place): chip +X = layout -X = forward;
// turned upside down, chip +Z (out of the component side) = down and
// chip +Y = right.
#define MPU9150_DEFAULT_ORIENTATION "+x", "+y", "+z"

// where OpenVario keeps the display rotation (0..3, fbcon=rotate values)
#define OV_BOOT_CONFIG "/boot/config.uEnv"
#define OV_FBCON_ROTATE "/sys/class/graphics/fbcon/rotate"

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
	// assembly orientation (base_*, sensorboard in the housing with the
	// display in the default landscape orientation) and the rotation of the
	// whole device in the panel (display_rotation, 90 deg steps about the
	// display normal = body X).
	bool aligned;
	int axis_index[3];
	int axis_sign[3];

	int base_index[3];
	int base_sign[3];
	bool base_from_config;     // imu_orientation given (device assembled differently)

	// -1 = automatic (from the OpenVario display rotation), 0..3 = fixed,
	// IMU_ROTATION_OFF = imu_orientation is used as is, no gravity check
	int rotation_setting;
	int display_rotation;      // rotation in use, 0..3
	char rotation_source[24];  // where display_rotation came from

	// gyro bias in the sensor frame, deg/s
	float gyro_bias[3];
	bool gyro_bias_from_config;

	// gyro bias estimation at startup
	double cal_sum[3];
	float cal_min[3];
	float cal_max[3];
	double cal_acc_sum[3];
	int cal_n;

	// mean of the samples read by the last mpu9150_read_fifo() call,
	// sensor frame, without bias correction
	float acc[3];   // m/s^2
	float gyro[3];  // deg/s
	int samples;

	// accumulators for the NMEA output period, sensor frame, bias corrected
	double acc_sum[3];
	double gyro_sum[3];
	int sum_n;

	unsigned long overflows;
	unsigned long errors;
} t_mpu9150;

int mpu9150_open(t_mpu9150 *sensor);
int mpu9150_init(t_mpu9150 *sensor);
int mpu9150_read_fifo(t_mpu9150 *sensor);
// Defaults before the config file: standard assembly, automatic rotation
void mpu9150_defaults(t_mpu9150 *sensor);

// Assembly orientation (display in landscape): sensor axis (with sign) along
// body X, Y and Z, e.g. "+z" "+x" "+y". Returns 0 if valid.
int mpu9150_parse_orientation(t_mpu9150 *sensor, const char *x, const char *y, const char *z);

// Display rotation of OpenVario: "rotation=" in boot_config, else the fbcon
// rotation. Returns 0..3, or -1 if unknown.
int mpu9150_read_display_rotation(const char *boot_config, const char *fbcon_rotate);

// Compose the effective orientation from the assembly and the rotation 0..3
void mpu9150_set_rotation(t_mpu9150 *sensor, int rotation, const char *source);

// After the startup calibration: check the rotation against gravity, the
// device must be at rest. Switches to the rotation gravity clearly points to.
// Returns 0 = consistent, 1 = corrected, 2 = no fit (assembly differs or not
// level), -1 = not checked (moving, too few samples, check disabled).
int mpu9150_check_rotation(t_mpu9150 *sensor);

void mpu9150_calibration_start(t_mpu9150 *sensor);
void mpu9150_calibration_add(t_mpu9150 *sensor);
int mpu9150_calibration_finish(t_mpu9150 *sensor);

// Mean of the samples of the last mpu9150_read_fifo() call in the body frame:
// specific force in m/s^2, angular rate in rad/s with the gyro bias removed.
// Returns the number of samples, 0 if none or no orientation is set.
int mpu9150_last_body(const t_mpu9150 *sensor, float acc[3], float gyro_rad[3]);

// Mean over the NMEA output period in the body frame, bias corrected.
// Returns the number of samples (0 = nothing available) and resets the accumulators.
int mpu9150_take_mean(t_mpu9150 *sensor, float acc[3], float gyro[3]);
