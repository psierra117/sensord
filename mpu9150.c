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

#include "mpu9150.h"
#include "log.h"

#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

// MPU-6050 core registers
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_FIFO_EN       0x23
#define REG_INT_PIN_CFG   0x37
#define REG_INT_ENABLE    0x38
#define REG_USER_CTRL     0x6A
#define REG_PWR_MGMT_1    0x6B
#define REG_PWR_MGMT_2    0x6C
#define REG_FIFO_COUNTH   0x72
#define REG_FIFO_R_W      0x74
#define REG_WHO_AM_I      0x75

#define USER_CTRL_FIFO_EN    0x40
#define USER_CTRL_FIFO_RESET 0x04
#define FIFO_EN_GYRO_ACCEL   0x78   // XG, YG, ZG, ACCEL
#define PWR_MGMT_1_RESET     0x80
#define PWR_MGMT_1_CLK_PLL_X 0x01

#define FIFO_SIZE         1024
#define SAMPLE_BYTES      12        // accel X,Y,Z + gyro X,Y,Z, big endian int16
#define MAX_READ_SAMPLES  20        // 200 ms at 100 Hz, more means we fell behind

// ±8 g and ±500 °/s
#define ACCEL_CONFIG_8G   0x10
#define GYRO_CONFIG_500   0x08
#define ACCEL_LSB_PER_G   4096.0f
#define GYRO_LSB_PER_DPS  65.5f
#define STANDARD_GRAVITY  9.80665f

// DLPF 44 Hz (accel) / 42 Hz (gyro), gyro output rate 1 kHz
#define DLPF_CFG_42HZ     0x03

// gyro bias calibration: largest allowed spread (max - min) of the
// averaged readings while the aircraft is assumed to stand still
#define CAL_MAX_SPREAD_DPS 3.0f
#define CAL_MIN_SAMPLES    50

static int write_reg(t_mpu9150 *sensor, uint8_t reg, uint8_t value)
{
	uint8_t buf[2] = { reg, value };

	if (write(sensor->fd, buf, 2) != 2) {
		sensor->errors++;
		return -1;
	}
	return 0;
}

static int read_regs(t_mpu9150 *sensor, uint8_t reg, uint8_t *data, uint16_t len)
{
	struct i2c_msg msgs[2] = {
		{ .addr = sensor->address, .flags = 0,        .len = 1,   .buf = &reg },
		{ .addr = sensor->address, .flags = I2C_M_RD, .len = len, .buf = data },
	};
	struct i2c_rdwr_ioctl_data xfer = { .msgs = msgs, .nmsgs = 2 };

	if (ioctl(sensor->fd, I2C_RDWR, &xfer) != 2) {
		sensor->errors++;
		return -1;
	}
	return 0;
}

static int fifo_reset(t_mpu9150 *sensor)
{
	if (write_reg(sensor, REG_USER_CTRL, USER_CTRL_FIFO_RESET) < 0)
		return -1;
	return write_reg(sensor, REG_USER_CTRL, USER_CTRL_FIFO_EN);
}

int mpu9150_open(t_mpu9150 *sensor)
{
	char i2c_dev[PATH_MAX] = {0};
	uint8_t who_am_i = 0;

	sensor->present = false;
	snprintf(i2c_dev, sizeof(i2c_dev), "/dev/i2c-%hhu", sensor->bus);

	sensor->fd = open(i2c_dev, O_RDWR);
	if (sensor->fd < 0) {
		fprintf(stderr, "MPU9150: error opening %s: %s\n", i2c_dev, strerror(errno));
		return 1;
	}

	if (ioctl(sensor->fd, I2C_SLAVE, sensor->address) < 0) {
		fprintf(stderr, "MPU9150: ioctl error: %s\n", strerror(errno));
		close(sensor->fd);
		sensor->fd = -1;
		return 1;
	}

	if (read_regs(sensor, REG_WHO_AM_I, &who_am_i, 1) < 0) {
		fprintf(stderr, "MPU9150: no answer on %s address 0x%02x\n", i2c_dev, sensor->address);
		close(sensor->fd);
		sensor->fd = -1;
		return 1;
	}

	// WHO_AM_I holds bits 6:1 of the I2C address, independent of AD0:
	// 0x68 for MPU-6050/MPU-9150
	if ((who_am_i & 0x7E) != 0x68) {
		fprintf(stderr, "MPU9150: unexpected WHO_AM_I 0x%02x on address 0x%02x\n", who_am_i, sensor->address);
		close(sensor->fd);
		sensor->fd = -1;
		return 1;
	}

	debug_print("Opened MPU9150 on %s with address 0x%x\n", i2c_dev, sensor->address);
	return 0;
}

int mpu9150_init(t_mpu9150 *sensor)
{
	int err = 0;

	// device reset, then wait for the chip to come back
	err |= write_reg(sensor, REG_PWR_MGMT_1, PWR_MGMT_1_RESET);
	usleep(100000);

	// wake up, clock from the X gyro PLL (more stable than the internal oscillator)
	err |= write_reg(sensor, REG_PWR_MGMT_1, PWR_MGMT_1_CLK_PLL_X);
	usleep(10000);
	err |= write_reg(sensor, REG_PWR_MGMT_2, 0x00);

	err |= write_reg(sensor, REG_CONFIG, DLPF_CFG_42HZ);
	err |= write_reg(sensor, REG_SMPLRT_DIV, (1000 / MPU9150_SAMPLE_RATE_HZ) - 1);
	err |= write_reg(sensor, REG_GYRO_CONFIG, GYRO_CONFIG_500);
	err |= write_reg(sensor, REG_ACCEL_CONFIG, ACCEL_CONFIG_8G);

	// no interrupts (INT is not connected), no aux I2C master, no bypass
	err |= write_reg(sensor, REG_INT_ENABLE, 0x00);
	err |= write_reg(sensor, REG_INT_PIN_CFG, 0x00);

	// FIFO: accelerometer and gyro, no temperature
	err |= write_reg(sensor, REG_FIFO_EN, FIFO_EN_GYRO_ACCEL);
	err |= fifo_reset(sensor);

	if (err) {
		fprintf(stderr, "MPU9150: initialisation failed\n");
		sensor->present = false;
		return 1;
	}

	sensor->present = true;
	sensor->acc_sum[0] = sensor->acc_sum[1] = sensor->acc_sum[2] = 0.0;
	sensor->gyro_sum[0] = sensor->gyro_sum[1] = sensor->gyro_sum[2] = 0.0;
	sensor->sum_n = 0;
	sensor->samples = 0;
	fprintf(stderr, "MPU9150: running at %d Hz, +-8 g, +-500 deg/s\n", MPU9150_SAMPLE_RATE_HZ);
	return 0;
}

static inline int16_t be16(const uint8_t *p)
{
	return (int16_t)((p[0] << 8) | p[1]);
}

/**
* @brief Drain the MPU-9150 FIFO
* @return number of samples read, 0 if none, -1 on error
*
* Updates sensor->acc / sensor->gyro with the mean of the samples read in this
* call (sensor frame, no bias correction) and adds the bias corrected samples
* to the accumulators for the NMEA output.
*/
int mpu9150_read_fifo(t_mpu9150 *sensor)
{
	uint8_t buf[MAX_READ_SAMPLES * SAMPLE_BYTES];
	uint8_t cnt[2];
	int count, n, i, k;
	float acc[3] = {0, 0, 0}, gyro[3] = {0, 0, 0};

	sensor->samples = 0;
	if (!sensor->present)
		return 0;

	if (read_regs(sensor, REG_FIFO_COUNTH, cnt, 2) < 0)
		return -1;
	count = (cnt[0] << 8) | cnt[1];

	// a (nearly) full FIFO has lost samples and may be misaligned
	if (count > FIFO_SIZE - SAMPLE_BYTES || count % SAMPLE_BYTES) {
		if (count > FIFO_SIZE - SAMPLE_BYTES)
			sensor->overflows++;
		ddebug_print("MPU9150: FIFO count %d, resetting\n", count);
		fifo_reset(sensor);
		return 0;
	}

	n = count / SAMPLE_BYTES;
	if (n == 0)
		return 0;
	if (n > MAX_READ_SAMPLES)
		n = MAX_READ_SAMPLES;

	if (read_regs(sensor, REG_FIFO_R_W, buf, n * SAMPLE_BYTES) < 0)
		return -1;

	for (i = 0; i < n; i++) {
		const uint8_t *s = &buf[i * SAMPLE_BYTES];

		for (k = 0; k < 3; k++) {
			float a = be16(s + 2 * k) * (STANDARD_GRAVITY / ACCEL_LSB_PER_G);
			float g = be16(s + 6 + 2 * k) / GYRO_LSB_PER_DPS;

			acc[k] += a;
			gyro[k] += g;
			sensor->acc_sum[k] += a;
			sensor->gyro_sum[k] += g - sensor->gyro_bias[k];
		}
	}
	sensor->sum_n += n;

	for (k = 0; k < 3; k++) {
		sensor->acc[k] = acc[k] / n;
		sensor->gyro[k] = gyro[k] / n;
	}
	sensor->samples = n;
	return n;
}

static int parse_axis(const char *s, int *index, int *sign)
{
	*sign = 1;
	if (*s == '+') {
		s++;
	} else if (*s == '-') {
		*sign = -1;
		s++;
	}
	switch (*s) {
	case 'x': case 'X': *index = 0; break;
	case 'y': case 'Y': *index = 1; break;
	case 'z': case 'Z': *index = 2; break;
	default: return -1;
	}
	return s[1] == '\0' ? 0 : -1;
}

/**
* @brief Set the mounting orientation
* @param x, y, z sensor axis (with sign) that points along body X (forward),
*        body Y (right wing) and body Z (down), e.g. "-y" "+x" "+z"
* @return 0 if valid, -1 otherwise
*/
int mpu9150_parse_orientation(t_mpu9150 *sensor, const char *x, const char *y, const char *z)
{
	const char *arg[3] = { x, y, z };
	int index[3], sign[3], k, det;
	int m[3][3] = {{0}};

	for (k = 0; k < 3; k++) {
		if (parse_axis(arg[k], &index[k], &sign[k]) < 0) {
			fprintf(stderr, "MPU9150: invalid imu_orientation axis '%s'\n", arg[k]);
			return -1;
		}
		m[k][index[k]] = sign[k];
	}

	// must be a proper rotation: every sensor axis used once, determinant +1
	det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
	    - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
	    + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
	if (det != 1) {
		fprintf(stderr, "MPU9150: imu_orientation %s %s %s is not a right-handed rotation (det %d)\n", x, y, z, det);
		return -1;
	}

	for (k = 0; k < 3; k++) {
		sensor->base_index[k] = index[k];
		sensor->base_sign[k] = sign[k];
	}
	return 0;
}

void mpu9150_defaults(t_mpu9150 *sensor)
{
	mpu9150_parse_orientation(sensor, MPU9150_DEFAULT_ORIENTATION);
	sensor->base_from_config = false;
	sensor->rotation_setting = IMU_ROTATION_AUTO;
	sensor->aligned = false;
}

int mpu9150_read_display_rotation(const char *boot_config, const char *fbcon_rotate)
{
	char line[128];
	FILE *fp;
	int r = -1;

	fp = boot_config ? fopen(boot_config, "r") : NULL;
	if (fp) {
		while (fgets(line, sizeof(line), fp)) {
			char *p = line;
			while (*p == ' ' || *p == '\t')
				p++;
			if (strncmp(p, "rotation=", 9) == 0) {
				p += 9;
				if (*p == '"')
					p++;
				if (*p >= '0' && *p <= '3')
					r = *p - '0';
			}
		}
		fclose(fp);
		if (r >= 0)
			return r;
	}

	fp = fbcon_rotate ? fopen(fbcon_rotate, "r") : NULL;
	if (fp) {
		if (fscanf(fp, "%d", &r) != 1 || r < 0 || r > 3)
			r = -1;
		fclose(fp);
	}
	return r;
}

/*
 * The device turns in the panel about the display normal (body X). fbcon
 * rotation r turns the picture by r * 90 deg clockwise, so the device itself
 * is turned by r * 90 deg counter-clockwise as the pilot sees it, i.e. by
 * -r * 90 deg about body X: body = Rx(-r * 90) * device.
 */
void mpu9150_set_rotation(t_mpu9150 *sensor, int rotation, const char *source)
{
	static const int c[4] = { 1, 0, -1, 0 };
	static const int s[4] = { 0, -1, 0, 1 };
	const int *bi = sensor->base_index, *bs = sensor->base_sign;
	int r = rotation & 3;

	sensor->axis_index[0] = bi[0];
	sensor->axis_sign[0] = bs[0];
	if (c[r]) {
		sensor->axis_index[1] = bi[1]; sensor->axis_sign[1] = c[r] * bs[1];
		sensor->axis_index[2] = bi[2]; sensor->axis_sign[2] = c[r] * bs[2];
	} else {
		sensor->axis_index[1] = bi[2]; sensor->axis_sign[1] = -s[r] * bs[2];
		sensor->axis_index[2] = bi[1]; sensor->axis_sign[2] = s[r] * bs[1];
	}
	sensor->display_rotation = r;
	snprintf(sensor->rotation_source, sizeof(sensor->rotation_source), "%s", source);
	sensor->aligned = true;
}

int mpu9150_check_rotation(t_mpu9150 *sensor)
{
	const float cos30 = 0.866f, cos45 = 0.707f;
	float f[3], n, best_cos = -2.0f, cur_cos = -2.0f;
	int k, r, best = -1, current = sensor->display_rotation;

	if (!sensor->aligned || sensor->rotation_setting == IMU_ROTATION_OFF)
		return -1;
	if (sensor->cal_n < CAL_MIN_SAMPLES)
		return -1;
	for (k = 0; k < 3; k++)
		if (sensor->cal_max[k] - sensor->cal_min[k] > CAL_MAX_SPREAD_DPS)
			return -1;

	for (k = 0; k < 3; k++)
		f[k] = sensor->cal_acc_sum[k] / sensor->cal_n;
	n = sqrtf(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
	if (fabsf(n - STANDARD_GRAVITY) > 0.1f * STANDARD_GRAVITY)
		return -1;

	// at rest the specific force points up: body (0, 0, -g)
	for (r = 0; r < 4; r++) {
		float c;
		mpu9150_set_rotation(sensor, r, sensor->rotation_source);
		c = -sensor->axis_sign[2] * f[sensor->axis_index[2]] / n;
		if (r == current)
			cur_cos = c;
		if (c > best_cos) {
			best_cos = c;
			best = r;
		}
	}
	mpu9150_set_rotation(sensor, current, sensor->rotation_source);

	fprintf(stderr, "MPU9150: at rest, specific force in sensor axes %+.2f %+.2f %+.2f m/s^2\n", f[0], f[1], f[2]);

	if (best_cos < cos30) {
		fprintf(stderr, "MPU9150: WARNING gravity does not fit any rotation of the %s assembly "
			"(best %.0f deg off). Device not upright or sensorboard assembled differently: "
			"set imu_orientation\n", sensor->base_from_config ? "configured" : "standard",
			acosf(best_cos) * 180.0f / (float)M_PI);
		return 2;
	}
	if (best != current && cur_cos < cos45) {
		fprintf(stderr, "MPU9150: WARNING rotation %d (%s) does not fit gravity, using rotation %d\n",
			current, sensor->rotation_source, best);
		mpu9150_set_rotation(sensor, best, "gravity");
		return 1;
	}
	fprintf(stderr, "MPU9150: rotation %d (%s) fits gravity (%.0f deg)\n",
		current, sensor->rotation_source, acosf(fminf(cur_cos, 1.0f)) * 180.0f / (float)M_PI);
	return 0;
}

void mpu9150_calibration_start(t_mpu9150 *sensor)
{
	int k;

	for (k = 0; k < 3; k++) {
		sensor->cal_sum[k] = 0.0;
		sensor->cal_acc_sum[k] = 0.0;
		sensor->cal_min[k] = 1e9f;
		sensor->cal_max[k] = -1e9f;
	}
	sensor->cal_n = 0;
}

// call after mpu9150_read_fifo() during the startup phase
void mpu9150_calibration_add(t_mpu9150 *sensor)
{
	int k;

	if (sensor->samples == 0)
		return;

	for (k = 0; k < 3; k++) {
		sensor->cal_sum[k] += (double)sensor->gyro[k] * sensor->samples;
		sensor->cal_acc_sum[k] += (double)sensor->acc[k] * sensor->samples;
		if (sensor->gyro[k] < sensor->cal_min[k]) sensor->cal_min[k] = sensor->gyro[k];
		if (sensor->gyro[k] > sensor->cal_max[k]) sensor->cal_max[k] = sensor->gyro[k];
	}
	sensor->cal_n += sensor->samples;
}

/**
* @brief Finish the startup gyro bias estimation
* @return 0 if a new bias was set, 1 if the existing bias was kept
*
* The bias is only taken over if enough samples were collected and the
* readings were steady, i.e. the aircraft did not move during startup.
*/
int mpu9150_calibration_finish(t_mpu9150 *sensor)
{
	int k;

	if (sensor->gyro_bias_from_config) {
		fprintf(stderr, "MPU9150: using gyro bias from config %.3f %.3f %.3f deg/s\n",
			sensor->gyro_bias[0], sensor->gyro_bias[1], sensor->gyro_bias[2]);
		return 1;
	}

	if (sensor->cal_n < CAL_MIN_SAMPLES) {
		fprintf(stderr, "MPU9150: only %d samples for gyro calibration, bias not set\n", sensor->cal_n);
		return 1;
	}

	for (k = 0; k < 3; k++) {
		if (sensor->cal_max[k] - sensor->cal_min[k] > CAL_MAX_SPREAD_DPS) {
			fprintf(stderr, "MPU9150: aircraft moving during startup (gyro %c spread %.2f deg/s), bias not set\n",
				'x' + k, sensor->cal_max[k] - sensor->cal_min[k]);
			return 1;
		}
	}

	for (k = 0; k < 3; k++)
		sensor->gyro_bias[k] = sensor->cal_sum[k] / sensor->cal_n;

	// samples accumulated so far were not bias corrected
	sensor->acc_sum[0] = sensor->acc_sum[1] = sensor->acc_sum[2] = 0.0;
	sensor->gyro_sum[0] = sensor->gyro_sum[1] = sensor->gyro_sum[2] = 0.0;
	sensor->sum_n = 0;

	fprintf(stderr, "MPU9150: gyro bias %.3f %.3f %.3f deg/s from %d samples\n",
		sensor->gyro_bias[0], sensor->gyro_bias[1], sensor->gyro_bias[2], sensor->cal_n);
	return 0;
}

int mpu9150_take_mean(t_mpu9150 *sensor, float acc[3], float gyro[3])
{
	int n = sensor->sum_n;
	int k;

	if (n == 0)
		return 0;

	for (k = 0; k < 3; k++) {
		int i = sensor->aligned ? sensor->axis_index[k] : k;
		float s = sensor->aligned ? sensor->axis_sign[k] : 1.0f;

		acc[k] = s * sensor->acc_sum[i] / n;
		gyro[k] = s * sensor->gyro_sum[i] / n;
	}

	sensor->acc_sum[0] = sensor->acc_sum[1] = sensor->acc_sum[2] = 0.0;
	sensor->gyro_sum[0] = sensor->gyro_sum[1] = sensor->gyro_sum[2] = 0.0;
	sensor->sum_n = 0;
	return n;
}

int mpu9150_last_body(const t_mpu9150 *sensor, float acc[3], float gyro_rad[3])
{
	int k;

	if (sensor->samples == 0 || !sensor->aligned)
		return 0;

	for (k = 0; k < 3; k++) {
		int i = sensor->axis_index[k];
		float s = sensor->axis_sign[k];

		acc[k] = s * sensor->acc[i];
		gyro_rad[k] = s * (sensor->gyro[i] - sensor->gyro_bias[i]) * (float)(M_PI / 180.0);
	}
	return sensor->samples;
}
