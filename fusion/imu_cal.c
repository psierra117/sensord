/*
	sensord - Sensor Interface for XCSoar Glide Computer - http://www.openvario.org/
    Copyright (C) 2014-2026  The openvario project
    A detailed list of copyright holders can be found in the file "AUTHORS"

    The calibration procedures are ported from the Larus flight sensor
    firmware, larus-breeze/sw_algorithms_lib (commit ff3db42):
      NAV_Algorithms/organizer.cpp       manage_acceleration_calibration,
                                         fine_tune_sensor_orientation
      NAV_Algorithms/organizer.h         set_acceleration_calibration
      NAV_Algorithms/NAV_tuning_parameters.h (limits)
    Copyright 2021-2026 Dr. Klaus Schaefer, GNU General Public License,
    version 3 or (at your option) any later version.
    Changes for sensord: C, automatic triggers instead of menu commands,
    wider position detection with a level check afterwards, plausibility
    checks, file storage.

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

#include "imu_cal.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define G 9.80665
#define DEG (M_PI / 180.0)

// accelerometer (Larus NAV_tuning_parameters.h / organizer.cpp)
#define ACC_MAX_TILT (G * 0.17)         // sensord: up to 10 deg tilt, corrected (Larus: 0.4 m/s^2 level)
#define ACC_DETECT (0.25 * G)          // sensord: detection before the offset is known
#define MAX_ACCELERATION_BIAS 0.2      // g
#define MIN_ACCELERATION_SENSITIVITY 0.9
#define MAX_ACCELERATION_SENSITIVITY 1.1
#define ACC_WAIT 1.0                   // s settling (Larus: 100 samples)
#define ACC_MEASURE 2.0                // s averaging (Larus: 100 samples)
#define ACC_STILL_DPS 1.5              // sensord: resting, not moved by hand

// mounting trim (sensord)
#define MOUNT_RATE_MAX (2.0 * DEG)     // rad/s
#define MOUNT_G_TOL 0.10                // also with an uncalibrated accelerometer
#define MOUNT_TAU 2.0                  // s low pass of load factor and rates
#define MOUNT_STEADY 5.0               // s calm before samples are taken
#define MOUNT_FIRST 120.0              // s of samples for the first result
#define MOUNT_NEXT 300.0               // s of further samples per update
#define MOUNT_MIN_CHANGE (0.3 * DEG)
#define MOUNT_MAX (30.0 * DEG)            // ground measurement
#define MOUNT_OFS_MAX (2.0 * DEG)      // roll offset learned in flight on the ground measurement
#define MOUNT_SETTLE 30.0              // s after a new roll offset: the attitude follows it

// ground measurement of the mounting (sensord)
#define GM_STILL_DPS 1.0               // deg/s
#define GM_G_TOL 0.03                  // |f| within 3 % of 1 g (calibrated)
#define GM_MEASURE 10.0                // s at rest
#define GM_TIMEOUT 60.0                // s

/* message to the log and the status file */
static void cal_msg(t_imu_cal *cal, const char *fmt, ...)
{
	va_list ap;
	size_t n;

	va_start(ap, fmt);
	vsnprintf(cal->msg, sizeof(cal->msg), fmt, ap);
	va_end(ap);
	n = strlen(cal->msg);
	if (n > 0 && cal->msg[n - 1] == '\n')
		cal->msg[n - 1] = '\0';
	fprintf(stderr, "IMU calibration: %s\n", cal->msg);
}

static void mount_matrix(t_imu_cal *cal)
{
	double cr = cos(cal->mount_roll), sr = sin(cal->mount_roll);
	double cp = cos(cal->mount_pitch), sp = sin(cal->mount_pitch);

	// Ry(pitch) * Rx(roll)
	cal->mount_m[0][0] = cp;  cal->mount_m[0][1] = sp * sr; cal->mount_m[0][2] = sp * cr;
	cal->mount_m[1][0] = 0;   cal->mount_m[1][1] = cr;      cal->mount_m[1][2] = -sr;
	cal->mount_m[2][0] = -sp; cal->mount_m[2][1] = cp * sr; cal->mount_m[2][2] = cp * cr;
}

void imu_cal_init(t_imu_cal *cal)
{
	int i;

	memset(cal, 0, sizeof(*cal));
	cal->learn = true;
	cal->acc_position = cal->acc_seen = -1;
	cal->rotation = -1;
	for (i = 0; i < 3; i++)
		cal->acc_gain[i] = cal->next_acc_gain[i] = 1.0f;
	mount_matrix(cal);
}

/* ---------------------------------------------------------------- file -- */

int imu_cal_load(t_imu_cal *cal, const char *path, int rotation)
{
	char line[512];
	FILE *fp = fopen(path, "r");
	int found = 0;

	if (!fp)
		return -1;
	while (fgets(line, sizeof(line), fp)) {
		float v[6];
		unsigned id, seq = 0;
		int r, k;

		if (sscanf(line, "board %x %u", &id, &seq) >= 1) {
			cal->file_board_known = true;
			cal->file_board_id = id;
			cal->file_board_seq = (uint16_t)seq;
		} else if (sscanf(line, "acc %f %f %f %f %f %f", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6) {
			bool ok = true;
			for (k = 0; k < 3; k++)
				ok &= fabsf(v[k]) < MAX_ACCELERATION_BIAS * G &&
				      v[3 + k] > MIN_ACCELERATION_SENSITIVITY && v[3 + k] < MAX_ACCELERATION_SENSITIVITY;
			if (ok) {
				for (k = 0; k < 3; k++) {
					cal->acc_off[k] = v[k];
					cal->acc_gain[k] = v[3 + k];
				}
				cal->acc_valid = true;
				found++;
			}
		} else if (sscanf(line, "magground %d %f %f %f %f %f", &r, &v[0], &v[1], &v[2], &v[3], &v[4]) == 6) {
			if (fabsf(v[0]) < 200.0f && fabsf(v[1]) < 200.0f && fabsf(v[2]) < 200.0f && v[4] > 5.0f && v[4] < 100.0f) {
				cal->mag_loaded = true;
				cal->mag_rotation = r;
				for (k = 0; k < 3; k++)
					cal->mag_bias[k] = v[k];
				cal->mag_vertical = v[3] > 0.5f;
				cal->mag_field = v[4];
				found++;
			}
		} else if (sscanf(line, "magflight %d %f %f %f %f %f", &r, &v[0], &v[1], &v[2], &v[3], &v[4]) == 6) {
			if (fabsf(v[0]) < 200.0f && fabsf(v[1]) < 200.0f && fabsf(v[2]) < 200.0f && v[3] > 5.0f &&
			    v[3] < 100.0f && fabsf(v[4]) < 30.0f) {
				cal->magfl_loaded = true;
				cal->magfl_rotation = r;
				for (k = 0; k < 3; k++)
					cal->magfl_bias[k] = v[k];
				cal->magfl_field = v[3];
				cal->magfl_dm = (float)(v[4] * DEG);
				found++;
			}
		} else if (strncmp(line, "mag3d ", 6) == 0) {
			float p[12];
			if (sscanf(line + 6, "%d %f %f %f %f %f %f %f %f %f %f %f %f", &r, &p[0], &p[1], &p[2], &p[3],
				   &p[4], &p[5], &p[6], &p[7], &p[8], &p[9], &p[10], &p[11]) == 13) {
				bool ok = true;
				for (k = 0; k < 12; k++)
					ok &= isfinite(p[k]) && fabsf(p[k]) < 200.0f;
				if (ok) {
					cal->magfl_3d = true;
					memcpy(cal->magfl_p, p, sizeof(p));
					// belongs to the magflight line of the same rotation
					if (cal->magfl_loaded && cal->magfl_rotation != r)
						cal->magfl_3d = false;
				}
			}
		} else if (sscanf(line, "gref %d %f", &r, &v[0]) == 2) {
			if (fabsf(v[0] - (float)G) < 0.25f * (float)G) {
				cal->gref_loaded = true;
				cal->gref_rotation = r;
				cal->gref = v[0];
				found++;
			}
		} else if (sscanf(line, "mountofs %d %f", &r, &v[0]) == 2) {
			if (fabsf(v[0]) * DEG <= MOUNT_OFS_MAX + 1e-4) {
				cal->ofs_loaded = true;
				cal->ofs_rotation = r;
				cal->ofs_roll = (float)(v[0] * DEG);
				found++;
			}
		} else if (sscanf(line, "mount %d %f %f", &r, &v[0], &v[1]) == 3) {
			if (fabsf(v[0]) * DEG < MOUNT_MAX && fabsf(v[1]) * DEG < MOUNT_MAX) {
				// a trim learned in flight (older versions, without
				// "ground") is no longer used
				if (strstr(line, "ground")) {
					cal->gnd_loaded = true;
					cal->gnd_rotation = r;
					cal->gnd_roll = (float)(v[0] * DEG);
					cal->gnd_pitch = (float)(v[1] * DEG);
					found++;
				}
			}
		}
	}
	fclose(fp);
	if (cal->acc_valid)
		cal_msg(cal, "accelerometer offset %+.3f %+.3f %+.3f m/s^2, gain %.4f %.4f %.4f\n",
			cal->acc_off[0], cal->acc_off[1], cal->acc_off[2],
			cal->acc_gain[0], cal->acc_gain[1], cal->acc_gain[2]);
	if (rotation >= 0)
		imu_cal_set_rotation(cal, rotation);
	return found;
}

/*
 * Trim for the panel rotation in use: the ground measurement plus the roll
 * offset learned in flight on it. Without a ground measurement the panel
 * is taken as level.
 */
static void mount_select(t_imu_cal *cal, bool verbose)
{
	int rot = cal->rotation;

	cal->mount_valid = cal->mount_ground = false;
	cal->mount_roll = cal->mount_pitch = cal->mount_ofs = 0;
	if (rot >= 0 && cal->gnd_loaded && cal->gnd_rotation == rot) {
		cal->mount_valid = cal->mount_ground = true;
		cal->mount_rotation = rot;
		cal->mount_roll = cal->gnd_roll;
		cal->mount_pitch = cal->gnd_pitch;
		if (cal->ofs_loaded && cal->ofs_rotation == rot) {
			cal->mount_ofs = fmaxf(-(float)MOUNT_OFS_MAX, fminf((float)MOUNT_OFS_MAX, cal->ofs_roll));
			cal->mount_roll += cal->mount_ofs;
		}
		if (verbose)
			cal_msg(cal, "mounting trim roll %+.1f pitch %+.1f deg (ground measurement, "
				"roll offset from flight %+.1f deg)\n", cal->mount_roll / DEG,
				cal->mount_pitch / DEG, cal->mount_ofs / DEG);
	} else if (verbose && rot >= 0 && cal->gnd_loaded) {
		cal_msg(cal, "mounting trim belongs to panel rotation %d, now %d: not used, "
			"repeat the ground measurement\n", cal->gnd_rotation, rot);
	}
	mount_matrix(cal);
}

void imu_cal_set_rotation(t_imu_cal *cal, int rotation)
{
	cal->rotation = rotation;
	cal->gref_valid = cal->gref_loaded && cal->gref_rotation == rotation;
	mount_select(cal, true);
}

void imu_cal_forget(t_imu_cal *cal)
{
	int k;

	cal->acc_valid = cal->gnd_loaded = cal->ofs_loaded = false;
	cal->gref_loaded = cal->gref_valid = false;
	cal->mag_loaded = false;
	cal->magfl_loaded = cal->magfl_3d = false;
	for (k = 0; k < 3; k++) {
		cal->acc_off[k] = 0;
		cal->acc_gain[k] = 1.0f;
	}
	mount_select(cal, false);
}

int imu_cal_save(t_imu_cal *cal, const char *path)
{
	char tmp[160];
	FILE *fp;
	bool gnd_new = cal->new_mount;

	// new file, then rename: a power loss never leaves a half written file
	snprintf(tmp, sizeof(tmp), "%s.tmp", path);
	fp = fopen(tmp, "w");
	if (!fp) {
		perror(tmp);
		return -1;
	}
	fprintf(fp, "# sensord IMU self calibration, written automatically, applied at start.\n"
		"# Delete this file to start over. Procedures after the Larus flight sensor.\n"
		"# Six sides and ground measurement are also in the sensorboard EEPROM.\n");
	if (cal->board_id) {
		fprintf(fp, "# sensorboard the calibration belongs to: id and write count of its EEPROM block\n");
		fprintf(fp, "board %08x %u\n", (unsigned)cal->board_id, (unsigned)cal->board_seq);
	}
	if (cal->new_acc || cal->acc_valid) {
		const float *o = cal->new_acc ? cal->next_acc_off : cal->acc_off;
		const float *g = cal->new_acc ? cal->next_acc_gain : cal->acc_gain;
		fprintf(fp, "# accelerometer offset (m/s^2) and gain per sensor axis\n");
		fprintf(fp, "acc %.4f %.4f %.4f %.5f %.5f %.5f\n", o[0], o[1], o[2], g[0], g[1], g[2]);
	}
	if (cal->new_gref || cal->gref_valid || cal->gref_loaded) {
		fprintf(fp, "# 1 g as the accelerometer shows it at rest: panel rotation, m/s^2\n");
		fprintf(fp, "gref %d %.4f\n", cal->new_gref ? cal->next_gref_rotation : cal->gref_rotation,
			cal->new_gref ? cal->next_gref : cal->gref);
	}
	if (gnd_new || cal->gnd_loaded)
		fprintf(fp, "# mounting trim measured on the ground: panel rotation, roll and pitch (deg)\n");
	if (gnd_new)
		fprintf(fp, "mount %d %.2f %.2f ground\n", cal->next_mount_rotation,
			cal->next_mount_roll / DEG, cal->next_mount_pitch / DEG);
	else if (cal->gnd_loaded)
		fprintf(fp, "mount %d %.2f %.2f ground\n", cal->gnd_rotation, cal->gnd_roll / DEG, cal->gnd_pitch / DEG);
	if (cal->mag_loaded) {
		fprintf(fp, "# magnetometer ground calibration: panel rotation, cockpit field (uT, body frame),\n"
			"# vertical part known (1/0), earth field (uT; horizontal only if 0)\n");
		fprintf(fp, "magground %d %.2f %.2f %.2f %d %.2f\n", cal->mag_rotation, cal->mag_bias[0],
			cal->mag_bias[1], cal->mag_bias[2], cal->mag_vertical ? 1 : 0, cal->mag_field);
	}
	if (cal->magfl_loaded) {
		fprintf(fp, "# magnetometer learned in flight: panel rotation, cockpit field (uT, body frame,\n"
			"# after mag3d), earth field (uT), heading offset (deg)\n");
		fprintf(fp, "magflight %d %.2f %.2f %.2f %.2f %.2f\n", cal->magfl_rotation, cal->magfl_bias[0],
			cal->magfl_bias[1], cal->magfl_bias[2], cal->magfl_field, cal->magfl_dm / DEG);
		if (cal->magfl_3d) {
			int k;
			fprintf(fp, "# 3D calibration learned in flight: panel rotation, per axis offset (uT)\n"
				"# and coefficients of x, y, z\n");
			fprintf(fp, "mag3d %d", cal->magfl_rotation);
			for (k = 0; k < 12; k++)
				fprintf(fp, " %.5f", cal->magfl_p[k]);
			fprintf(fp, "\n");
		}
	}
	// the offset belongs to the ground measurement it was learned on
	if (!gnd_new && (cal->new_ofs || cal->ofs_loaded)) {
		fprintf(fp, "# roll offset learned in flight on the ground measurement: panel rotation, deg\n");
		fprintf(fp, "mountofs %d %.2f\n", cal->new_ofs ? cal->next_ofs_rotation : cal->ofs_rotation,
			(cal->new_ofs ? cal->next_ofs_roll : cal->ofs_roll) / DEG);
	}
	if (fclose(fp) != 0 || rename(tmp, path) != 0) {
		perror(path);
		return -1;
	}
	cal->dirty = false;
	return 0;
}

/* ------------------------------------------------------ EEPROM block -- */

/*
 * 64 bytes at IMU_CAL_EEPROM_OFFSET, little endian, fixed offsets:
 *   0  "OVIC"           8  board id (4)        14  acc offset[3] m/s^2
 *   4  version 1       12  flags: 1 acc,       26  acc gain[3]
 *   5  length 64           2 ground mounting   38  ground roll, pitch (deg)
 *   6  write count     13  ground rotation     46  reserved, 0
 *  62  CRC-16/CCITT (0xffff, 0x1021) over bytes 0..61
 * Written only when the six sides or a ground measurement are done: no
 * wear by the automatic learning.
 */
#define EE_VERSION 1
#define EE_F_ACC 1
#define EE_F_GND 2

static uint16_t crc16(const uint8_t *p, int n)
{
	uint16_t crc = 0xffff;
	int i;

	while (n--) {
		crc ^= (uint16_t)(*p++ << 8);
		for (i = 0; i < 8; i++)
			crc = crc & 0x8000 ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
	}
	return crc;
}

static void put_u32(uint8_t *p, uint32_t v)
{
	p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}

static uint32_t get_u32(const uint8_t *p)
{
	return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put_f(uint8_t *p, float f)
{
	uint32_t v;
	memcpy(&v, &f, 4);
	put_u32(p, v);
}

static float get_f(const uint8_t *p)
{
	uint32_t v = get_u32(p);
	float f;
	memcpy(&f, &v, 4);
	return f;
}

void imu_cal_eeprom_encode(const t_imu_cal *cal, uint8_t b[IMU_CAL_EEPROM_SIZE])
{
	uint16_t crc;
	int k;

	memset(b, 0, IMU_CAL_EEPROM_SIZE);
	memcpy(b, "OVIC", 4);
	b[4] = EE_VERSION;
	b[5] = IMU_CAL_EEPROM_SIZE;
	b[6] = cal->board_seq & 0xff;
	b[7] = cal->board_seq >> 8;
	put_u32(b + 8, cal->board_id);
	if (cal->acc_valid) {
		b[12] |= EE_F_ACC;
		for (k = 0; k < 3; k++) {
			put_f(b + 14 + 4 * k, cal->acc_off[k]);
			put_f(b + 26 + 4 * k, cal->acc_gain[k]);
		}
	}
	if (cal->gnd_loaded) {
		b[12] |= EE_F_GND;
		b[13] = (uint8_t)cal->gnd_rotation;
		put_f(b + 38, (float)(cal->gnd_roll / DEG));
		put_f(b + 42, (float)(cal->gnd_pitch / DEG));
	}
	crc = crc16(b, IMU_CAL_EEPROM_SIZE - 2);
	b[62] = crc & 0xff;
	b[63] = crc >> 8;
}

int imu_cal_eeprom_decode(t_imu_cal *cal, const uint8_t b[IMU_CAL_EEPROM_SIZE])
{
	float off[3], gain[3], roll, pitch;
	bool acc = false, gnd = false;
	int k;

	if (memcmp(b, "OVIC", 4) != 0)
		return IMU_EE_EMPTY;
	if (b[62] != (crc16(b, IMU_CAL_EEPROM_SIZE - 2) & 0xff) || b[63] != crc16(b, IMU_CAL_EEPROM_SIZE - 2) >> 8)
		return IMU_EE_CORRUPT;
	if (b[4] != EE_VERSION || b[5] != IMU_CAL_EEPROM_SIZE)
		return b[4] > EE_VERSION ? IMU_EE_NEWER : IMU_EE_CORRUPT;
	if (get_u32(b + 8) == 0)
		return IMU_EE_CORRUPT;
	if (b[12] & EE_F_ACC) {
		acc = true;
		for (k = 0; k < 3; k++) {
			off[k] = get_f(b + 14 + 4 * k);
			gain[k] = get_f(b + 26 + 4 * k);
			acc &= fabsf(off[k]) < MAX_ACCELERATION_BIAS * G &&
			       gain[k] > MIN_ACCELERATION_SENSITIVITY && gain[k] < MAX_ACCELERATION_SENSITIVITY;
		}
		if (!acc)
			return IMU_EE_CORRUPT;
	}
	if (b[12] & EE_F_GND) {
		roll = get_f(b + 38);
		pitch = get_f(b + 42);
		gnd = b[13] <= 3 && fabsf(roll) * DEG < MOUNT_MAX && fabsf(pitch) * DEG < MOUNT_MAX;
		if (!gnd)
			return IMU_EE_CORRUPT;
	}
	cal->board_id = get_u32(b + 8);
	cal->board_seq = (uint16_t)(b[6] | b[7] << 8);
	cal->acc_valid = acc;
	for (k = 0; k < 3; k++) {
		cal->acc_off[k] = acc ? off[k] : 0;
		cal->acc_gain[k] = acc ? gain[k] : 1.0f;
	}
	if (gnd && !(cal->gnd_loaded && cal->gnd_rotation == b[13] &&
		     fabsf(cal->gnd_roll - (float)(roll * DEG)) < 1e-3f &&
		     fabsf(cal->gnd_pitch - (float)(pitch * DEG)) < 1e-3f))
		cal->ofs_loaded = false;   // another ground measurement than the offset was learned on
	cal->gnd_loaded = gnd;
	if (gnd) {
		cal->gnd_rotation = b[13];
		cal->gnd_roll = (float)(roll * DEG);
		cal->gnd_pitch = (float)(pitch * DEG);
	} else {
		cal->ofs_loaded = false;
	}
	mount_select(cal, false);
	return IMU_EE_VALID;
}

/* --------------------------------------------------------- application -- */

void imu_cal_acc(const t_imu_cal *cal, float a[3])
{
	int k;

	if (!cal || !cal->acc_valid)
		return;
	for (k = 0; k < 3; k++)
		a[k] = (a[k] - cal->acc_off[k]) / cal->acc_gain[k];
}

void imu_cal_mount(const t_imu_cal *cal, float v[3])
{
	float r[3];
	int i;

	if (!cal || !cal->mount_valid)
		return;
	for (i = 0; i < 3; i++)
		r[i] = cal->mount_m[i][0] * v[0] + cal->mount_m[i][1] * v[1] + cal->mount_m[i][2] * v[2];
	memcpy(v, r, sizeof(r));
}

/* ------------------------------------------------------ accelerometer -- */

/*
 * Larus organizer_t::manage_acceleration_calibration: positions
 * +X up, -X up (X down), +Y up, -Y up, +Z up, -Z up. In each the vertical
 * axis reads +-1 g plus offset, the other two (nearly) zero.
 * Larus detects a position by the two horizontal axes below 0.4 m/s^2;
 * the MPU-9150 may have offsets of 1.5 m/s^2, so the position is detected
 * in a wider band, and the tilt is checked and corrected with the offsets
 * found (see below).
 */
int imu_cal_learn_acc(t_imu_cal *cal, const float a[3], const float gyro_dps[3], float dt, bool on_ground)
{
	int pos = -1, k, p;
	float off[3], gain[3];

	cal->acc_seen = -1;
	if (!(cal->learn || cal->acc_armed) || !on_ground || cal->acc_complete)
		goto none;
	for (k = 0; k < 3; k++) {
		int o1 = (k + 1) % 3, o2 = (k + 2) % 3;
		if (fabsf(a[o1]) < ACC_DETECT && fabsf(a[o2]) < ACC_DETECT && fabsf(a[k]) > 1.0 * G - 2 * ACC_DETECT)
			pos = 2 * k + (a[k] > 0 ? 0 : 1);
	}
	cal->acc_seen = pos;
	for (k = 0; k < 3; k++)
		if (fabsf(gyro_dps[k]) > ACC_STILL_DPS)
			goto none;
	if (pos < 0 || (cal->acc_done & (1u << pos)))
		goto none;

	if (pos != cal->acc_position) {
		cal->acc_position = pos;
		cal->acc_still = 0;
		cal->acc_sum[0] = cal->acc_sum[1] = cal->acc_sum[2] = cal->acc_sum_n = 0;
	}
	cal->acc_still += dt;
	if (cal->acc_still < ACC_WAIT)
		return 0;
	for (k = 0; k < 3; k++)
		cal->acc_sum[k] += a[k] * dt;
	cal->acc_sum_n += dt;
	if (cal->acc_still < ACC_WAIT + ACC_MEASURE)
		return 0;

	for (k = 0; k < 3; k++)
		cal->acc_mean[pos][k] = (float)(cal->acc_sum[k] / cal->acc_sum_n);
	cal->acc_done |= 1u << pos;
	cal->acc_position = -1;
	cal_msg(cal, "accelerometer position %c%c up measured (%.3f m/s^2), %d of 6\n",
		pos & 1 ? '-' : '+', 'X' + pos / 2, cal->acc_mean[pos][pos / 2], __builtin_popcount(cal->acc_done));
	if (cal->acc_done != 0x3f)
		return 0;

	// all six: offset and sensitivity per axis (set_acceleration_calibration)
	for (k = 0; k < 3; k++) {
		off[k] = (cal->acc_mean[2 * k][k] + cal->acc_mean[2 * k + 1][k]) * 0.5f;
		gain[k] = (float)((cal->acc_mean[2 * k][k] - cal->acc_mean[2 * k + 1][k]) * 0.5 / G);
	}
	/*
	 * Larus needs each position level within 0.4 m/s^2 (2.3 deg). The
	 * housing sides of an OpenVario are not that exact: the tilt is
	 * computed from the two horizontal axes instead and the missing part of
	 * gravity on the vertical axis (1 - cos tilt) added, then offset and
	 * gain once more. Positions tilted more than ACC_MAX_TILT are repeated.
	 */
	{
		float v[6];
		for (p = 0; p < 6; p++) {
			double h2 = 0, corr;
			int kv = p / 2;
			for (k = 0; k < 3; k++)
				if (k != kv) {
					double h = (cal->acc_mean[p][k] - off[k]) / gain[k];
					h2 += h * h;
				}
			if (h2 > ACC_MAX_TILT * ACC_MAX_TILT) {
				cal_msg(cal, "accelerometer position %c%c up was tilted by %.0f deg, "
					"please repeat it\n", p & 1 ? '-' : '+', 'X' + kv, asin(fmin(1.0, sqrt(h2) / G)) / DEG);
				cal->acc_done &= ~(1u << p);
			}
			corr = G - sqrt(fmax(0.0, G * G - h2));
			v[p] = cal->acc_mean[p][kv] + (float)((p & 1 ? -1 : 1) * gain[kv] * corr);
		}
		for (k = 0; k < 3; k++) {
			off[k] = (v[2 * k] + v[2 * k + 1]) * 0.5f;
			gain[k] = (float)((v[2 * k] - v[2 * k + 1]) * 0.5 / G);
		}
	}
	if (cal->acc_done != 0x3f)
		return 0;
	cal->acc_done = 0;
	for (k = 0; k < 3; k++)
		if (!(fabsf(off[k]) < MAX_ACCELERATION_BIAS * G && gain[k] > MIN_ACCELERATION_SENSITIVITY &&
		      gain[k] < MAX_ACCELERATION_SENSITIVITY)) {
			cal_msg(cal, "accelerometer result implausible (axis %c offset "
				"%.2f m/s^2, gain %.3f), discarded\n", 'X' + k, off[k], gain[k]);
			return 0;
		}
	for (k = 0; k < 3; k++) {
		cal->next_acc_off[k] = off[k];
		cal->next_acc_gain[k] = gain[k];
	}
	cal->new_acc = true;
	cal->acc_complete = true;
	cal->acc_armed = false;
	cal->dirty = true;
	// the 1 g reference of the uncalibrated sensor is not needed any more
	cal->new_gref = cal->gref_valid = cal->gref_loaded = false;
	cal_msg(cal, "accelerometer offset %+.3f %+.3f %+.3f m/s^2, gain %.4f %.4f %.4f\n", off[0], off[1], off[2], gain[0], gain[1], gain[2]);
	return 1;

none:
	cal->acc_position = -1;
	return 0;
}

void imu_cal_learn_gref(t_imu_cal *cal, int rotation, float g_ref)
{
	float old = cal->new_gref ? cal->next_gref : (cal->gref_valid && cal->gref_rotation == rotation ? cal->gref : 0);

	if (!cal->learn || cal->acc_valid || cal->new_acc || fabsf(g_ref - (float)G) > 0.25f * (float)G)
		return;
	if (fabsf(g_ref - old) < 0.005f * (float)G)
		return;
	cal->next_gref = g_ref;
	cal->next_gref_rotation = rotation;
	cal->new_gref = true;
	cal->dirty = true;
}

/* -------------------------------------------------------- mount trim -- */

/*
 * Larus organizer_t::fine_tune_sensor_orientation takes the gravity
 * direction in straight flight as body down. Here: the mean roll of the
 * fusion over calm straight flight, accumulated over the session, as a
 * small roll offset on the ground measurement (not every aircraft flies
 * with the wings exactly level). The pitch stays as measured on the ground.
 */
int imu_cal_learn_mount(t_imu_cal *cal, int rotation, bool flying, bool straight, float g_ref,
			float roll, float pitch, const float f[3], const float w[3], float dt)
{
	double fn, wn, need, c = dt / (MOUNT_TAU + dt);
	int k;

	// an accelerometer offset looks like a tilt in straight flight, but acts
	// differently in a turn: without the six position calibration a trim
	// would take the offsets and make the attitude worse while circling
	if (!cal->learn || !(cal->acc_valid || cal->new_acc))
		return 0;
	// only a roll offset on the ground measurement is learned in flight
	if (!(cal->mount_valid && cal->mount_ground) || cal->new_mount)
		return 0;
	// smoothed: gusts move the instant values all the time
	for (k = 0; k < 3; k++) {
		cal->mount_f_lp[k] += (float)((f[k] - cal->mount_f_lp[k]) * c);
		cal->mount_w_lp[k] += (float)((w[k] - cal->mount_w_lp[k]) * c);
	}
	fn = sqrt(cal->mount_f_lp[0] * cal->mount_f_lp[0] + cal->mount_f_lp[1] * cal->mount_f_lp[1] +
		  cal->mount_f_lp[2] * cal->mount_f_lp[2]) / (g_ref > 0 ? g_ref : G);
	wn = sqrt(cal->mount_w_lp[0] * cal->mount_w_lp[0] + cal->mount_w_lp[1] * cal->mount_w_lp[1] +
		  cal->mount_w_lp[2] * cal->mount_w_lp[2]);
	// after a new roll offset the attitude filter moves to it over some
	// seconds: samples of that time would still hold part of the old offset
	if (cal->mount_settle > 0) {
		cal->mount_settle -= dt;
		return 0;
	}
	if (!flying || !straight || wn > MOUNT_RATE_MAX || fabs(fn - 1.0) > MOUNT_G_TOL) {
		cal->mount_steady = 0;
		return 0;
	}
	cal->mount_steady += dt;
	if (cal->mount_steady < MOUNT_STEADY)
		return 0;
	cal->mount_sum_roll += roll * dt;
	(void)pitch;
	cal->mount_time += dt;

	need = cal->mount_saved_at > 0 ? cal->mount_saved_at + MOUNT_NEXT : MOUNT_FIRST;
	if (cal->mount_time < need)
		return 0;
	cal->mount_saved_at = cal->mount_time;
	{
		double dr = cal->mount_sum_roll / cal->mount_time;

		/*
		 * Only a roll offset, limited: the ground measurement is the
		 * reference, and the fuselage pitch in straight flight depends on
		 * the airspeed (not level).
		 */
		double o = cal->mount_ofs + dr;
		bool limited = fabs(o) > MOUNT_OFS_MAX;

		if (limited)
			o = o > 0 ? MOUNT_OFS_MAX : -MOUNT_OFS_MAX;
		if (fabs(o - cal->mount_ofs) < MOUNT_MIN_CHANGE) {
			cal_msg(cal, "mounting: ground measurement confirmed (residual roll %.2f deg%s, "
				"%.0f s straight flight)\n", dr / DEG,
				limited ? ", roll offset at the limit of 2 deg: repeat the ground measurement" : "",
				cal->mount_time);
			return 0;
		}
		/*
		 * In use at once, without a restart of the fusion: the attitude
		 * filter moves to the new frame within seconds (the offset is
		 * limited to 2 deg). The learner waits for that and starts again
		 * from the new trim.
		 */
		double t = cal->mount_time;

		cal->ofs_loaded = true;
		cal->ofs_rotation = rotation;
		cal->ofs_roll = (float)o;
		cal->new_ofs = false;
		mount_select(cal, false);
		cal->mount_sum_roll = cal->mount_time = cal->mount_saved_at = 0;
		cal->mount_settle = MOUNT_SETTLE;
		cal->dirty = true;
		cal_msg(cal, "mounting: roll offset %+.1f deg on the ground measurement from %.0f s "
			"straight flight%s, in use now\n", o / DEG, t,
			limited ? ", limited to 2 deg: repeat the ground measurement" : "");
		return 1;
	}
}

/* ------------------------------------------------- ground measurement -- */

void imu_cal_start_acc(t_imu_cal *cal)
{
	cal->acc_armed = true;
	cal->acc_complete = false;
	cal->acc_done = 0;
	cal->acc_position = -1;
	cal_msg(cal, "six position calibration started: lay the device on each side for 5 s");
}

void imu_cal_start_mount_ground(t_imu_cal *cal)
{
	cal->gm_state = IMU_GM_MEASURING;
	cal->gm_still = cal->gm_total = 0;
	cal->gm_sum[0] = cal->gm_sum[1] = cal->gm_sum[2] = cal->gm_n = 0;
	cal_msg(cal, "mounting: ground measurement started, keep the aircraft at rest for 10 s");
}

static void gm_fail(t_imu_cal *cal, const char *why)
{
	cal->gm_state = IMU_GM_FAILED;
	cal_msg(cal, "mounting: ground measurement failed: %s", why);
}

int imu_cal_learn_mount_ground(t_imu_cal *cal, int rotation, const float f[3], const float gyro_dps[3],
			       float dt, bool on_ground)
{
	double fn, roll, pitch, m[3];
	int k;

	if (cal->gm_state != IMU_GM_MEASURING)
		return 0;
	if (!cal->acc_valid) {
		gm_fail(cal, "accelerometer not calibrated (six sides first)");
		return 0;
	}
	if (!on_ground) {
		gm_fail(cal, "not on the ground (airspeed)");
		return 0;
	}
	cal->gm_total += dt;
	fn = sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
	for (k = 0; k < 3; k++)
		if (fabsf(gyro_dps[k]) > GM_STILL_DPS)
			fn = 0;
	if (fabs(fn / G - 1.0) > GM_G_TOL) {
		// moved: start again
		cal->gm_still = 0;
		cal->gm_sum[0] = cal->gm_sum[1] = cal->gm_sum[2] = cal->gm_n = 0;
		if (cal->gm_total > GM_TIMEOUT)
			gm_fail(cal, "not at rest for 10 s within 60 s");
		return 0;
	}
	cal->gm_still += dt;
	for (k = 0; k < 3; k++)
		cal->gm_sum[k] += f[k] * dt;
	cal->gm_n += dt;
	if (cal->gm_still < GM_MEASURE)
		return 0;

	for (k = 0; k < 3; k++)
		m[k] = cal->gm_sum[k] / cal->gm_n;
	fn = sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
	// attitude of the panel; the trim Ry(pitch) Rx(roll) makes it level
	roll = atan2(-m[1], -m[2]);
	pitch = asin(fmax(-1.0, fmin(1.0, m[0] / fn)));
	if (fabs(roll) > MOUNT_MAX || fabs(pitch) > MOUNT_MAX) {
		gm_fail(cal, "panel tilted more than 30 deg (aircraft in flight attitude? device rotation?)");
		return 0;
	}
	cal->next_mount_rotation = rotation;
	cal->next_mount_roll = (float)roll;
	cal->next_mount_pitch = (float)pitch;
	cal->new_mount = true;
	cal->dirty = true;
	cal->gm_state = IMU_GM_DONE;
	cal_msg(cal, "mounting trim roll %+.1f pitch %+.1f deg from the ground measurement", roll / DEG, pitch / DEG);
	return 1;
}

/* -------------------------------------------------------------- apply -- */

bool imu_cal_apply(t_imu_cal *cal)
{
	bool changed = false;
	float roll = cal->mount_roll, pitch = cal->mount_pitch;
	int k;

	if (cal->new_acc && (!cal->acc_valid || memcmp(cal->acc_off, cal->next_acc_off, sizeof(cal->acc_off)) ||
			     memcmp(cal->acc_gain, cal->next_acc_gain, sizeof(cal->acc_gain)))) {
		for (k = 0; k < 3; k++) {
			cal->acc_off[k] = cal->next_acc_off[k];
			cal->acc_gain[k] = cal->next_acc_gain[k];
		}
		cal->acc_valid = true;
		cal->board_dirty = true;
		changed = true;
	}
	cal->new_acc = false;
	if (cal->new_mount) {
		if (!cal->gnd_loaded || cal->gnd_rotation != cal->next_mount_rotation ||
		    cal->gnd_roll != cal->next_mount_roll || cal->gnd_pitch != cal->next_mount_pitch) {
			cal->gnd_loaded = true;
			cal->gnd_rotation = cal->next_mount_rotation;
			cal->gnd_roll = cal->next_mount_roll;
			cal->gnd_pitch = cal->next_mount_pitch;
			cal->board_dirty = true;
		}
		// a roll offset from flight belonged to the old measurement
		cal->ofs_loaded = cal->new_ofs = false;
		cal->new_mount = false;
	}
	if (cal->new_ofs) {
		cal->ofs_loaded = true;
		cal->ofs_rotation = cal->next_ofs_rotation;
		cal->ofs_roll = cal->next_ofs_roll;
		cal->new_ofs = false;
	}
	mount_select(cal, false);
	if (cal->mount_roll != roll || cal->mount_pitch != pitch) {
		// the flight learner starts from the new trim
		cal->mount_sum_roll = cal->mount_time = cal->mount_saved_at = 0;
		changed = true;
	}
	return changed;
}

/* ------------------------------------------------------------- status -- */

int imu_cal_write_status(const t_imu_cal *cal, const char *path, const char *const side[6],
			 bool on_ground, bool running)
{
	char tmp[128];
	FILE *fp;
	int p, n = __builtin_popcount(cal->acc_done);

	snprintf(tmp, sizeof(tmp), "%s.tmp", path);
	fp = fopen(tmp, "w");
	if (!fp)
		return -1;
	if (cal->acc_valid)
		fprintf(fp, "Accelerometer: CALIBRATED%s\n  offset %+.3f %+.3f %+.3f m/s2, gain %.4f %.4f %.4f\n",
			cal->acc_complete ? " (just now)" : "", cal->acc_off[0], cal->acc_off[1], cal->acc_off[2],
			cal->acc_gain[0], cal->acc_gain[1], cal->acc_gain[2]);
	else
		fprintf(fp, "Accelerometer: NOT CALIBRATED - no attitude and wind to XCSoar\n");
	if (cal->board_present)
		fprintf(fp, "Storage: sensorboard EEPROM (board %08x) and file\n", (unsigned)cal->board_id);
	else
		fprintf(fp, "Storage: file only (no sensorboard EEPROM)\n");

	if (cal->acc_complete) {
		fprintf(fp, "Six sides: complete, calibration in use\n");
	} else if (!(cal->learn || cal->acc_armed)) {
		fprintf(fp, "Six sides: off (imu_autocal off), start it from the menu\n");
	} else {
		fprintf(fp, "Six sides: %d of 6 measured%s\n", n, n ? "" : " - lay the device on any side");
		for (p = 0; p < 6; p++)
			fprintf(fp, "  [%s] %s\n", cal->acc_done & (1u << p) ? "OK" : "  ", side[p]);
		if (!on_ground)
			fprintf(fp, "  now: airspeed shown - only on the ground\n");
		else if (cal->acc_seen < 0)
			fprintf(fp, "  now: not lying on a side (more than 14 deg tilted) or moving\n");
		else if (cal->acc_done & (1u << cal->acc_seen))
			fprintf(fp, "  now: %s - done, turn to a missing side\n", side[cal->acc_seen]);
		else if (cal->acc_position == cal->acc_seen)
			fprintf(fp, "  now: %s - measuring, hold still (%.0f of 3 s)\n", side[cal->acc_seen],
				cal->acc_still);
		else
			fprintf(fp, "  now: %s - hold still\n", side[cal->acc_seen]);
	}

	if (cal->mount_valid && cal->mount_ground)
		fprintf(fp, "Mounting: roll %+.1f pitch %+.1f deg (ground measurement%s)\n",
			cal->gnd_roll / DEG, cal->gnd_pitch / DEG, cal->board_present ? ", in the sensorboard" : "");
	else if (cal->gnd_loaded)
		fprintf(fp, "Mounting: stored for another panel rotation, not used\n");
	else
		fprintf(fp, "Mounting: not set\n");
	if (cal->mag_loaded && cal->mag_rotation == cal->rotation)
		fprintf(fp, "Magnetometer: ground calibration, cockpit field %.1f %.1f %.1f uT%s\n",
			cal->mag_bias[0], cal->mag_bias[1], cal->mag_bias[2],
			cal->mag_vertical ? "" : " (vertical learned in flight)");
	else if (cal->mag_loaded)
		fprintf(fp, "Magnetometer: ground calibration for another panel rotation, not used\n");
	else
		fprintf(fp, "Magnetometer: no ground calibration (learned in flight)\n");
	if (cal->magfl_loaded && cal->magfl_rotation == cal->rotation)
		fprintf(fp, "  learned in an earlier flight: used at start%s\n",
			cal->magfl_3d ? ", with 3D calibration" : "");
	if (cal->mount_valid && cal->mount_ground)
		fprintf(fp, "  roll offset from flight: %+.1f deg (at most 2), pitch as measured\n",
			cal->mount_ofs / DEG);
	if (cal->new_mount)
		fprintf(fp, "  new ground measurement: roll %+.1f pitch %+.1f deg\n",
			cal->next_mount_roll / DEG, cal->next_mount_pitch / DEG);
	if ((cal->acc_valid || cal->new_acc) && cal->learn && cal->mount_valid && cal->mount_ground)
		fprintf(fp, "  roll offset in calm straight flight: %.0f s (first result after %.0f s)\n",
			cal->mount_time, MOUNT_FIRST);
	switch (cal->gm_state) {
	case IMU_GM_MEASURING:
		fprintf(fp, "  ground measurement: hold still, %.0f of %.0f s\n", cal->gm_still, GM_MEASURE);
		break;
	case IMU_GM_DONE:
		fprintf(fp, "  ground measurement: done\n");
		break;
	case IMU_GM_FAILED:
		fprintf(fp, "  ground measurement: FAILED, see last message\n");
		break;
	}
	fprintf(fp, "Last message: %s\n", cal->msg[0] ? cal->msg : "-");
	fprintf(fp, "%s\n", running ? "" : "(sensord_fusion not measuring)");
	fclose(fp);
	return rename(tmp, path);
}

/* ------------------------------------------- magnetometer on the ground -- */

void imu_cal_set_mag(t_imu_cal *cal, const float bias[3], bool vertical, float field)
{
	int k;

	cal->mag_loaded = true;
	cal->mag_rotation = cal->rotation;
	for (k = 0; k < 3; k++)
		cal->mag_bias[k] = bias[k];
	cal->mag_vertical = vertical;
	cal->mag_field = field;
	// a new ground calibration replaces what was learned in flight
	cal->magfl_loaded = cal->magfl_3d = false;
	cal->dirty = true;
}

void imu_cal_set_mag_flight(t_imu_cal *cal, const float bias[3], float field, float dm, const float p3d[12])
{
	int k;

	if (cal->rotation < 0)
		return;
	cal->magfl_loaded = true;
	cal->magfl_rotation = cal->rotation;
	for (k = 0; k < 3; k++)
		cal->magfl_bias[k] = bias[k];
	cal->magfl_field = field;
	cal->magfl_dm = dm;
	cal->magfl_3d = p3d != NULL;
	if (p3d)
		memcpy(cal->magfl_p, p3d, sizeof(cal->magfl_p));
	cal->dirty = true;
}

bool imu_cal_mag_flight(const t_imu_cal *cal, float bias[3], float *field, float *dm, float p3d[12], bool *have3d)
{
	int k;

	if (!cal->magfl_loaded || cal->rotation < 0 || cal->magfl_rotation != cal->rotation)
		return false;
	for (k = 0; k < 3; k++)
		bias[k] = cal->magfl_bias[k];
	*field = cal->magfl_field;
	*dm = cal->magfl_dm;
	*have3d = cal->magfl_3d;
	if (cal->magfl_3d)
		memcpy(p3d, cal->magfl_p, sizeof(cal->magfl_p));
	return true;
}

bool imu_cal_mag(const t_imu_cal *cal, float bias[3], bool *vertical, float *field)
{
	int k;

	if (!cal->mag_loaded || cal->rotation < 0 || cal->mag_rotation != cal->rotation)
		return false;
	for (k = 0; k < 3; k++)
		bias[k] = cal->mag_bias[k];
	*vertical = cal->mag_vertical;
	*field = cal->mag_field;
	return true;
}
