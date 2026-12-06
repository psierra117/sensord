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
#define MOUNT_MAX (30.0 * DEG)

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
	cal->acc_position = -1;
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
		int r, k;

		if (sscanf(line, "acc %f %f %f %f %f %f", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6) {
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
				fprintf(stderr, "IMU calibration: accelerometer offset %+.3f %+.3f %+.3f m/s^2, "
					"gain %.4f %.4f %.4f\n", v[0], v[1], v[2], v[3], v[4], v[5]);
				found++;
			}
		} else if (sscanf(line, "gref %d %f", &r, &v[0]) == 2) {
			if (fabsf(v[0] - (float)G) < 0.25f * (float)G) {
				cal->gref_loaded = true;
				cal->gref_rotation = r;
				cal->gref = v[0];
				found++;
			}
		} else if (sscanf(line, "mount %d %f %f", &r, &v[0], &v[1]) == 3) {
			if (fabsf(v[0]) * DEG < MOUNT_MAX && fabsf(v[1]) * DEG < MOUNT_MAX) {
				cal->mount_loaded = true;
				cal->mount_rotation = r;
				cal->mount_roll = (float)(v[0] * DEG);
				cal->mount_pitch = (float)(v[1] * DEG);
				found++;
			}
		}
	}
	fclose(fp);
	if (rotation >= 0)
		imu_cal_set_rotation(cal, rotation);
	return found;
}

void imu_cal_set_rotation(t_imu_cal *cal, int rotation)
{
	cal->gref_valid = cal->gref_loaded && cal->gref_rotation == rotation;
	cal->mount_valid = false;
	if (cal->mount_loaded) {
		if (cal->mount_rotation != rotation) {
			fprintf(stderr, "IMU calibration: mounting trim belongs to panel rotation %d, now %d: "
				"not used, learned again\n", cal->mount_rotation, rotation);
		} else {
			cal->mount_valid = true;
			fprintf(stderr, "IMU calibration: mounting trim roll %+.1f pitch %+.1f deg\n",
				cal->mount_roll / DEG, cal->mount_pitch / DEG);
		}
	}
	if (!cal->mount_valid)
		cal->mount_roll = cal->mount_pitch = 0;
	mount_matrix(cal);
}

int imu_cal_save(t_imu_cal *cal, const char *path)
{
	FILE *fp = fopen(path, "w");

	if (!fp) {
		perror(path);
		return -1;
	}
	fprintf(fp, "# sensord IMU self calibration, written automatically, applied at start.\n"
		"# Delete this file to start over. Procedures after the Larus flight sensor.\n");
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
	if (cal->new_mount || cal->mount_valid) {
		fprintf(fp, "# mounting trim: panel rotation, roll and pitch (deg)\n");
		if (cal->new_mount)
			fprintf(fp, "mount %d %.2f %.2f\n", cal->next_mount_rotation,
				cal->next_mount_roll / DEG, cal->next_mount_pitch / DEG);
		else
			fprintf(fp, "mount %d %.2f %.2f\n", cal->mount_rotation,
				cal->mount_roll / DEG, cal->mount_pitch / DEG);
	}
	fclose(fp);
	cal->dirty = false;
	return 0;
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

	if (!cal->learn || !on_ground || cal->new_acc)
		goto none;
	for (k = 0; k < 3; k++)
		if (fabsf(gyro_dps[k]) > ACC_STILL_DPS)
			goto none;
	for (k = 0; k < 3; k++) {
		int o1 = (k + 1) % 3, o2 = (k + 2) % 3;
		if (fabsf(a[o1]) < ACC_DETECT && fabsf(a[o2]) < ACC_DETECT && fabsf(a[k]) > 1.0 * G - 2 * ACC_DETECT)
			pos = 2 * k + (a[k] > 0 ? 0 : 1);
	}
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
	fprintf(stderr, "IMU calibration: accelerometer position %c%c up measured (%.3f m/s^2), %d of 6\n",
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
				fprintf(stderr, "IMU calibration: accelerometer position %c%c up was tilted by %.0f deg, "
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
			fprintf(stderr, "IMU calibration: accelerometer result implausible (axis %c offset "
				"%.2f m/s^2, gain %.3f), discarded\n", 'X' + k, off[k], gain[k]);
			return 0;
		}
	for (k = 0; k < 3; k++) {
		cal->next_acc_off[k] = off[k];
		cal->next_acc_gain[k] = gain[k];
	}
	cal->new_acc = true;
	cal->dirty = true;
	// the 1 g reference of the uncalibrated sensor is not needed any more
	cal->new_gref = cal->gref_valid = cal->gref_loaded = false;
	fprintf(stderr, "IMU calibration: accelerometer offset %+.3f %+.3f %+.3f m/s^2, gain %.4f %.4f %.4f "
		"(used from the next start)\n", off[0], off[1], off[2], gain[0], gain[1], gain[2]);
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
 * direction in straight flight as body down. Here: mean roll and pitch of
 * the fusion over calm straight flight, accumulated over the session.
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
	// smoothed: gusts move the instant values all the time
	for (k = 0; k < 3; k++) {
		cal->mount_f_lp[k] += (float)((f[k] - cal->mount_f_lp[k]) * c);
		cal->mount_w_lp[k] += (float)((w[k] - cal->mount_w_lp[k]) * c);
	}
	fn = sqrt(cal->mount_f_lp[0] * cal->mount_f_lp[0] + cal->mount_f_lp[1] * cal->mount_f_lp[1] +
		  cal->mount_f_lp[2] * cal->mount_f_lp[2]) / (g_ref > 0 ? g_ref : G);
	wn = sqrt(cal->mount_w_lp[0] * cal->mount_w_lp[0] + cal->mount_w_lp[1] * cal->mount_w_lp[1] +
		  cal->mount_w_lp[2] * cal->mount_w_lp[2]);
	if (!flying || !straight || wn > MOUNT_RATE_MAX || fabs(fn - 1.0) > MOUNT_G_TOL) {
		cal->mount_steady = 0;
		return 0;
	}
	cal->mount_steady += dt;
	if (cal->mount_steady < MOUNT_STEADY)
		return 0;
	cal->mount_sum_roll += roll * dt;
	cal->mount_sum_pitch += pitch * dt;
	cal->mount_time += dt;

	need = cal->mount_saved_at > 0 ? cal->mount_saved_at + MOUNT_NEXT : MOUNT_FIRST;
	if (cal->mount_time < need)
		return 0;
	cal->mount_saved_at = cal->mount_time;
	{
		double dr = cal->mount_sum_roll / cal->mount_time;
		double dp = cal->mount_sum_pitch / cal->mount_time;
		double r0 = cal->mount_valid ? cal->mount_roll : 0.0;
		double p0 = cal->mount_valid ? cal->mount_pitch : 0.0;
		double r = r0 + dr, p = p0 + dp;

		if (fabs(r) > MOUNT_MAX || fabs(p) > MOUNT_MAX) {
			fprintf(stderr, "IMU calibration: mounting trim roll %.1f pitch %.1f deg out of range, ignored\n",
				r / DEG, p / DEG);
			return 0;
		}
		if (cal->mount_valid && fabs(dr) < MOUNT_MIN_CHANGE && fabs(dp) < MOUNT_MIN_CHANGE) {
			fprintf(stderr, "IMU calibration: mounting trim confirmed (residual roll %.2f pitch %.2f deg, "
				"%.0f s straight flight)\n", dr / DEG, dp / DEG, cal->mount_time);
			return 0;
		}
		cal->next_mount_rotation = rotation;
		cal->next_mount_roll = (float)r;
		cal->next_mount_pitch = (float)p;
		cal->new_mount = true;
		cal->dirty = true;
		fprintf(stderr, "IMU calibration: mounting trim roll %+.1f pitch %+.1f deg from %.0f s straight flight "
			"(used from the next start)\n", r / DEG, p / DEG, cal->mount_time);
	}
	return 1;
}
