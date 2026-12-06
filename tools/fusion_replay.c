/*
	sensord - Sensor Interface for XCSoar Glide Computer - http://www.openvario.org/
    Copyright (C) 2014-2026  The openvario project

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
 * fusion_replay - run the vario filters on a sensord raw log
 *
 * Reads a raw log written by sensord (config: raw_log) or by
 * tools/sim/simulate.py and writes one CSV line per measurement loop with
 * the TE vario of the current sensord filter (Kalman on the TEK pressure,
 * as sent in $POV,E) and of the new inertial fusion (vario_fusion.c).
 *
 * usage: fusion_replay [options] raw.csv > result.csv
 *   -k factor   TEK probe compensation factor (default 1.0)
 *   -n          do not use the TEK pressure (electronic compensation only)
 *   -t tau      output low pass time constant in s (default 0.5)
 *   -o "+x -y -z"  mounting orientation, overrides the log header
 *   -p name=value  set a filter parameter (see vario_fusion.h), repeatable
 */

#include "../KalmanFilter1d.h"
#include "../vario.h"
#include "../vario_fusion.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

int g_debug = 0;

static int axis_index[3] = { 0, 1, 2 };
static float axis_sign[3] = { 1, 1, 1 };
static float gyro_bias[3] = { 0, 0, 0 };
static int have_orientation = 0;

static int parse_orientation(const char *s)
{
	char a[3][8];
	int k;

	if (sscanf(s, "%7s %7s %7s", a[0], a[1], a[2]) != 3)
		return -1;
	for (k = 0; k < 3; k++) {
		const char *p = a[k];
		axis_sign[k] = 1;
		if (*p == '+' || *p == '-') {
			if (*p == '-')
				axis_sign[k] = -1;
			p++;
		}
		if (*p < 'x' || *p > 'z')
			return -1;
		axis_index[k] = *p - 'x';
	}
	have_orientation = 1;
	return 0;
}

static int set_param(t_vario_fusion *vf, const char *arg)
{
	char name[32];
	float value;

	if (sscanf(arg, "%31[^=]=%f", name, &value) != 2)
		return -1;
#define P(field) if (!strcmp(name, #field)) { vf->field = value; return 0; }
	P(ahrs_kp) P(ahrs_ki) P(sig_acc_up) P(sig_bz) P(sig_acc_x) P(sig_bx) P(sig_da) P(aoa_offset) P(sig_da0)
	P(sig_h_static) P(sig_h_tek) P(sig_q) P(sig_v_min) P(tek_factor) P(out_tau) P(aoa_coeff) P(att_fc) P(aoa_fc) P(input_fc)
#undef P
	return -1;
}

int main(int argc, char **argv)
{
	t_vario_fusion vf;
	t_kalmanfilter1d kf;
	char line[512];
	char *orientation_arg = NULL;
	FILE *fp;
	int c, i;
	int rows = 0, kf_ready = 0;
	double t_last_tek = 0;
	float vario_old = 0;

	vf_init(&vf);

	while ((c = getopt(argc, argv, "k:nt:o:p:")) != -1) {
		switch (c) {
		case 'k': vf.tek_factor = atof(optarg); break;
		case 'n': vf.use_tek = false; break;
		case 't': vf.out_tau = atof(optarg); break;
		case 'o': orientation_arg = optarg; break;
		case 'p':
			if (set_param(&vf, optarg) < 0) {
				fprintf(stderr, "unknown parameter %s\n", optarg);
				return 1;
			}
			break;
		default:
			fprintf(stderr, "usage: %s [-k factor] [-n] [-t tau] [-o orientation] [-p name=value] raw.csv\n", argv[0]);
			return 1;
		}
	}
	if (optind >= argc) {
		fprintf(stderr, "missing raw log file\n");
		return 1;
	}
	fp = fopen(argv[optind], "r");
	if (!fp) {
		perror(argv[optind]);
		return 1;
	}
	if (orientation_arg && parse_orientation(orientation_arg) < 0) {
		fprintf(stderr, "invalid orientation %s\n", orientation_arg);
		return 1;
	}

	KalmanFilter1d_reset(&kf);
	kf.var_x_accel_ = 0.3f;

	printf("t,te_old,te_new,te_new_raw,vz_new,tas,roll_deg,pitch_deg,bz,bx,acc_path,alpha_deg,acc_up,da_deg,acc_n\n");

	while (fgets(line, sizeof(line), fp)) {
		double t;
		int static_updated, reject, imu_n = 0;
		float p_tek, p_static, p_dyn, kfp, kfdp;
		float a[3] = {0}, g[3] = {0};
		int n;

		if (line[0] == '#') {
			char *p = strstr(line, "gyro bias [deg/s]");
			if (p)
				sscanf(p + 17, "%f %f %f", &gyro_bias[0], &gyro_bias[1], &gyro_bias[2]);
			p = strstr(line, "orientation ");
			if (p && !orientation_arg && strncmp(p + 12, "not set", 7))
				parse_orientation(p + 12);
			continue;
		}
		if (line[0] == 't')   // column header
			continue;

		n = sscanf(line, "%lf,%d,%d,%f,%f,%f,%f,%f,%d,%f,%f,%f,%f,%f,%f",
			   &t, &static_updated, &reject, &p_tek, &p_static, &p_dyn, &kfp, &kfdp,
			   &imu_n, &a[0], &a[1], &a[2], &g[0], &g[1], &g[2]);
		if (n < 8)
			continue;
		if (n < 15)
			imu_n = 0;

		// --- current sensord filter: Kalman on the TEK pressure, updated
		// on the loops that read the TEK sensor, sent every 4th loop
		if (!static_updated && !reject && p_tek > 10000) {
			if (!kf_ready) {
				for (i = 0; i < 1000; i++)
					KalmanFiler1d_update(&kf, p_tek / 100, 0.25, 25e-3);
				kf_ready = 1;
			} else {
				KalmanFiler1d_update(&kf, p_tek / 100, 0.25, t - t_last_tek);
			}
			t_last_tek = t;
		}
		if (kf_ready && rows % 4 == 0)
			vario_old = ComputeVario(kf.x_abs_, kf.x_vel_);

		// --- new fusion
		if (imu_n > 0 && have_orientation) {
			float f_body[3], w_body[3];
			// time covered by the samples (100 Hz), see vf_predict()
			float dt = imu_n * 0.01f;
			int k;

			for (k = 0; k < 3; k++) {
				int s = axis_index[k];
				f_body[k] = axis_sign[k] * a[s];
				w_body[k] = axis_sign[k] * (g[s] - gyro_bias[s]) * (float)(M_PI / 180.0);
			}
			vf_predict(&vf, f_body, w_body, dt);
		}
		if (!reject) {
			if (static_updated)
				vf_update_static(&vf, p_static);
			else
				vf_update_tek(&vf, p_tek);
		}
		vf_update_dynamic(&vf, p_dyn);

		printf("%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.2f,%.2f,%.4f,%.4f,%.4f,%.3f,%.4f,%.3f,%.4f\n",
		       t, vario_old, vf.te_vario, vf.te_vario_raw, vf.vz,
		       vf.airspeed_valid ? vf.x[3] : 0.0,
		       vf.roll * 180 / M_PI, vf.pitch * 180 / M_PI, vf.x[2], vf.x[4],
		       vf.acc_x, vf.alpha * 180 / M_PI, vf.acc_up, vf.x[5] * 180 / M_PI, vf.acc_n);
		rows++;
	}

	if (!have_orientation)
		fprintf(stderr, "warning: no IMU orientation in the log and no -o option, fusion did not run\n");
	fclose(fp);
	return 0;
}
