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
 *   -c file     IMU self calibration to apply (imu_cal.h), as sensord at start
 *   -C file     write the calibration learned during the replay to this file
 *   -L          no self calibration learning
 */

#include "../KalmanFilter1d.h"
#include "../vario.h"
#include "../fusion/vario_fusion.h"
#include "../fusion/heading_wind.h"
#include "../fusion/imu_cal.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

int g_debug = 0;

static int axis_index[3] = { 0, 1, 2 };
static float axis_sign[3] = { 1, 1, 1 };
static float gyro_bias[3] = { 0, 0, 0 };
static int have_orientation = 0;
static t_imu_cal cal;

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

/* raw log columns are found by name (sensord and the simulator differ) */
enum { C_T, C_SU, C_REJ, C_PTEK, C_PST, C_PDYN, C_IMUN, C_AX, C_AY, C_AZ, C_GX, C_GY, C_GZ,
       C_MX, C_MY, C_MZ, C_GVN, C_GVE, C_N };
static const char *col_names[C_N] = { "t_mono_s", "static_updated", "reject", "p_tek_pa", "p_static_pa",
	"p_dyn_pa", "imu_n", "ax_ms2", "ay_ms2", "az_ms2", "gx_dps", "gy_dps", "gz_dps",
	"mx_ut", "my_ut", "mz_ut", "gnss_vn", "gnss_ve" };
static int col_index[C_N];

static int split_csv(char *line, char **field, int max)
{
	int n = 0;
	char *p = line;

	while (n < max) {
		field[n++] = p;
		p = strchr(p, ',');
		if (!p)
			break;
		*p++ = '\0';
	}
	if (n > 0)
		field[n - 1][strcspn(field[n - 1], "\r\n")] = '\0';
	return n;
}

static void parse_header(char *line)
{
	char *field[64];
	int n = split_csv(line, field, 64), i, k;

	for (k = 0; k < C_N; k++) {
		col_index[k] = -1;
		for (i = 0; i < n; i++)
			if (!strcmp(field[i], col_names[k]))
				col_index[k] = i;
	}
}

/* value of column k, false if the column is missing or empty */
static bool col(char **field, int n, int k, double *v)
{
	int i = col_index[k];

	if (i < 0 || i >= n || field[i][0] == '\0')
		return false;
	*v = atof(field[i]);
	return true;
}

static int set_hw_param(t_heading_wind *hw, const char *name, float value)
{
#define P(field) if (!strcmp(name, #field)) { hw->field = value; return 0; }
	P(gnss_latency) P(sig_gnss) P(sig_psi) P(sig_bpsi) P(sig_wind) P(sig_mag) P(sig_mag_earth)
	P(sig_mag_bias) P(mag_off_deg) P(mag_on_deg) P(mag_on_time) P(mag_relearn_time) P(use_mag) P(latency_adapt)
#undef P
	return -1;
}

static t_heading_wind hw;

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
	return set_hw_param(&hw, name, value);
}

int main(int argc, char **argv)
{
	t_vario_fusion vf;
	t_kalmanfilter1d kf;
	char line[1024];
	char *orientation_arg = NULL;
	FILE *fp;
	int c, i;
	int rows = 0, kf_ready = 0;
	double t_last_tek = 0;
	float vario_old = 0;

	char *cal_in = NULL, *cal_out = NULL;

	vf_init(&vf);
	hw_init(&hw);
	imu_cal_init(&cal);
	for (i = 0; i < C_N; i++)
		col_index[i] = i < C_IMUN ? i : (i < C_MX ? i + 2 : -1);   // old logs without header

	while ((c = getopt(argc, argv, "k:nt:o:p:c:C:L")) != -1) {
		switch (c) {
		case 'k': vf.tek_factor = atof(optarg); break;
		case 'n': vf.use_tek = false; break;
		case 't': vf.out_tau = atof(optarg); break;
		case 'o': orientation_arg = optarg; break;
		case 'c': cal_in = optarg; break;
		case 'C': cal_out = optarg; break;
		case 'L': cal.learn = false; break;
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

	if (cal_in && imu_cal_load(&cal, cal_in, 0) < 0)
		fprintf(stderr, "no calibration file %s\n", cal_in);
	if (!cal.acc_valid && cal.gref_valid)
		vf.g_ref = cal.gref;

	KalmanFilter1d_reset(&kf);
	kf.var_x_accel_ = 0.3f;

	printf("t,te_old,te_new,te_new_raw,vz_new,tas,roll_deg,pitch_deg,bz,bx,acc_path,alpha_deg,acc_up,da_deg,acc_n,"
	       "heading_deg,heading_valid,wind_n,wind_e,wind_valid,mag_state,mag_err_deg,fus_ok,te_sent,flight_state,released\n");

	while (fgets(line, sizeof(line), fp)) {
		double t, v;
		int static_updated, reject, imu_n = 0;
		float p_tek, p_static, p_dyn;
		float a[3] = {0}, g[3] = {0}, w_body[3] = {0};
		char *field[64];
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
		if (line[0] == 't') {   // column header
			parse_header(line);
			continue;
		}

		n = split_csv(line, field, 64);
		if (!col(field, n, C_T, &t) || !col(field, n, C_PDYN, &v))
			continue;
		p_dyn = v;
		static_updated = col(field, n, C_SU, &v) ? (int)v : 0;
		reject = col(field, n, C_REJ, &v) ? (int)v : 0;
		p_tek = col(field, n, C_PTEK, &v) ? v : 0;
		p_static = col(field, n, C_PST, &v) ? v : 0;
		if (col(field, n, C_IMUN, &v) && v > 0) {
			int k, ok = 1;
			imu_n = (int)v;
			for (k = 0; k < 3; k++) {
				double x;
				ok &= col(field, n, C_AX + k, &x); a[k] = x;
				ok &= col(field, n, C_GX + k, &x); g[k] = x;
			}
			if (!ok)
				imu_n = 0;
		}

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
		if (kf_ready && rows % 4 == 0) {
			vario_old = ComputeVario(kf.x_abs_, kf.x_vel_);
			if (vf_supervise(&vf, vario_old, 0.05f))
				fprintf(stderr, "t=%.1f s: fusion differs from the classic vario, restarted\n", t);
		}

		// --- new fusion
		if (imu_n > 0 && have_orientation) {
			float f_body[3];
			// time covered by the samples (100 Hz), see vf_predict()
			float dt = imu_n * 0.01f;
			int k;

			{
				float gs[3];
				for (k = 0; k < 3; k++)
					gs[k] = g[k] - gyro_bias[k];
				imu_cal_learn_acc(&cal, a, gs, dt, p_dyn < IMU_CAL_GROUND_PA);
			}
			imu_cal_acc(&cal, a);
			for (k = 0; k < 3; k++) {
				int s = axis_index[k];
				f_body[k] = axis_sign[k] * a[s];
				w_body[k] = axis_sign[k] * (g[s] - gyro_bias[s]) * (float)(M_PI / 180.0);
			}
			imu_cal_mount(&cal, f_body);
			imu_cal_mount(&cal, w_body);
			vf_predict(&vf, f_body, w_body, dt);
			if (p_dyn < IMU_CAL_GROUND_PA && vf.g_ref_time > 3.0f)
				imu_cal_learn_gref(&cal, 0, vf.g_ref);
			if (vf.kf_init) {
				float wc[3];
				for (k = 0; k < 3; k++)
					wc[k] = w_body[k] - vf.gyro_bias[k];
				imu_cal_learn_mount(&cal, 0, vf.airspeed_valid, vf.flight_state == VF_STRAIGHT, vf.g_ref,
						    vf.roll, vf.pitch, f_body, wc, dt);
			}

			// --- heading and wind
			if (vf.kf_init) {
				float w[3];
				for (k = 0; k < 3; k++)
					w[k] = w_body[k] - vf.gyro_bias[k];
				hw_predict(&hw, vf.roll, vf.pitch, vf.alpha + vf.x[5], vf.x[3], vf.airspeed_valid, w, dt);
			}
		}
		if (!reject) {
			if (static_updated)
				vf_update_static(&vf, p_static);
			else
				vf_update_tek(&vf, p_tek);
		}
		vf_update_dynamic(&vf, p_dyn);

		{
			double mx, my, mz, gvn, gve;
			if (have_orientation && col(field, n, C_MX, &mx) && col(field, n, C_MY, &my) &&
			    col(field, n, C_MZ, &mz)) {
				float ms[3] = { mx, my, mz }, mb[3];
				int k;
				for (k = 0; k < 3; k++)
					mb[k] = axis_sign[k] * ms[axis_index[k]];
				imu_cal_mount(&cal, mb);
				hw_update_mag(&hw, mb);
			}
			if (col(field, n, C_GVN, &gvn) && col(field, n, C_GVE, &gve))
				hw_update_gnss(&hw, gvn, gve);
		}

		printf("%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.2f,%.2f,%.4f,%.4f,%.4f,%.3f,%.4f,%.3f,%.4f,"
		       "%.2f,%d,%.3f,%.3f,%d,%d,%.2f,%d,%.4f,%d,%d\n",
		       t, vario_old, vf.te_vario, vf.te_vario_raw, vf.vz,
		       vf.airspeed_valid ? vf.x[3] : 0.0,
		       vf.roll * 180 / M_PI, vf.pitch * 180 / M_PI, vf.x[2], vf.x[4],
		       vf.acc_x, vf.alpha * 180 / M_PI, vf.acc_up, vf.x[5] * 180 / M_PI, vf.acc_n,
		       hw.heading * 180 / M_PI, hw.heading_valid, hw.wind_n, hw.wind_e, hw.wind_valid,
		       hw.mag_state, hw.mag_err * 180 / M_PI,
		       vf.kf_init, vf.released ? vf.te_vario : vario_old, vf.flight_state, vf.released);
		rows++;
	}

	fprintf(stderr, "fusion: alignment postponed %lu times, %lu restarts\n", vf.align_waits, vf.restarts);
	fprintf(stderr, "heading/wind: GNSS latency %.2f s, %lu GNSS used, %lu rejected, %lu magnetometer rejected\n",
		hw.x[HW_LAT], hw.gnss_used, hw.gnss_rejected, hw.mag_rejected);
	if (!have_orientation)
		fprintf(stderr, "warning: no IMU orientation in the log and no -o option, fusion did not run\n");
	fclose(fp);
	if (cal_out) {
		if (cal.dirty)
			imu_cal_save(&cal, cal_out);
		else
			fprintf(stderr, "calibration: nothing new learned, %s not written\n", cal_out);
	}
	return 0;
}
