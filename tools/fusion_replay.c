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
 *   -m          magnetometer ground calibration from the start of the log
 *               (tools/sim/simulate.py swing), stored with -C
 *   -P lat,lon  position for the earth field model (ground calibration)
 *   -3 0|1[,deg]  3D magnetometer calibration of the heading filter
 *               (mag3d.h), default 1; deg: heading uncertainty to learn
 *               (default 3)
 *   -W t        ground measurement of the mounting from time t (s)
 *   -F mask[,sig_v,sig_vz,sig_hdg]  with -G: our filters use the own
 *               receiver at 10 Hz (as one source of sensord_fusion):
 *               1 = ground velocity for heading and wind (instead of the
 *               FLARM column), 2 = vertical velocity for the vario,
 *               4 = heading of two antennas, 8 = airspeed from the GNSS
 *               velocity minus the mean wind; sigmas in m/s, m/s, deg,
 *               m/s, and the wind low pass in s; 32 = attitude aided with
 *               the GNSS acceleration (vf_update_gnss_velocity);
 *               default with -G: 36 (32 and 4), as sensord_fusion;
 *               -F 0: our filters without the receiver
 */

#include "../KalmanFilter1d.h"
#include "../vario.h"
#include "../fusion/vario_fusion.h"
#include "../fusion/heading_wind.h"
#include "../fusion/imu_cal.h"
#include "../fusion/larus_nav.h"
#include "../fusion/larus_guard.h"
#include "../fusion/mag3d.h"
#include "../fusion/mag_ground.h"
#include "../fusion/flight.h"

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
static t_mag_ground mg;
static bool mg_run;
// ground calibration of the magnetometer from -c: start value of the models
static bool mag_prior;
static float mag_prior_bias[3], mag_prior_field;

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
	P(sig_mag_bias) P(sig_earth_dir) P(mag_off_deg) P(mag_on_deg) P(mag_on_time) P(mag_relearn_time) P(use_mag) P(latency_adapt)
#undef P
	// heading check, both (hc_tau, hc_bad_deg, hc_ok_deg, hc_hold, hc_coverage_max)
#define P(field) if (!strcmp(name, "hc_" #field)) { hw->check_out.field = hw->check_dual.field = value; return 0; }
	P(tau) P(bad_deg) P(ok_deg) P(hold) P(coverage_max)
#undef P
	return -1;
}

static t_heading_wind hw;
static t_mag3d m3;

/*
 * Larus navigator (Single-/Dual-GNSS) on the receiver file of the simulator
 * (simulate.py --gnss10): columns t_mono_s,lat,lon,h_msl,h_ell,vn,ve,vd,
 * sacc,hacc,num_sv,fix,dgnss_heading
 */
static FILE *gnss_fp;
static bool gnss_have;           // gnss_next holds the next row
static double gnss_next_t;
static t_gnss_fix gnss_next;
static t_gnss_relpos gnss_next_rel;
// -F: our filters use the own receiver
static int feed_mask = -1;   // -1: as sensord_fusion (FEED_DEVICE with -G)
static float feed_sig_v = 1.0f, feed_sig_vz = 0.15f, feed_sig_hdg = 1.0f;
static float feed_sig_tas = 0.2f, feed_wind_tau = 20.0f;
static double feed_wn, feed_we;
// 16: complementary airspeed: pitot below, GNSS minus wind above 1/comp_tau
static float feed_comp_tau = 5.0f;
static double feed_lp_pitot, feed_lp_gnss;
static bool feed_comp_init;
static bool feed_wind;
#define FEED_LATENCY 0.05f
// what sensord_fusion does with the own receiver (main.c usb_gnss_step)
#define FEED_DEVICE (32 | 4)
static t_gnss_fix larus_fix;
static t_larus_guard lg;
static t_vario_fusion *vfp;
static double plug_t = -1e9, unplug_t = 1e9;   // receiver in use (Single-/Dual-GNSS) between
static bool mode_on;
// flying or on the ground, as sensord_fusion (airspeed and GNSS ground speed)
static t_flight flight;
static double mount_at = -1;   // -W: start the ground measurement of the mounting
static double pos_lat, pos_lon;
static bool pos_have;

static void mg_begin(void)
{
	float decl, incl;
	mg_start(&mg);
	if (pos_have && larus_earth_field(pos_lat, pos_lon, &decl, &incl))
		mg_set_inclination(&mg, incl);
}
static int larus_samples;
static t_larus_out larus_out;
static bool larus_seed_tried;
static bool no_seed;

static bool gnss_read_row(void)
{
	char line[512];
	char *f[16];
	int n;

	while (fgets(line, sizeof(line), gnss_fp)) {
		double t;
		if (line[0] == 't' || line[0] == '#')
			continue;
		n = split_csv(line, f, 16);
		if (n < 12)
			continue;
		t = atof(f[0]);
		memset(&gnss_next, 0, sizeof(gnss_next));
		memset(&gnss_next_rel, 0, sizeof(gnss_next_rel));
		gnss_next_t = t;
		gnss_next.lat = atof(f[1]);
		gnss_next.lon = atof(f[2]);
		gnss_next.h_msl = atof(f[3]);
		gnss_next.h_ell = atof(f[4]);
		gnss_next.vn = atof(f[5]);
		gnss_next.ve = atof(f[6]);
		gnss_next.vd = atof(f[7]);
		gnss_next.sacc = atof(f[8]);
		gnss_next.hacc = atof(f[9]);
		gnss_next.num_sv = atoi(f[10]);
		gnss_next.fix_type = atoi(f[11]);
		gnss_next.fix_ok = gnss_next.fix_type >= 3;
		gnss_next.pdop = 1.2f;
		gnss_next.year = 2026; gnss_next.month = 7; gnss_next.day = 1;
		t += 10 * 3600.0;   // some time of the day
		gnss_next.hour = (int)(t / 3600);
		gnss_next.min = (int)(fmod(t, 3600.0) / 60);
		gnss_next.sec = fmod(t, 60.0);
		if (n > 12 && f[12][0]) {
			gnss_next_rel.valid = true;
			gnss_next_rel.heading = atof(f[12]);
		}
		return true;
	}
	return false;
}

// as larus_ours() in sensord_fusion
static void ours(t_lg_ours *o)
{
	o->airborne = flight.flying;
	o->aligned = vfp->kf_init;
	o->released = vfp->kf_init && vfp->released;
	o->straight = vfp->kf_init && vfp->flight_state == VF_STRAIGHT;
	o->roll = vfp->roll;
	o->pitch = vfp->pitch;
	o->heading_valid = hw.heading_valid;
	o->heading = hw.heading;
}

// every IMU row: imu_n samples at 100 Hz with the mean of the row; the
// start as larus_gnss() in sensord_fusion
static void larus_step(double t, const float f_body[3], const float w_body[3], const float mag[3],
		       int imu_n, float p_static, float p_dyn)
{
	static const char *how[] = { "", "ground", "from our fusion", "straight flight" };
	int k;

	while (gnss_have && gnss_next_t <= t) {
		bool in_mode = gnss_next_t >= plug_t && gnss_next_t < unplug_t;

		if (!in_mode && mode_on) {
			mode_on = false;
			if (lg.running)
				fprintf(stderr, "t=%.1f s: Larus: USB GNSS no longer in use\n", t);
			lg_stop(&lg);
		}
		if (in_mode) {
			// Larus gets no antenna heading that deviates from the GNSS vectors
			t_gnss_relpos lrel = gnss_next_rel;
			if (hw.check_dual.state == HC_BAD)
				lrel.valid = false;
			mode_on = true;
			// as sensord_fusion: the flight state gets the receiver velocity once per second
			if (gnss_next.fix_ok) {
				static int flight_sec = -1;
				if ((int)gnss_next.sec != flight_sec) {
					flight_sec = (int)gnss_next.sec;
					flight_gnss(&flight, gnss_next.vn, gnss_next.ve);
				}
			}
			if (lg.running) {
				larus_nav_gnss(&gnss_next, &lrel);
			} else if (p_static > 10000) {
				t_lg_ours o;
				int mode;
				ours(&o);
				mode = lg_start_mode(&lg, &o, lrel.valid);
				if (mode == LG_START_OURS)
					larus_nav_start_from(&gnss_next, &lrel, vfp->roll, vfp->pitch,
							     lrel.valid ?
							     lrel.heading * (float)(M_PI / 180.0) : hw.heading,
							     p_static);
				else if (mode != LG_WAIT)
					larus_nav_start(&gnss_next, &lrel, f_body, mag, p_static);
				if (mode != LG_WAIT) {
					lg_started(&lg, mode);
					fprintf(stderr, "t=%.1f s: Larus: started (%s)\n", t, how[mode]);
				}
			}
			larus_fix = gnss_next;
			if (feed_mask && gnss_next.fix_ok) {
				if (feed_mask & 1)
					hw_update_gnss(&hw, gnss_next.vn, gnss_next.ve);
				if (feed_mask & 2)
					vf_update_gnss_vz(vfp, -gnss_next.vd, FEED_LATENCY, feed_sig_vz);
				if ((feed_mask & 32) && hw.heading_valid) {
					float v3[3] = { gnss_next.vn, gnss_next.ve, gnss_next.vd };
					// age: latency plus the time since the row was due
					vf_update_gnss_velocity(vfp, v3, FEED_LATENCY + (float)(t - gnss_next_t), hw.heading);
				}
				if ((feed_mask & 4) && gnss_next_rel.valid)
					hw_update_heading(&hw, gnss_next_rel.heading * (float)(M_PI / 180.0),
							  FEED_LATENCY, feed_sig_hdg * (float)(M_PI / 180.0));
				if ((feed_mask & 8) && hw.wind_valid) {
					double c = 0.1 / (feed_wind_tau + 0.1), dn, de;
					if (!feed_wind) {
						feed_wn = hw.wind_n;
						feed_we = hw.wind_e;
						feed_wind = true;
					}
					feed_wn += (hw.wind_n - feed_wn) * c;
					feed_we += (hw.wind_e - feed_we) * c;
					dn = gnss_next.vn - feed_wn;
					de = gnss_next.ve - feed_we;
					{
						double vi = sqrt(dn * dn + de * de + (double)gnss_next.vd * gnss_next.vd);
						if (feed_mask & 16) {
							double vp = p_dyn > 30 ? sqrt(2.0 * p_dyn / vfp->rho) : vi;
							double cc = 0.1 / (feed_comp_tau + 0.1);
							if (!feed_comp_init) {
								feed_lp_pitot = vp;
								feed_lp_gnss = vi;
								feed_comp_init = true;
							}
							feed_lp_pitot += (vp - feed_lp_pitot) * cc;
							feed_lp_gnss += (vi - feed_lp_gnss) * cc;
							vi = feed_lp_pitot + (vi - feed_lp_gnss);
						}
						vf_update_gnss_airspeed(vfp, (float)vi, FEED_LATENCY, feed_sig_tas);
					}
				}
				/* as sensord_fusion: the heading filter gets the receiver
				 * velocity once per second, in place of the FLARM */
				if (!(feed_mask & 1)) {
					static int last_sec = -1;
					int sec = (int)gnss_next.sec;
					if (sec != last_sec) {
						last_sec = sec;
						hw.gnss_latency = FEED_LATENCY;   // start value
						hw_update_gnss(&hw, gnss_next.vn, gnss_next.ve);
					}
				}
			}
		}
		gnss_have = gnss_read_row();
	}
	if (!lg.running)
		return;
	// as sensord_fusion: start the Larus magnetometer from our model once
	if (!larus_seed_tried && !no_seed && m3_seed_larus(&m3, &hw, &cal))
		larus_seed_tried = true;
	for (k = 0; k < imu_n; k++) {
		larus_nav_100hz(f_body, w_body, mag, p_static, p_dyn < 0 ? 0 : p_dyn);
		if (++larus_samples % 10 == 0) {
			if (larus_nav_10hz(&larus_fix, p_static))
				fprintf(stderr, "t=%.1f s: Larus: landing detected\n", t);
			larus_nav_output(&larus_out);
		}
	}
}

static void larus_check(double t, float te_classic)
{
	t_lg_ours o;
	bool was = lg.released;
	int rc;

	ours(&o);
	rc = lg_check(&lg, &larus_out, te_classic, &o, 0.05f);
	// as sensord_fusion: the Larus heading is checked against the GNSS vectors
	hw_set_ext_heading(&hw, lg.running && lg.released ? larus_out.heading : NAN);
	if (!was && lg.released)
		fprintf(stderr, "t=%.1f s: Larus: released\n", t);
	if (rc == 1)
		fprintf(stderr, "t=%.1f s: Larus: %s, restart %d\n", t, lg.why, lg.trips);
	else if (rc == 2)
		fprintf(stderr, "t=%.1f s: Larus: %s, off\n", t, lg.why);
}

static int set_param(t_vario_fusion *vf, const char *arg)
{
	char name[32];
	float value;

	if (sscanf(arg, "%31[^=]=%f", name, &value) != 2)
		return -1;
#define P(field) if (!strcmp(name, #field)) { vf->field = value; return 0; }
	P(ahrs_kp) P(ahrs_ki) P(sig_acc_up) P(sig_bz) P(sig_acc_x) P(sig_bx) P(sig_da) P(aoa_offset) P(sig_da0)
	P(sig_h_static) P(sig_h_tek) P(sig_q) P(sig_v_min) P(tek_factor) P(out_tau) P(aoa_coeff) P(att_fc) P(aoa_fc) P(input_fc) P(gnss_window)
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
	bool m3_enable = true;
	float m3_psi = 0;
	double m3_stored_t = 0;
	char *gnss_in = NULL, *larus_store = NULL;
	float mag_last[3] = { 0, 0, 0 }, p_static_last = 0;

	vf_init(&vf);
	vfp = &vf;
	lg_init(&lg);
	hw_init(&hw);
	imu_cal_init(&cal);
	flight_init(&flight);
	for (i = 0; i < C_N; i++)
		col_index[i] = i < C_IMUN ? i : (i < C_MX ? i + 2 : -1);   // old logs without header

	while ((c = getopt(argc, argv, "k:nt:o:p:c:C:LG:M:Sg:u:mP:F:W:3:")) != -1) {
		switch (c) {
		case 'k': vf.tek_factor = atof(optarg); break;
		case 'n': vf.use_tek = false; break;
		case 't': vf.out_tau = atof(optarg); break;
		case 'o': orientation_arg = optarg; break;
		case 'c': cal_in = optarg; break;
		case 'C': cal_out = optarg; break;
		case 'L': cal.learn = false; break;
		case 'G': gnss_in = optarg; break;
		case 'M': larus_store = optarg; break;
		case 'S': no_seed = true; break;
		case 'g': plug_t = atof(optarg); break;
		case 'u': unplug_t = atof(optarg); break;
		case 'm': mg_run = true; break;
		case '3': m3_enable = atoi(optarg) != 0;
			if (strchr(optarg, ','))
				m3_psi = atof(strchr(optarg, ',') + 1);
			break;
		case 'W': mount_at = atof(optarg); break;
		case 'F':
			sscanf(optarg, "%d,%f,%f,%f,%f,%f,%f", &feed_mask, &feed_sig_v, &feed_sig_vz, &feed_sig_hdg,
			       &feed_sig_tas, &feed_wind_tau, &feed_comp_tau);
			if (feed_mask & 1) {
				hw.sig_gnss = feed_sig_v;
				hw.gnss_latency = FEED_LATENCY;
			}
			break;
		case 'P':
			if (sscanf(optarg, "%lf,%lf", &pos_lat, &pos_lon) != 2) {
				fprintf(stderr, "-P lat,lon\n");
				return 1;
			}
			pos_have = true;
			break;
		case 'p':
			if (set_param(&vf, optarg) < 0) {
				fprintf(stderr, "unknown parameter %s\n", optarg);
				return 1;
			}
			break;
		default:
			fprintf(stderr, "usage: %s [-k factor] [-n] [-t tau] [-o orientation] [-p name=value]\n"
				"       [-G receiver.gnss.csv [-M larus_mag_store] [-S] [-g t_plug] [-u t_unplug]]\n"
				"       [-c cal] [-C cal] [-L] [-m] [-P lat,lon] raw.csv\n", argv[0]);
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
	if (cal.rotation < 0)
		imu_cal_set_rotation(&cal, 0);   // one panel rotation in the replay
	if (!cal.acc_valid && cal.gref_valid)
		vf.g_ref = cal.gref;
	m3_init(&m3);
	m3.enabled = m3_enable;
	if (m3_psi > 0)
		m3.psi_known = m3_psi * (float)(M_PI / 180.0);
	{
		// as sensord_fusion with a position (FLARM RMC): earth field from
		// the model; start values learned in an earlier flight, else the
		// ground calibration
		float decl = 0, incl = 0;
		bool earth = pos_have && larus_earth_field(pos_lat, pos_lon, &decl, &incl);
		bool vertical;
		int prior = m3_prior(&m3, &hw, &cal, earth, decl, incl);

		if (prior == M3_PRIOR_FLIGHT)
			fprintf(stderr, "magnetometer: learned in an earlier flight%s\n",
				m3.have ? ", with 3D calibration" : "");
		else if (prior == M3_PRIOR_GROUND && imu_cal_mag(&cal, mag_prior_bias, &vertical, &mag_prior_field))
			fprintf(stderr, "magnetometer: ground calibration %.1f %.1f %.1f uT%s\n", mag_prior_bias[0],
				mag_prior_bias[1], mag_prior_bias[2], vertical ? "" : " (vertical learned in flight)");
		// Larus seed (m3_seed_larus): ground calibration with the vertical part
		mag_prior = imu_cal_mag(&cal, mag_prior_bias, &vertical, &mag_prior_field) && vertical;
	}
	// with -W the compass calibration starts after the mounting
	if (mg_run && mount_at < 0)
		mg_begin();

	if (feed_mask < 0)
		feed_mask = gnss_in ? FEED_DEVICE : 0;
	if (gnss_in) {
		gnss_fp = fopen(gnss_in, "r");
		if (!gnss_fp) {
			perror(gnss_in);
			return 1;
		}
		gnss_have = gnss_read_row();
		larus_nav_init(larus_store ? larus_store : "");
	}

	KalmanFilter1d_reset(&kf);
	kf.var_x_accel_ = 0.3f;

	printf("t,te_old,te_new,te_new_raw,vz_new,tas,roll_deg,pitch_deg,bz,bx,acc_path,alpha_deg,acc_up,da_deg,acc_n,"
	       "heading_deg,heading_valid,wind_n,wind_e,wind_valid,mag_state,mag_err_deg,fus_ok,te_sent,flight_state,released,w_air,"
	       "hc_out,hc_out_deg,hc_dual,hc_dual_deg");
	if (gnss_fp)
		printf(",l_run,l_ok,l_roll_deg,l_pitch_deg,l_heading_deg,l_vario,l_vario_avg,l_wind_n,l_wind_e,"
		       "l_wind_avg_n,l_wind_avg_e,l_circling,l_mag_dist,l_mag_src,l_hdg_ok,hc_larus,hc_larus_deg");
	printf("\n");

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
		{
			static double t_prev = -1.0;
			double gvn, gve;
			// as sensord_fusion: the FLARM velocity only while the own receiver is not in use
			if (col(field, n, C_GVN, &gvn) && col(field, n, C_GVE, &gve) && !mode_on)
				flight_gnss(&flight, gvn, gve);
			flight_step(&flight, t_prev < 0.0 ? 0.0f : (float)(t - t_prev), p_dyn);
			t_prev = t;
		}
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
			if (gnss_fp)
				larus_check(t, vario_old);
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
				imu_cal_learn_acc(&cal, a, gs, dt, !flight.flying);
			}
			imu_cal_acc(&cal, a);
			for (k = 0; k < 3; k++) {
				int s = axis_index[k];
				f_body[k] = axis_sign[k] * a[s];
				w_body[k] = axis_sign[k] * (g[s] - gyro_bias[s]) * (float)(M_PI / 180.0);
			}
			// -W: ground measurement of the mounting, as sensord_fusion
			if (mount_at >= 0 && t >= mount_at) {
				mount_at = -1;
				imu_cal_start_mount_ground(&cal);
			}
			if (cal.gm_state == IMU_GM_MEASURING) {
				float gs[3];
				for (k = 0; k < 3; k++)
					gs[k] = g[k] - gyro_bias[k];
				if (imu_cal_learn_mount_ground(&cal, 0, f_body, gs, dt, !flight.flying)) {
					imu_cal_apply(&cal);
					vf_restart(&vf);
					fprintf(stderr, "t=%.1f s: %s\n", t, cal.msg);
					if (mg_run)
						mg_begin();
				}
			}
			imu_cal_mount(&cal, f_body);
			imu_cal_mount(&cal, w_body);
			vf_predict(&vf, f_body, w_body, dt);
			mg_imu(&mg, f_body, w_body, dt, !flight.flying);
			if (!flight.flying && vf.g_ref_time > 3.0f)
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
		if (static_updated && !reject && p_static > 10000)
			p_static_last = p_static;
		if (gnss_fp && imu_n > 0 && have_orientation) {
			float fb[3], wb[3];
			int k;
			// as in sensord_fusion: calibrated, mounted body frame
			for (k = 0; k < 3; k++) {
				int s = axis_index[k];
				fb[k] = axis_sign[k] * a[s];
				wb[k] = axis_sign[k] * (g[s] - gyro_bias[s]) * (float)(M_PI / 180.0);
			}
			imu_cal_mount(&cal, fb);
			imu_cal_mount(&cal, wb);
			larus_step(t, fb, wb, mag_last, imu_n, p_static_last, p_dyn);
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
				if (mg.state == MG_MEASURING) {
					char d[200];
					mg_mag(&mg, mb);
					if (mg.state != MG_MEASURING) {
						mg_describe(&mg, d, sizeof(d));
						fprintf(stderr, "t=%.1f s: %s\n", t, d);
						if (mg.state == MG_DONE)
							imu_cal_set_mag(&cal, mg.bias, mg.bias_vertical,
									mg.bias_vertical ? mg.field : mg.field_h);
					}
				}
				{
					float mc[3];
					unsigned rejected = m3.rejected;
					m3_step(&m3, &hw, mb, mc);
					if (m3.changed || m3.rejected != rejected)
						fprintf(stderr, "t=%.1f s: 3D magnetometer: %s\n", t, m3.msg);
					hw_update_mag(&hw, mc);
				}
				memcpy(mag_last, mb, sizeof(mag_last));
				// as sensord_fusion (mag_model_store): keep the model every
				// 5 min and after a new 3D calibration
				if ((m3.changed || t - m3_stored_t > 300.0) && m3_store(&m3, &hw, &cal)) {
					m3_stored_t = t;
					m3.changed = false;
				}
			}
			// as sensord_fusion: while the own receiver is in use (and feeds
			// our filters) the FLARM velocity is not used
			if (col(field, n, C_GVN, &gvn) && col(field, n, C_GVE, &gve) &&
			    !(feed_mask && mode_on))
				hw_update_gnss(&hw, gvn, gve);
		}

		printf("%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.2f,%.2f,%.4f,%.4f,%.4f,%.3f,%.4f,%.3f,%.4f,"
		       "%.2f,%d,%.3f,%.3f,%d,%d,%.2f,%d,%.4f,%d,%d",
		       t, vario_old, vf.te_vario, vf.te_vario_raw, vf.vz,
		       vf.airspeed_valid ? vf.x[3] : 0.0,
		       vf.roll * 180 / M_PI, vf.pitch * 180 / M_PI, vf.x[2], vf.x[4],
		       vf.acc_x, vf.alpha * 180 / M_PI, vf.acc_up, vf.x[5] * 180 / M_PI, vf.acc_n,
		       hw.heading * 180 / M_PI, hw.heading_valid, hw.wind_n, hw.wind_e, hw.wind_valid,
		       hw.mag_state, hw.mag_err * 180 / M_PI,
		       vf.kf_init, vf.released ? vf.te_vario : vario_old, vf.flight_state, vf.released);
		printf(",%.4f,%d,%.2f,%d,%.2f", vf.w_air,
		       hw.check_out.observable ? hw.check_out.state : -hw.check_out.state - 1,
		       hw.check_out.offset * 180 / M_PI,
		       hw.check_dual.observable ? hw.check_dual.state : -hw.check_dual.state - 1,
		       hw.check_dual.offset * 180 / M_PI);
		if (gnss_fp)
			printf(",%d,%d,%.2f,%.2f,%.2f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%d,%.3f,%d,%d,%d,%.2f",
			       lg.running, lg_in_use(&lg), larus_out.roll * 180 / M_PI, larus_out.pitch * 180 / M_PI,
			       larus_out.heading * 180 / M_PI, larus_out.vario, larus_out.vario_average,
			       larus_out.wind_n, larus_out.wind_e, larus_out.wind_avg_n, larus_out.wind_avg_e,
			       larus_out.circling, larus_out.magnetic_disturbance, larus_out.mag_source,
			       lg.running && lg.heading_ok,
			       hw.check_ext.observable ? hw.check_ext.state : -hw.check_ext.state - 1,
			       hw.check_ext.offset * 180 / M_PI);
		printf("\n");
		rows++;
	}

	fprintf(stderr, "fusion: alignment postponed %lu times, %lu restarts, %lu GNSS attitude corrections\n",
		vf.align_waits, vf.restarts, vf.gnss_att_used);
	fprintf(stderr, "heading/wind: GNSS latency %.2f s, %lu GNSS used, %lu rejected, %lu magnetometer rejected\n",
		hw.x[HW_LAT], hw.gnss_used, hw.gnss_rejected, hw.mag_rejected);
	fprintf(stderr, "heading check: filter %s (%.1f deg, airspeed factor %.3f), two antennas %s (%.1f deg)\n",
		hc_state_name(hw.check_out.state), hw.check_out.offset * 180 / M_PI, hw.check_out.scale,
		hc_state_name(hw.check_dual.state), hw.check_dual.offset * 180 / M_PI);
	if (!have_orientation)
		fprintf(stderr, "warning: no IMU orientation in the log and no -o option, fusion did not run\n");
	fclose(fp);
	if (gnss_fp) {
		fprintf(stderr, "Larus: %d restarts, held back %lu times, heading held back %lu times%s\n",
			lg.trips, lg.holds, lg.heading_holds, lg.off ? ", off" : "");
		larus_nav_save();   // sensord_fusion saves after landing and at exit
		fclose(gnss_fp);
	}
	if (m3.have)
		fprintf(stderr, "3D magnetometer: %.2f %.4f %.4f %.4f / %.2f %.4f %.4f %.4f / %.2f %.4f %.4f %.4f, "
			"field %.1f uT, cockpit field left %.1f %.1f %.1f uT, offset %.1f deg\n",
			m3.p[0], m3.p[1], m3.p[2], m3.p[3], m3.p[4], m3.p[5], m3.p[6], m3.p[7], m3.p[8], m3.p[9],
			m3.p[10], m3.p[11], m3.field, hw.x[HW_BX], hw.x[HW_BY], hw.x[HW_BZ], hw.x[HW_DM] * 180 / M_PI);
	if (cal_out) {
		m3_store(&m3, &hw, &cal);
		if (cal.dirty)
			imu_cal_save(&cal, cal_out);
		else
			fprintf(stderr, "calibration: nothing new learned, %s not written\n", cal_out);
	}
	return 0;
}
