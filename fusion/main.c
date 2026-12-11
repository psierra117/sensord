/*  sensord - Sensor Interface for XCSoar Glide Computer - http://www.openvario.org/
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

#include "main.h"
#include "cmdline_parser.h"
#include "nmea.h"
#include "KalmanFilter1d.h"
#include "ds2482.h"
#include "humidity.h"
#include "ms5611.h"
#include "ams5915.h"
#include "ads1110.h"
#include "mpu9150.h"
#include "vario_fusion.h"
#include "heading_wind.h"
#include "imu_cal.h"
#include "imu_eeprom.h"
#include "xcsoar_link.h"
#include "usb_gnss.h"
#include "larus_nav.h"
#include "larus_guard.h"
#include "mag_ground.h"
#include "mag3d.h"
#include "plane.h"
#include "flight.h"
#include "configfile_parser.h"
#include "vario.h"
#include "AirDensity.h"
#include "24c16.h"
#include "wait.h"
#include "clock.h"
#include "log.h"

#include <stdio.h>
#include <stdbool.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <errno.h>
#include <signal.h>
#include <time.h>
#include <stdlib.h>
#include <limits.h>
#include <math.h>
#include <string.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <strings.h>
#include <sys/time.h>
#include <arpa/inet.h>
#include <syslog.h>

// Sensor objects
static t_ms5611 static_sensor;
static t_ms5611 tep_sensor;
static t_ams5915 dynamic_sensor;
static t_ads1110 voltage_sensor;
static t_ds2482 temp_sensor;
static t_mpu9150 imu_sensor;

// inertial vario fusion (config: vario_fusion)
static t_vario_fusion fusion;
static bool fusion_active = false;

// raw sensor data log (config: raw_log)
static FILE *fp_rawlog = NULL;
// messages next to the raw log (<raw log>.log): everything sensord_fusion
// writes to stderr, with time stamps, plus changes of the status
static FILE *fp_msglog = NULL;
static bool msglog_line_start = true;
static void msglog_gnss_time(double unix_time, const char *source);
static double msglog_clock_at = -1e9;  // monotonic s of the last GNSS time line
// own receiver next to the raw log (<raw log>.gnss.csv, as simulate.py
// --gnss10 writes it): fusion_replay -G replays our filters and Larus
static FILE *fp_rawgnss = NULL;

// heading and wind (config: gnss_input), LARUS output (config: larus_output)
static t_heading_wind heading_wind;
static t_mag3d mag3d;                     // 3D magnetometer calibration of our heading filter
static double mag3d_stored_t;             // heading filter time of the last store
static t_xcsoar_link larus_link, gnss_link;
static bool gnss_new = false;
static float gnss_vn, gnss_ve;
static unsigned long gnss_loops = ~0UL;   // loops since the last GNSS velocity
static int fusion_status_timer = 0;       // loops since the status was written
// own GNSS receiver (u-blox on USB): while in use it replaces the FLARM
// for XCSoar (position on the LARUS connection) and for the fusion
#define GNSS_USB_AUTO "/dev/gnss-ublox"
// receiver measurement before its message arrives (s), D-GNSS heading noise (rad)
#define USB_GNSS_LATENCY 0.05f
#define USB_GNSS_SIG_HDG (1.0f * (float)(M_PI / 180.0))
static t_gnss_usb usb_gnss;
static t_gnss_usb usb_gnss2;    // second receiver: moving base of a Dual-GNSS pair
static double gnss_now;                   // monotonic s, this loop
static double gnss_ignore_until;          // XCSoar NmeaOut still echoes our position

/* Single-/Dual-GNSS: the Larus navigator (larus_nav.h) for attitude, heading, wind
 * and the vario; our filters keep running beside it and take over when the
 * mode ends. Its vario is checked against the classic vario like ours. */
static t_larus_guard larus_guard;         // start, release and supervision
static bool larus_wait_logged;
static unsigned long larus_samples;
static t_larus_out larus_out;
static bool larus_seed_tried;
static char larus_store[PATH_MAX];
static float imu_f_last[3];               // last specific force, body frame
static float mag_body[3];                 // last magnetometer sample, body frame (uT)
static bool imu_f_have;
static bool larus_in_use(void);
static bool larus_nav_ready(void);
static bool nav_larus_used(void);
static void larus_supervise(float te_classic, float dt);

// settings from XCSoar ($PLARS,H on device A, Larus driver), < 0: not received
static float xcs_mc = -1.0f, xcs_ballast = -1.0f, xcs_bugs = -1.0f, xcs_qnh = -1.0f;
static float xcs_overload = 1.0f;   // mass with water / mass without
static bool xcs_overload_sent;      // OpenSoar: the host sends the overload
static float aoa_coeff_config;
// aircraft of XCSoar/OpenSoar (fusion_plane): mass, water, wing area
static t_plane plane;
// flying or on the ground (airspeed and GNSS ground speed, flight.h)
static t_flight flight;
#define MAIN_APP_FILE "/boot/config.uEnv"
static void xcsoar_setting(const char *line, void *ctx);

// outside air temperature and humidity (optional sensor): last reading,
// used for 10 s
#define OAT_KEEP_LOOPS 800
static float oat_c, humidity;
static unsigned oat_age = OAT_KEEP_LOOPS, humidity_age = OAT_KEEP_LOOPS;
static int vario_used(void);

// SIGHUP: re-read the vario source (vario_fusion classic|fusion|larus) from the config file
static volatile sig_atomic_t reload_requested = 0;
// SIGTERM (systemctl stop, shutdown): close the logs, then exit
static volatile sig_atomic_t terminate_requested = 0;
// SIGUSR1: start the six position accelerometer calibration,
// SIGUSR2: measure the mounting on the ground,
// SIGRTMIN+1: magnetometer ground calibration (sensord-fusion-imucal)
static volatile sig_atomic_t acc_cal_requested = 0, mount_ground_requested = 0, mag_cal_requested = 0;
static t_mag_ground mag_ground;
// last GNSS position (FLARM RMC or USB receiver): earth field model
static double pos_lat, pos_lon;
static bool pos_have;
// ground calibration given to our heading filter (with the earth field)
static bool mag_prior_set, mag_prior_earth;
#define IMU_CAL_STATUS "/run/sensord-fusion-imucal"
// why the fusion was restarted from here (NULL: by its own safety net)
static const char *fusion_restart_why;


// configuration object
static t_config config;

// Filter objects
static t_kalmanfilter1d vkf;

// pressures
static float p_static;
static float p_dynamic;

static t_io_mode io_mode;

/**
* @brief Signal handler if sensord will be interrupted
* @param sig_num
* @return
*
* Signal handler for catching STRG-C singal from command line
* Closes all open files handles like log files
* @date 17.04.2014 born
*
*/
/*
 * Last good gyro bias, next to the config file (<config>.gyro): sensord
 * restarted in flight cannot calibrate in a turn, and a calibration in
 * a slight steady turn must not replace a good value from the ground.
 */
#define BIAS_FILE_MAX_DIFF 2.0f     // deg/s, larger: calibration not trusted
#define BIAS_STILL_SPREAD 0.5f      // deg/s, below: standing still for sure

// IMU self calibration (Larus procedures), file <config>.cal
static t_imu_cal imu_cal;
static char imu_cal_name[PATH_MAX];
static bool imu_trusted_warned;

/* <config file without .conf><ext>, empty if no config file */
/* name of a file next to the config file, with the extension ext instead of
 * .conf; next to the target if the config is a link (on the OpenVario
 * /opt/conf/sensord.conf links to the data partition, which keeps it over a
 * system update) */
static void config_derived_name(char *name, size_t size, const char *ext)
{
	char *dot, real[PATH_MAX];

	name[0] = '\0';
	if (config_filename[0] == '\0')
		return;
	if (realpath(config_filename, real) != NULL)
		snprintf(name, size, "%s", real);
	else
		snprintf(name, size, "%s", config_filename);
	dot = strrchr(name, '.');
	if (dot != NULL && strcmp(dot, ".conf") == 0)
		*dot = '\0';
	strncat(name, ext, size - strlen(name) - 1);
}

/* attitude and wind to XCSoar: only with a calibrated accelerometer, an
 * uncalibrated MPU-9150 may show several degrees of tilt (imu_require_cal) */
static bool imu_trusted(void)
{
	return imu_cal.acc_valid || !config.imu_require_cal;
}

/* our attitude may go out: aligned, agreed with the classic vario, and
 * a calibrated accelerometer */
static bool ours_attitude_ready(void)
{
	return fusion_active && fusion.kf_init && fusion.released && imu_trusted();
}

/* the heading and wind filter needs a GNSS source: the FLARM via XCSoar
 * (gnss_input) or the own receiver (gnss_usb) */
static bool heading_wind_on(void)
{
	return config.gnss_port > 0 || usb_gnss.device[0] != '\0';
}

static void imu_cal_save_if_new(void)
{
	static int timer = 0;

	// at most every 10 s
	if (!imu_cal.dirty || imu_cal_name[0] == '\0' || ++timer < 800)
		return;
	timer = 0;
	if (imu_cal_save(&imu_cal, imu_cal_name) == 0)
		fprintf(stderr, "IMU calibration: saved to %s\n", imu_cal_name);
}

static void gyro_bias_file(int cal_ok)
{
	char name[PATH_MAX];
	float stored[3];
	int have = 0, k;
	float diff = 0.0f;
	FILE *fp;

	config_derived_name(name, sizeof(name), ".gyro");
	if (name[0] == '\0')
		return;

	fp = fopen(name, "r");
	if (fp != NULL) {
		have = fscanf(fp, "%f %f %f", &stored[0], &stored[1], &stored[2]) == 3;
		fclose(fp);
		for (k = 0; have && k < 3; k++)
			if (!isfinite(stored[k]) || fabsf(stored[k]) > 30.0f)
				have = 0;
	}

	if (!cal_ok) {
		if (have) {
			mpu9150_set_gyro_bias(&imu_sensor, stored);
			fprintf(stderr, "MPU9150: using the last good gyro bias %.3f %.3f %.3f deg/s from %s\n",
				stored[0], stored[1], stored[2], name);
		}
		return;
	}

	for (k = 0; have && k < 3; k++)
		diff = fmaxf(diff, fabsf(imu_sensor.gyro_bias[k] - stored[k]));

	if (have && diff > BIAS_FILE_MAX_DIFF && imu_sensor.cal_spread > BIAS_STILL_SPREAD) {
		// probably a slow steady turn: keep the stored value
		mpu9150_set_gyro_bias(&imu_sensor, stored);
		fprintf(stderr, "MPU9150: calibration differs %.1f deg/s from the last good gyro bias, using %s\n",
			diff, name);
		return;
	}

	if (!have || diff > 0.1f) {
		fp = fopen(name, "w");
		if (fp != NULL) {
			fprintf(fp, "%.4f %.4f %.4f\n", imu_sensor.gyro_bias[0], imu_sensor.gyro_bias[1],
				imu_sensor.gyro_bias[2]);
			fclose(fp);
		}
	}
}

static void sighupHandler(int sig_num)
{
	(void)sig_num;
	reload_requested = 1;
}

static void sigtermHandler(int sig_num)
{
	(void)sig_num;
	terminate_requested = 1;
}

static void sigusrHandler(int sig_num)
{
	if (sig_num == SIGUSR1)
		acc_cal_requested = 1;
	else if (sig_num == SIGUSR2)
		mount_ground_requested = 1;
	else
		mag_cal_requested = 1;
}

/*
 * Switch the vario and the source of attitude, heading and wind sent to
 * XCSoar without a restart (no new calibration, no gap in flight): only
 * "vario_fusion classic|fusion|larus" and "nav_source fusion|larus" are
 * taken from the file. Called from the measurement loop, not from the
 * signal handler.
 */
static void reload_vario_source(void)
{
	FILE *fp;
	char line[256], key[20], mode[8];
	int source = VARIO_CLASSIC, nav = NAV_FUSION;

	reload_requested = 0;
	// write the status in the next loop (vario switched from XCSoar)
	fusion_status_timer = 79;
	fp = fopen(config_filename, "r");
	if (fp == NULL) {
		fprintf(stderr, "Reload: cannot open %s\n", config_filename);
		return;
	}
	while (fgets(line, sizeof(line), fp) != NULL) {
		if (line[0] == '#' || sscanf(line, "%19s %7s", key, mode) != 2)
			continue;
		if (strcmp(key, "vario_fusion") == 0)
			source = vario_source_parse(mode);
		else if (strcmp(key, "nav_source") == 0)
			nav = strcmp(mode, "larus") == 0 ? NAV_LARUS : NAV_FUSION;
	}
	fclose(fp);

	if (source != VARIO_CLASSIC && !fusion_active) {
		fprintf(stderr, "Reload: vario fusion is not running (needs restart), vario stays Classic\n");
		source = VARIO_CLASSIC;
	}
	if (source != config.vario_source)
		fprintf(stderr, "Reload: vario selected: %s\n", vario_source_name(source));
	config.vario_source = source;
	if (nav != config.nav_source)
		fprintf(stderr, "Reload: attitude, heading and wind selected: %s\n",
			nav == NAV_LARUS ? "Larus" : "Fusion");
	config.nav_source = nav;
}

static void sigintHandler(int sig_num)
{
	(void)sig_num;

	signal(SIGINT, sigintHandler);

	// if meas_mode = record -> close fp now
	if (fp_datalog != NULL)
		fclose(fp_datalog);

	// if sensordata from file
	if (fp_sensordata != NULL)
		fclose(fp_sensordata);

	if (fp_rawlog != NULL)
		fclose(fp_rawlog);
	if (fp_rawgnss != NULL)
		fclose(fp_rawgnss);

	fprintf(stderr, "Exiting ...\n");

	exit(0);
}


/* pressure altitude (m) in the standard atmosphere */
static float pressure_altitude(float p_pa)
{
	return 44330.77f * (1.0f - powf(p_pa / 101325.0f, 0.190263f));
}

/*
 * Air density (kg/m^3): from the outside air temperature if a sensor is
 * there, else measured by the Larus navigator (GNSS altitude against
 * pressure), else estimated with the standard temperature lapse.
 * kind: 'M' measured, 'E' estimated ($PLARD)
 */
static float air_density(char *kind)
{
	if (oat_age < OAT_KEEP_LOOPS) {
		*kind = 'M';
		return p_static / (287.05f * (oat_c + 273.15f));
	}
	if (larus_in_use() && larus_out.air_density > 0.3f && larus_out.air_density < 1.5f) {
		*kind = 'M';
		return larus_out.air_density;
	}
	*kind = 'E';
	return p_static / (287.05f * (288.15f - 0.0065f * pressure_altitude(p_static)));
}

/*
 * Vario XCSoar gets: the one the pilot selected (vario_fusion
 * classic|fusion|larus, switched in flight from the quick menu), so that
 * flight tests show which is closest to the real climb:
 *   Classic: pressures only, as the classic sensord
 *   Fusion:  IMU and pressures, our fusion (attitude aided by the own
 *            receiver), once it is released
 *   Larus:   GNSS/INS vario of the Larus navigator (own receiver), while
 *            it is in use
 * A selected vario that is not ready yet falls back to Classic, never to
 * the other one: what XCSoar shows is either the selected vario or the
 * classic one (the status says which).
 */
static int vario_used(void)
{
	if (config.vario_source == VARIO_FUSION && fusion_active && fusion.kf_init && fusion.released)
		return VARIO_FUSION;
	if (config.vario_source == VARIO_LARUS && larus_in_use())
		return VARIO_LARUS;
	return VARIO_CLASSIC;
}

/* $PLARW from a wind vector (m/s, the direction the air moves to) */
static void larus_wind_sentence(char *s, float wn, float we)
{
	float dir = atan2f(-we, -wn) * 57.29578f;

	if (dir < 0.0f)
		dir += 360.0f;
	Compose_PLARW(s, dir, sqrtf(wn * wn + we * we) * 3.6f);
}

/*
 * Output to XCSoar device A (driver Larus), called every loop (80 Hz):
 * vario, pressure altitude, TAS and load factor at 20 Hz ($PLARV),
 * attitude and heading at 10 Hz ($PLARA), wind, voltage, temperature and
 * density at 1 Hz ($PLARW, $PLARB, $PLARD). The position of the own GNSS
 * receiver is sent where it arrives (usb_gnss_step). What is not known is
 * left out, so XCSoar takes it from another device or does without.
 */
static void larus_output(void)
{
	static int nmea_counter = 1;
	static float vario_avg;
	static float g_load = -1.0f;
	char s[128];

	// outside air temperature: the handler marks a new reading for one loop
	if (temp_sensor.temp_valid) {
		oat_c = temp_sensor.temperature;
		oat_age = 0;
	} else if (oat_age < OAT_KEEP_LOOPS)
		oat_age++;
	if (temp_sensor.humidity_valid) {
		humidity = temp_sensor.humidity;
		humidity_age = 0;
	} else if (humidity_age < OAT_KEEP_LOOPS)
		humidity_age++;
	fusion.t_air = oat_age < OAT_KEEP_LOOPS ? oat_c + 273.15f : 0.0f;

	if (larus_link.connected && fusion_active && fusion.kf_init && !imu_trusted() && !imu_trusted_warned) {
		imu_trusted_warned = true;
		fprintf(stderr, "Device A: accelerometer not calibrated, attitude and wind not sent "
			"(lay the device on each of its six sides, or imu_require_cal off)\n");
	}

	// the Larus heading is checked against the GNSS vectors like ours
	hw_set_ext_heading(&heading_wind, larus_nav_ready() ? larus_out.heading : NAN);

	/*
	 * Attitude, heading and wind: our filters, with the own receiver aided
	 * by it (usb_gnss_step); in the simulator they were better than the
	 * Larus navigator with one and with two antennas (tools/sim/README.md,
	 * "Best algorithm per quantity"). For comparison in flight the pilot
	 * may select the Larus navigator (nav_source larus); while it is not
	 * ready ours go out. Nothing switches without the pilot: with ours
	 * selected and not ready, nothing goes out. Both wait for a release:
	 * after an alignment in flight the attitude may be off by several
	 * degrees at first. Heading and wind only while that heading agrees
	 * with the GNSS vectors (heading_check.h).
	 */
	if (larus_link.connected && nav_larus_used()) {
		bool hbad = hw_ext_heading_bad(&heading_wind);

		if (nmea_counter % 8 == 0) {
			Compose_PLARA(s, larus_out.roll * 57.29578f, larus_out.pitch * 57.29578f, !hbad,
				      larus_out.heading * 57.29578f);
			link_send(&larus_link, s);
		}
		if (!hbad && nmea_counter % 80 == 0 && larus_out.airborne) {
			larus_wind_sentence(s, larus_out.wind_avg_n, larus_out.wind_avg_e);
			link_send(&larus_link, s);
		}
	} else if (larus_link.connected && ours_attitude_ready()) {
		bool hbad = hw_heading_bad(&heading_wind);

		if (nmea_counter % 8 == 0) {
			Compose_PLARA(s, fusion.roll * 57.29578f, fusion.pitch * 57.29578f,
				      !hbad && heading_wind.heading_valid, heading_wind.heading * 57.29578f);
			link_send(&larus_link, s);
		}
		if (!hbad && nmea_counter % 80 == 0 && heading_wind.wind_valid) {
			float dir, speed;
			hw_wind_from(&heading_wind, &dir, &speed);
			Compose_PLARW(s, dir, speed);
			link_send(&larus_link, s);
		}
	}

	if (nmea_counter % 80 == 0) {
		char kind;
		float rho = air_density(&kind);

		if (voltage_sensor.present || oat_age < OAT_KEEP_LOOPS) {
			Compose_PLARB(s, voltage_sensor.present ? voltage_sensor.voltage_converted : 0.0f,
				      oat_age < OAT_KEEP_LOOPS, oat_c, humidity_age < OAT_KEEP_LOOPS, humidity);
			link_send(&larus_link, s);
		}
		Compose_PLARD(s, rho, kind);
		link_send(&larus_link, s);
	}

	if ((nmea_counter++) % 4 == 0) {
		// classic vario: stage 3, and the reference the others are checked against
		float vario = ComputeVario(vkf.x_abs_, vkf.x_vel_);
		float average, tas = -1.0f, q = p_dynamic * 100.0f;
		char kind;
		int used;

		if (fusion_active && vf_supervise(&fusion, vario, 0.05f))
			fusion_restart_why = "lasting difference to the classic vario";
		larus_supervise(vario, 0.05f);

		used = vario_used();
		if (used == VARIO_FUSION)
			vario = fusion.te_vario;
		else if (used == VARIO_LARUS)
			vario = larus_out.vario;
		// average over about 30 s (Larus: its own)
		vario_avg += 0.05f / 30.0f * (vario - vario_avg);
		average = used == VARIO_LARUS ? larus_out.vario_average : vario_avg;

		if (imu_sensor.present) {
			float acc[3], gyro[3];

			// always drain the accumulators
			if (mpu9150_take_mean(&imu_sensor, acc, gyro) > 0 && imu_sensor.aligned)
				g_load = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]) / 9.80665f;
			else if (!imu_sensor.aligned)
				g_load = -1.0f;
		}
		if (dynamic_sensor.valid)
			tas = q > 0.0f ? sqrtf(2.0f * q / air_density(&kind)) * 3.6f : 0.0f;
		Compose_PLARV(s, tep_sensor.valid == 1, vario, average,
			      pressure_altitude(p_static), tas, g_load);
		link_send(&larus_link, s);
	}
}

/**
* @brief One step of the inertial vario fusion
*
* Called once per measurement loop after the IMU FIFO was read: IMU
* prediction, then the pressure that was read in this loop (static on odd
* loops, TEK on even loops) and the dynamic pressure.
*/
/*
 * Sensorboard orientation: assembly orientation (standard OpenVario or
 * imu_orientation) turned by the rotation of the device in the panel, which
 * is detected from gravity after the startup calibration.
 */
static void setup_imu_rotation(void)
{
	switch (imu_sensor.rotation_setting) {
	case IMU_ROTATION_OFF:
		mpu9150_set_rotation(&imu_sensor, 0, "off");
		break;
	case IMU_ROTATION_AUTO:
		mpu9150_set_rotation(&imu_sensor, 0, "pending");
		imu_sensor.aligned = false;
		break;
	default:
		mpu9150_set_rotation(&imu_sensor, imu_sensor.rotation_setting, "config");
		break;
	}
}

/*
 * Magnetometer ground calibration (mag_ground.h) as the start value of our
 * heading filter: with a position also the earth field from the model,
 * then the magnetometer gives the heading from the start.
 */
static void mag_prior_apply(void)
{
	float decl = 0, incl = 0;
	bool earth;
	int prior;

	earth = pos_have && larus_earth_field(pos_lat, pos_lon, &decl, &incl);
	if (mag_prior_set && (mag_prior_earth || !earth))
		return;
	// only before the first magnetometer sample is used
	if (heading_wind.mag_init && mag_prior_set)
		return;
	prior = m3_prior(&mag3d, &heading_wind, &imu_cal, earth, decl, incl);
	if (prior == M3_PRIOR_NONE)
		return;
	mag_prior_set = true;
	mag_prior_earth = earth;
	fprintf(stderr, "Magnetometer: %s used%s\n",
		prior == M3_PRIOR_FLIGHT ? (mag3d.have ? "model and 3D calibration learned in an earlier flight" :
					    "model learned in an earlier flight") : "ground calibration",
		earth ? ", earth field from the model" : "");
}

/*
 * Keep the magnetometer model of our heading filter for the next flight:
 * every 5 minutes while it is good, and at once after a new 3D calibration
 * (the device may be switched off soon after the landing).
 */
static void mag_model_store(void)
{
	bool now = mag3d.changed;

	if (!now && heading_wind.t - mag3d_stored_t < 300.0)
		return;
	if (m3_store(&mag3d, &heading_wind, &imu_cal)) {
		mag3d_stored_t = heading_wind.t;
		mag3d.changed = false;
		if (now)
			fprintf(stderr, "Magnetometer: %s\n", mag3d.msg);
	}
}

/* position from the FLARM or the own receiver */
static void gnss_position(double lat, double lon)
{
	float decl, incl;

	if (fabs(lat) > 90.0 || fabs(lon) > 180.0 || (lat == 0.0 && lon == 0.0))
		return;
	pos_lat = lat;
	pos_lon = lon;
	pos_have = true;
	// direction of the earth field for our heading filter
	if (larus_earth_field(lat, lon, &decl, &incl))
		hw_set_earth_model(&heading_wind, decl, incl);
	if (mag_ground.state == MG_MEASURING && !isfinite(mag_ground.incl) &&
	    larus_earth_field(lat, lon, &decl, &incl))
		mg_set_inclination(&mag_ground, incl);
}

/* magnetometer ground calibration: one magnetometer sample */
static void mag_ground_sample(const float m[3])
{
	char d[200];

	if (mag_ground.state != MG_MEASURING)
		return;
	if (mg_mag(&mag_ground, m) == MG_MEASURING)
		return;
	mg_describe(&mag_ground, d, sizeof(d));
	fprintf(stderr, "%s\n", d);
	snprintf(imu_cal.msg, sizeof(imu_cal.msg), "%s", d);
	if (mag_ground.state != MG_DONE)
		return;
	imu_cal_set_mag(&imu_cal, mag_ground.bias, mag_ground.bias_vertical,
			mag_ground.bias_vertical ? mag_ground.field : mag_ground.field_h);
	// our heading filter starts its magnetometer model again from it; it
	// replaces what was learned in flight (imu_cal_set_mag)
	mag_prior_set = false;
	heading_wind.mag_init = false;
	mag3d.have = false;
	m3_init(&mag3d);
	mag3d.enabled = config.mag_3d && imu_sensor.mag_enabled;
	mag_prior_apply();
}

static void gnss_line(const char *line, void *ctx)
{
	float vn, ve;

	(void)ctx;
	/* while the USB GNSS is in use XCSoar forwards our own position back (NmeaOut
	 * sends what every other device sends): only the FLARM counts, and
	 * only when the USB receiver is not used */
	if (usb_gnss.active || gnss_now < gnss_ignore_until)
		return;
	if (Parse_RMC(line, &vn, &ve)) {
		double lat, lon, t;
		bool pos = Parse_RMC_position(line, &lat, &lon);
		bool time = Parse_RMC_time(line, &t);
		if (pos)
			gnss_position(lat, lon);
		// start values for the own receiver (aiding)
		if (time)
			msglog_gnss_time(t, "FLARM RMC");
		if (usb_gnss.device[0]) {
			gnss_usb_hint(&usb_gnss, gnss_now, time, t, pos, lat, lon);
			gnss_usb_hint(&usb_gnss2, gnss_now, time, t, pos, lat, lon);
		}
		gnss_vn = vn;
		gnss_ve = ve;
		gnss_new = true;
		gnss_loops = 0;
		flight_gnss(&flight, vn, ve);
		// start value of the latency: the FLARM one (USB: usb_gnss_step)
		heading_wind.gnss_latency = config.gnss_latency > 0.0f ? config.gnss_latency : 0.3f;
		if (fusion_active && fusion.kf_init)
			hw_update_gnss(&heading_wind, vn, ve);
	}
}

/*
 * Settings XCSoar sends to device A (Larus driver, $PLARS,H): at the start
 * and when they change. The water ballast scales the angle of attack model
 * (needs fusion_mass and fusion_ballast_max); MacCready, bugs and QNH are
 * only shown in the status.
 */
/* mass without water and water at 100 %: sensord.conf wins over the plane */
static float glider_mass(void)
{
	return config.glider_mass > 0.0f ? config.glider_mass : plane.valid ? plane.mass : 0.0f;
}

static float ballast_max(void)
{
	return config.glider_mass > 0.0f ? config.ballast_max : plane.valid ? plane.ballast_max : 0.0f;
}

/* angle of attack model from the masses and the ballast fraction */
static void apply_ballast(void)
{
	float base = aoa_coeff_config;

	if (!config.aoa_coeff_set && plane.valid)
		base = plane_aoa_coeff(&plane);
	if (!xcs_overload_sent && xcs_ballast >= 0.0f)
		xcs_overload = glider_mass() > 0.0f ? 1.0f + xcs_ballast * ballast_max() / glider_mass() : 1.0f;
	fusion.aoa_coeff = base * xcs_overload;
}

/*
 * Aircraft from the XCSoar/OpenSoar profile: at the start and every 10 s
 * on the ground (a new plane chosen in XCSoar); in flight it stays.
 */
/*
 * Data directory of the application the OpenVario starts
 * (main_app=xcsoar|OpenSoar in /boot/config.uEnv): there the profile with
 * the plane is looked for, and "raw_log auto" writes there. Not known:
 * both, the most recently changed profile counts (raw log: XCSoarData).
 * Without this a profile of the other application, changed later, would be
 * taken.
 */
static const char *const *app_data_dirs(void)
{
	static const char *const xcsoar[] = { "/home/root/data/XCSoarData", NULL };
	static const char *const opensoar[] = { "/home/root/data/OpenSoarData", NULL };
	static const char *const both[] = { "/home/root/data/XCSoarData", "/home/root/data/OpenSoarData", NULL };
	const char *const *dirs = both;
	char line[160];
	FILE *f = fopen(MAIN_APP_FILE, "r");

	if (f == NULL)
		return both;
	while (fgets(line, sizeof(line), f) != NULL) {
		const char *v = line + strspn(line, " \t");

		if (strncmp(v, "main_app=", 9) != 0)
			continue;
		v += 9;
		if (*v == '"' || *v == '\'')
			v++;
		if (strncasecmp(v, "opensoar", 8) == 0)
			dirs = opensoar;
		else if (strncasecmp(v, "xcsoar", 6) == 0)
			dirs = xcsoar;
	}
	fclose(f);
	return dirs;
}

static void plane_step(bool on_ground)
{
	static unsigned timer;
	char d[200];
	bool changed;

	if (strcmp(config.plane, "off") == 0 || timer++ % 800 != 0)
		return;
	if (!on_ground && plane.valid)
		return;
	if (strcmp(config.plane, "auto") == 0) {
		changed = plane_load(&plane, app_data_dirs());
	} else {
		t_plane n;
		plane_read(&n, config.plane, NULL);
		changed = n.file_mtime != plane.file_mtime || n.valid != plane.valid;
		plane = n;
	}
	if (!changed)
		return;
	plane_describe(&plane, d, sizeof(d));
	fprintf(stderr, "%s%s\n", d, plane.valid && config.glider_mass > 0.0f ?
		" (fusion_mass in sensord.conf wins)" : "");
	if (plane.profile[0] != '\0')
		fprintf(stderr, "Plane: profile %s%s%s\n", plane.profile, plane.file[0] ? ", plane file " : "",
			plane.file);
	if (plane.valid && plane.polar_v[0] > 0.0f)
		fprintf(stderr, "Plane: polar %.0f km/h %.2f m/s, %.0f km/h %.2f m/s, %.0f km/h %.2f m/s "
			"at %.0f kg (not used by the filters yet)\n",
			plane.polar_v[0], plane.polar_w[0], plane.polar_v[1], plane.polar_w[1],
			plane.polar_v[2], plane.polar_w[2], plane.polar_ref_mass);
	apply_ballast();
}

static void xcsoar_setting(const char *line, void *ctx)
{
	char key[8];
	float value;
	int decimals;

	(void)ctx;
	if (!Parse_PLARS(line, key, sizeof(key), &value, &decimals))
		return;
	if (strcmp(key, "MC") == 0)
		xcs_mc = value;
	else if (strcmp(key, "BUGS") == 0)
		xcs_bugs = value;
	else if (strcmp(key, "QNH") == 0)
		xcs_qnh = value;
	else if (strcmp(key, "BAL") == 0) {
		/*
		 * XCSoar: water ballast as fraction 0..1 ("%0.3f"), converted
		 * with fusion_mass and fusion_ballast_max; OpenSoar 7.46 the same.
		 * OpenSoar 7.44: the overload itself, 1.00..1.60 ("%0.2f"); 1.00
		 * is told apart from a full tank by the number of decimals.
		 */
		bool overload_sent = value > 1.0005f || (value >= 1.0f && decimals == 2);
		float overload = 1.0f;

		if (overload_sent) {
			if (value > 2.0f)
				return;
			overload = value;
		} else if (value >= 0.0f && value <= 1.0f) {
			if (glider_mass() > 0.0f)
				overload = 1.0f + value * ballast_max() / glider_mass();
		} else {
			return;
		}
		if (fabsf(value - xcs_ballast) > 0.001f || overload_sent != xcs_overload_sent) {
			if (overload_sent)
				fprintf(stderr, "Host: overload %.2f\n", overload);
			else
				fprintf(stderr, "Host: water ballast %.0f %%, overload %.3f%s\n", value * 100.0f,
					overload, glider_mass() > 0.0f ? "" : " (no plane, fusion_mass not set)");
		}
		xcs_ballast = value;
		xcs_overload_sent = overload_sent;
		xcs_overload = overload;
		apply_ballast();
	}
}

/*
 * Own GNSS receiver: while the USB GNSS is in use its position goes to XCSoar as a
 * LARUS sends it ($GPRMC, $GPGGA on the LARUS connection, which comes
 * before the FLARM in the XCSoar device list), and the fusion uses it.
 * Leaving the mode sends "no fix" once, so XCSoar takes the FLARM at once
 * instead of keeping the last position for 10 s.
 */
// what our filters know, for the start and the checks of Larus
static void larus_ours(t_lg_ours *o)
{
	o->airborne = flight.flying;
	o->aligned = fusion_active && fusion.kf_init;
	o->released = o->aligned && fusion.released;
	o->straight = o->aligned && fusion.flight_state == VF_STRAIGHT;
	o->roll = fusion.roll;
	o->pitch = fusion.pitch;
	o->heading_valid = heading_wind.heading_valid;
	o->heading = heading_wind.heading;
}

// the USB GNSS no longer in use
static void larus_stop(void)
{
	bool was = larus_guard.running;

	lg_stop(&larus_guard);
	larus_wait_logged = false;
	if (!was)
		return;
	larus_nav_save();
	fprintf(stderr, "Larus navigator: stopped (USB GNSS no longer in use), our filters take over\n");
}

// receiver data of this message for Larus: the D-GNSS heading only if fresh
// and if it agrees with the GNSS vectors (heading_check.h)
static void larus_gnss(void)
{
	t_gnss_relpos r = usb_gnss.relpos;
	t_lg_ours o;
	int mode;
	static const char *how[] = { "", "on the ground, as the Larus firmware",
				     "in flight, from the attitude of our fusion",
				     "in straight flight, as the Larus firmware" };

	if (gnss_now - r.time > 0.5 || heading_wind.check_dual.state == HC_BAD)
		r.valid = false;
	if (larus_guard.running) {
		larus_nav_gnss(&usb_gnss.fix, &r);
		return;
	}
	// start: the IMU has to run (attitude from acceleration and magnetometer)
	if (!config.larus_nav || !imu_f_have || static_sensor.p < 10000.0f)
		return;
	larus_ours(&o);
	mode = lg_start_mode(&larus_guard, &o, r.valid);
	if (mode == LG_WAIT) {
		if (!larus_wait_logged && !larus_guard.off) {
			larus_wait_logged = true;
			fprintf(stderr, "Larus navigator: in flight, waiting for steady straight flight "
				"or the release of our fusion\n");
		}
		return;
	}
	if (mode == LG_START_OURS)
		larus_nav_start_from(&usb_gnss.fix, &r, fusion.roll, fusion.pitch,
				     r.valid ? r.heading * (float)(M_PI / 180.0) : heading_wind.heading,
				     static_sensor.p);
	else
		larus_nav_start(&usb_gnss.fix, &r, imu_f_last, mag_body, static_sensor.p);
	lg_started(&larus_guard, mode);
	larus_wait_logged = false;
	fprintf(stderr, "Larus navigator: started %s%s\n", how[mode],
		r.valid ? ", heading from two antennas" : "");
}

/* larus_guard.h: Larus is used only after its vario agreed with the
 * classic vario and its attitude with our fusion for 5 s; a lasting
 * difference restarts it, after 3 times it is off until the USB GNSS is
 * in use again (our filters take over) */
static void larus_supervise(float te_classic, float dt)
{
	t_lg_ours o;
	bool was = larus_guard.released;
	int rc;

	larus_ours(&o);
	rc = lg_check(&larus_guard, &larus_out, te_classic, &o, dt);
	if (!was && larus_guard.released)
		fprintf(stderr, "Larus navigator: agrees with the classic vario and our attitude, released\n");
	if (rc == 1)
		fprintf(stderr, "Larus navigator: %s, restarted (%d of %d)\n", larus_guard.why,
			larus_guard.trips, LG_MAX_TRIPS);
	else if (rc == 2)
		fprintf(stderr, "Larus navigator: %s, off until the USB GNSS is in use again\n",
			larus_guard.why);
}

// the Larus vario may go to XCSoar (if selected): released and, with one
// antenna, its heading agrees with ours
static bool larus_in_use(void)
{
	return lg_in_use(&larus_guard) && imu_trusted();
}

// Larus attitude, heading and wind may go to XCSoar if selected
// (nav_source larus): released (vario and attitude agree); its heading is
// checked against the GNSS vectors like ours, not against ours, so that
// both can be compared in flight
static bool larus_nav_ready(void)
{
	return config.larus_nav && larus_guard.running && larus_guard.released && imu_trusted();
}

static bool nav_larus_used(void)
{
	return config.nav_source == NAV_LARUS && larus_nav_ready();
}

// every IMU read: the samples at 100 Hz, every 10th sample the 10 Hz step
static void larus_imu(const float f[3], const float w[3], int n)
{
	int k;

	memcpy(imu_f_last, f, sizeof(imu_f_last));
	imu_f_have = true;
	if (!larus_guard.running)
		return;
	// no Larus calibration yet: start from our magnetometer model once it is good
	if (!larus_seed_tried && m3_seed_larus(&mag3d, &heading_wind, &imu_cal))
		larus_seed_tried = true;
	for (k = 0; k < n; k++) {
		// dynamic_sensor.p is in hPa
		larus_nav_100hz(f, w, mag_body, static_sensor.p,
				dynamic_sensor.p > 0.0f ? dynamic_sensor.p * 100.0f : 0.0f);
		if (++larus_samples % 10 == 0) {
			if (larus_nav_10hz(&usb_gnss.fix, static_sensor.p))
				fprintf(stderr, "Larus navigator: landing detected\n");
			larus_nav_output(&larus_out);
		}
	}
}

static void usb_gnss_step(void)
{
	char s[128];

	gnss_usb_poll(&usb_gnss, gnss_now);
	gnss_usb_poll(&usb_gnss2, gnss_now);
	gnss_usb_pair(&usb_gnss, &usb_gnss2, gnss_now);
	if (usb_gnss.changed && !usb_gnss.active) {
		gnss_compose_rmc(s, &usb_gnss.fix, false);
		link_send(&larus_link, s);
		gnss_compose_gga(s, &usb_gnss.fix, false);
		link_send(&larus_link, s);
		gnss_ignore_until = gnss_now + 3.0;
		larus_stop();
	}
	if (!usb_gnss.fix_new)
		return;
	usb_gnss.fix_new = false;
	if (!usb_gnss.active)
		return;
	larus_gnss();
	gnss_position(usb_gnss.fix.lat, usb_gnss.fix.lon);
	if (fp_msglog != NULL) {
		const t_gnss_fix *x = &usb_gnss.fix;
		struct tm tm = { .tm_year = x->year - 1900, .tm_mon = x->month - 1, .tm_mday = x->day,
				 .tm_hour = x->hour, .tm_min = x->min, .tm_sec = (int)x->sec };
		msglog_gnss_time((double)timegm(&tm) + (x->sec - (int)x->sec), "USB GNSS");
	}
	if (fp_rawgnss != NULL) {
		const t_gnss_fix *x = &usb_gnss.fix;
		fprintf(fp_rawgnss, "%.6f,%.8f,%.8f,%.2f,%.2f,%.3f,%.3f,%.3f,%.2f,%.2f,%d,%d,", gnss_now,
			x->lat, x->lon, x->h_msl, x->h_ell, x->vn, x->ve, x->vd, x->sacc, x->hacc,
			x->num_sv, x->fix_type);
		if (usb_gnss.relpos.valid && gnss_now - usb_gnss.relpos.time <= 0.5)
			fprintf(fp_rawgnss, "%.2f", usb_gnss.relpos.heading);
		fputc('\n', fp_rawgnss);
	}
	gnss_compose_rmc(s, &usb_gnss.fix, true);
	link_send(&larus_link, s);
	gnss_compose_gga(s, &usb_gnss.fix, true);
	link_send(&larus_link, s);

	/* our filters with the receiver at 10 Hz (tools/sim/README.md, "Best
	 * algorithm per quantity"): the attitude takes gravity from the
	 * velocity change (vf_update_gnss_velocity), the heading filter the
	 * heading of two antennas; both measured about 50 ms before arrival */
	if (fusion_active && fusion.kf_init && usb_gnss.fix.fix_ok) {
		if (heading_wind.heading_valid) {
			float v3[3] = { usb_gnss.fix.vn, usb_gnss.fix.ve, usb_gnss.fix.vd };
			vf_update_gnss_velocity(&fusion, v3, USB_GNSS_LATENCY, heading_wind.heading);
		}
		if (usb_gnss.relpos.valid && gnss_now - usb_gnss.relpos.time <= 0.5)
			hw_update_heading(&heading_wind, usb_gnss.relpos.heading * (float)(M_PI / 180.0),
					  USB_GNSS_LATENCY, USB_GNSS_SIG_HDG);
	}

	/* the velocity for heading and wind: the filter is tuned to 1 Hz
	 * (10 Hz made heading and wind worse in the simulator), so it gets
	 * one velocity per second as from the FLARM */
	{
		static int last_sec = -1;
		int sec = (int)usb_gnss.fix.sec;

		if (sec != last_sec) {
			last_sec = sec;
			gnss_vn = usb_gnss.fix.vn;
			gnss_ve = usb_gnss.fix.ve;
			gnss_new = true;
			gnss_loops = 0;
			flight_gnss(&flight, gnss_vn, gnss_ve);
			// start value of the latency (the FLARM one is about 0.3 s)
			heading_wind.gnss_latency = USB_GNSS_LATENCY;
			if (fusion_active && fusion.kf_init)
				hw_update_gnss(&heading_wind, gnss_vn, gnss_ve);
		}
	}
}

/*
 * Once per loop: magnetometer, GNSS and LARUS connections (non-blocking)
 */
static void heading_wind_step(void)
{
	if (imu_sensor.mag_present && mpu9150_mag_poll(&imu_sensor)) {
		float m[3];
		if (mpu9150_mag_body(&imu_sensor, m)) {
			memcpy(mag_body, m, sizeof(mag_body));
			mag_ground_sample(m);
			if (heading_wind_on() && fusion_active && fusion.kf_init) {
				float mc[3];
				m3_step(&mag3d, &heading_wind, m, mc);
				hw_update_mag(&heading_wind, mc);
				mag_model_store();
			}
		}
	}
	imu_cal_save_if_new();
	mag_prior_apply();

	gnss_new = false;
	{
		struct timespec ts;
		clock_gettime(CLOCK_MONOTONIC, &ts);
		gnss_now = ts.tv_sec + ts.tv_nsec * 1e-9;
	}
	usb_gnss_step();
	link_poll(&gnss_link);
	link_read_lines(&gnss_link, gnss_line, NULL);

	// device A: XCSoar sends its settings ($PLARS,H)
	link_poll(&larus_link);
	link_read_lines(&larus_link, xcsoar_setting, NULL);
}

/*
 * Accelerometer calibration (six positions on the ground): independent of
 * the fusion, which does not run with the device lying on its side
 */
/* names of the six positions (+X up .. -Z up of the sensor) as the
 * housing lies, for the status: from the assembly orientation (landscape) */
static void imu_side_names(const char *side[6])
{
	static const char *const body_up[6] = {
		"on the display (face down, use a soft cloth)", "on its back (display up)",
		"on its left edge", "on its right edge",
		"on its top edge (upside down)", "on its bottom edge (upright)",
	};
	int k, i;

	for (k = 0; k < 3; k++)
		for (i = 0; i < 3; i++)
			if (imu_sensor.base_index[i] == k) {
				int up = 2 * i + (imu_sensor.base_sign[i] > 0 ? 0 : 1);
				side[2 * k] = body_up[up];
				side[2 * k + 1] = body_up[up ^ 1];
			}
}

/* results of the calibration on the ground: use them now, align again */
static void imu_cal_use_now(void)
{
	if (!imu_cal_apply(&imu_cal))
		return;
	if (imu_cal.acc_valid) {
		fusion.g_ref = 9.80665f;
		imu_sensor.g_ref = 9.80665f;
	}
	imu_trusted_warned = false;
	if (fusion_active) {
		vf_restart(&fusion);
		fusion_restart_why = "aligning with the new IMU calibration";
	}
	fprintf(stderr, "IMU calibration: in use now\n");
	// six sides or ground measurement: into the sensorboard (on the ground,
	// about 25 ms; the IMU FIFO holds 1 s). Learned values only go to the file.
	if (imu_cal.board_dirty)
		imu_eeprom_write(&imu_cal);
	// store at once: the device may be switched off right after
	if (imu_cal_name[0] != '\0' && imu_cal_save(&imu_cal, imu_cal_name) == 0)
		fprintf(stderr, "IMU calibration: saved to %s\n", imu_cal_name);
}

/*
 * No IMU samples (I2C error, chip reset by a supply dip): without them the
 * fusion output would stay at its last value. Back to the classic vario
 * after 0.5 s, and a few attempts to set up the chip again.
 */
static int imu_idle_loops = 0;

static void imu_watchdog(void)
{
	if (imu_idle_loops < 1000000)
		imu_idle_loops++;
	if (imu_idle_loops == 40) {
		fprintf(stderr, "IMU: no data for 0.5 s (%lu bus errors)\n", imu_sensor.errors);
		if (fusion_active && (fusion.ahrs_init || fusion.kf_init)) {
			vf_restart(&fusion);
			fusion_restart_why = "no IMU data";
		}
	}
	// after 5 s, 30 s and 2 min (each attempt stops the loop for 0.1 s)
	if (imu_idle_loops == 400 || imu_idle_loops == 2400 || imu_idle_loops == 9600) {
		fprintf(stderr, "IMU: setting up the chip again\n");
		if (mpu9150_init(&imu_sensor) == 0)
			mpu9150_mag_init(&imu_sensor);
		// keep trying to read it in any case
		imu_sensor.present = true;
	}
}

/*
 * Short summary for XCSoar (sensord-fusion-xcsoar, Lua): what the fusion
 * uses and sends right now. Written once a second, replaced atomically.
 */
#define FUSION_STATUS "/run/sensord-fusion-status"

static void msglog_status_changes(void);

static void fusion_status_step(void)
{
	FILE *f;
	bool vario_sent, attitude_sent, nav_larus;
	const char *why = NULL;

	if (gnss_loops < ~0UL)
		gnss_loops++;
	if (++fusion_status_timer < 80)
		return;
	fusion_status_timer = 0;

	vario_sent = vario_used() != VARIO_CLASSIC;
	nav_larus = nav_larus_used();
	attitude_sent = larus_link.connected && (nav_larus || ours_attitude_ready());

	f = fopen(FUSION_STATUS ".tmp", "w");
	if (f == NULL)
		return;
	// on the ground (airspeed and GNSS ground speed): the quick menu takes
	// calibrations and the choice of the sensor daemon only then
	// (sensord-fusion-xcsoar)
	fprintf(f, "Flight: %s\n", flight_describe(&flight));
	// device A and the GNSS source
	fprintf(f, "XCSoar device A (Larus, port %d): %s\n", config.larus_port,
		larus_link.connected ? "connected" : "not connected");
	if (usb_gnss.active)
		fprintf(f, "GNSS source: %s\n", usb_gnss.relpos.valid ? "Dual-GNSS (USB)" : "Single-GNSS (USB)");
	else if (config.gnss_port > 0 && gnss_link.connected && gnss_loops < 400)
		fprintf(f, "GNSS source: FLARM-GNSS (via XCSoar port %d)\n", config.gnss_port);
	else
		fprintf(f, "GNSS source: none\n");
	// vario: what is selected and what XCSoar gets
	if (config.vario_source == VARIO_CLASSIC)
		fprintf(f, "Vario: Classic (selected)\n");
	else if (vario_sent)
		fprintf(f, "Vario: %s (selected)\n", vario_source_name(config.vario_source));
	else {
		if (config.vario_source == VARIO_LARUS)
			why = !config.larus_nav ? "larus_nav off" :
				!usb_gnss.active ? "no own GNSS receiver in use" :
				!imu_trusted() ? "accelerometer not calibrated" :
				"Larus not released yet, see Larus";
		else if (!imu_sensor.present || imu_idle_loops >= 40)
			why = "IMU without data";
		else if (!fusion_active)
			why = "fusion off";
		else if (fusion.sup_off)
			why = "differed from classic, until restart";
		else if (!fusion.kf_init)
			why = "waiting for steady flight";
		else
			why = "checking against classic";
		fprintf(f, "Vario: %s selected, sending Classic (%s)\n",
			vario_source_name(config.vario_source), why);
	}
	// IMU and its calibration
	if (!imu_sensor.present || imu_idle_loops >= 40)
		fprintf(f, "IMU: no data\n");
	else
		fprintf(f, "IMU: ok%s\n", imu_sensor.aligned ? "" : ", panel rotation not known yet");
	fprintf(f, "Accelerometer: %s\n", imu_cal.acc_valid ? "calibrated (6 sides)" : "not calibrated");
	fprintf(f, "Mounting: %s\n", !imu_cal.mount_valid ? "not measured (panel taken as level)" :
		"ground measurement");
	// aircraft (fusion_plane)
	if (strcmp(config.plane, "off") != 0 || config.glider_mass > 0.0f) {
		char d[200];
		if (config.glider_mass > 0.0f)
			snprintf(d, sizeof(d), "Plane: from sensord.conf, %.0f kg without water, water %.0f kg",
				 config.glider_mass, config.ballast_max);
		else
			plane_describe(&plane, d, sizeof(d));
		fprintf(f, "%s\n", d);
	}
	// settings from XCSoar ($PLARS)
	if (xcs_overload_sent)
		fprintf(f, "XCSoar: MC %.1f, overload %.2f, bugs %.0f %%, QNH %.1f\n", xcs_mc,
			xcs_overload, xcs_bugs, xcs_qnh);
	else if (xcs_ballast >= 0.0f || xcs_mc >= 0.0f)
		fprintf(f, "XCSoar: MC %.1f, ballast %.0f %%, bugs %.0f %%, QNH %.1f\n", xcs_mc,
			xcs_ballast * 100.0f, xcs_bugs, xcs_qnh);
	if (oat_age < OAT_KEEP_LOOPS)
		fprintf(f, "Outside air: %.1f C\n", oat_c);
	// attitude, heading, wind (LARUS output): which source is selected
	if (config.nav_source == NAV_LARUS)
		fprintf(f, "Nav source: %s\n", nav_larus ? "Larus (selected)" :
			!config.larus_nav ? "Larus selected, sending Fusion (larus_nav off)" :
			!usb_gnss.active ? "Larus selected, sending Fusion (no own GNSS receiver in use)" :
			"Larus selected, sending Fusion (Larus not released yet)");
	else
		fprintf(f, "Nav source: Fusion (selected)\n");
	if (attitude_sent)
		fprintf(f, "Attitude: sent%s\n", nav_larus ? " (Larus)" :
			usb_gnss.active && fusion.gnss_e_age < 0.5f ? " (IMU, aided by the own GNSS)" : "");
	else
		fprintf(f, "Attitude: not sent (%s)\n",
			!larus_link.connected ? "device A not connected" :
			!imu_trusted() ? "accelerometer not calibrated" :
			!(fusion_active && fusion.kf_init) ? "waiting for steady flight" :
			"checking against classic");
	// Single-/Dual-GNSS: Larus navigator
	if (usb_gnss.active || larus_guard.running) {
		const char *mag[] = { "not calibrated yet (circle both ways)", "from our model",
				      "stored calibration", "calibrated in this flight" };
		if (!config.larus_nav)
			fprintf(f, "Larus: off (larus_nav)\n");
		else if (larus_guard.off)
			fprintf(f, "Larus: off, differed 3 times (until the USB GNSS is in use again)\n");
		else if (!larus_guard.running && larus_wait_logged)
			fprintf(f, "Larus: waiting for straight flight or the release of our fusion\n");
		else if (!larus_guard.running)
			fprintf(f, "Larus: waiting for IMU data\n");
		else if (!larus_guard.released)
			fprintf(f, "Larus: running, checking against classic vario and our attitude%s\n",
				larus_guard.trips ? " (restarted)" : "");
		else if (!imu_trusted())
			fprintf(f, "Larus: running, not used (accelerometer not calibrated)\n");
		else
			fprintf(f, "Larus: released%s%s, heading %s, magnetometer %s\n",
				config.vario_source != VARIO_LARUS ? "" : larus_in_use() ? ", vario in use" :
				", vario held back: one antenna and its heading differs from ours",
				nav_larus ? ", attitude, heading and wind in use" : "",
				larus_out.heading_dgnss ? "two antennas (D-GNSS)" : "GNSS + magnetometer",
				mag[larus_out.mag_source]);
	}
	if (nav_larus && attitude_sent)
		fprintf(f, "Heading: %s\n", hw_ext_heading_bad(&heading_wind) ?
			"not sent (Larus heading deviates from the GNSS vectors)" :
			larus_out.heading_dgnss ? "Larus, two antennas" : "Larus, GNSS + magnetometer");
	else
		fprintf(f, "Heading: %s%s\n", !attitude_sent ? "not sent" :
			!heading_wind.heading_valid ? "not yet (needs GPS and airspeed)" :
			hw_heading_bad(&heading_wind) ? "not sent (deviates from the GNSS vectors)" :
			heading_wind.mag_state == HW_MAG_ON ? "GPS + IMU + magnetometer" : "GPS + IMU",
			attitude_sent && heading_wind.heading_valid && usb_gnss.active &&
			usb_gnss.relpos.valid ? " + two antennas" : "");
	// check of the headings against the GNSS vectors (needs circling)
	{
		const t_heading_check *c = &heading_wind.check_out;
		const t_heading_check *d = &heading_wind.check_dual;

		if (c->state == HC_UNKNOWN)
			fprintf(f, "Heading check (GNSS vectors): not yet (needs a circle)\n");
		else
			fprintf(f, "Heading check (GNSS vectors): %s, %.1f deg, %.0f s ago%s\n",
				c->state == HC_OK ? "agrees" : "deviates", c->offset * 57.29578f,
				heading_wind.t - c->t_observable,
				c->state == HC_BAD ? ", heading and wind not sent" : "");
		if (usb_gnss.active && usb_gnss.relpos.valid)
			fprintf(f, "Two antennas: %s\n", d->state == HC_UNKNOWN ? "not checked yet" :
				d->state == HC_OK ? "agree with the GNSS vectors" :
				"deviate from the GNSS vectors, not used");
	}
	if (heading_wind.use_mag) {
		static const char *const st[] = { "-", "learning", "in use", "off" };
		int ms = heading_wind.mag_state;
		fprintf(f, "Magnetometer: %s, 3D calibration %s%s%s\n",
			ms >= HW_MAG_NONE && ms <= HW_MAG_OFF ? st[ms - HW_MAG_NONE] : "?",
			!mag3d.enabled ? "off" : mag3d.have ? "in use" : "not yet (circles both ways)",
			mag3d.msg[0] ? ": " : "", mag3d.msg);
	}
	if (attitude_sent && nav_larus)
		fprintf(f, "Wind: %s\n", hw_ext_heading_bad(&heading_wind) ?
			"not sent (Larus heading deviates from the GNSS vectors)" :
			larus_out.airborne ? "Larus (average)" : "not sent (on ground)");
	else if (attitude_sent && hw_heading_bad(&heading_wind))
		fprintf(f, "Wind: not sent (heading deviates from the GNSS vectors)\n");
	else if (attitude_sent && heading_wind.wind_valid)
		fprintf(f, "Wind: sent\n");
	else
		fprintf(f, "Wind: not sent\n");
	// GPS: own receiver while the USB GNSS is in use, else the FLARM RMC XCSoar forwards
	if (usb_gnss.device[0]) {
		char d[128];
		gnss_usb_describe(&usb_gnss, gnss_now, d, sizeof(d));
		fprintf(f, "%s\n", d);
		if (usb_gnss2.state != GNSS_CLOSED) {
			gnss_usb_describe(&usb_gnss2, gnss_now, d, sizeof(d));
			fprintf(f, "Second %s\n", d);
		}
	}
	if (usb_gnss.active)
		fprintf(f, "GPS: own receiver to XCSoar on device A\n");
	else if (config.gnss_port <= 0)
		fprintf(f, "GPS: off (gnss_input)\n");
	else if (!gnss_link.connected)
		fprintf(f, "GPS: port %d not connected (XCSoar NMEA output)\n", config.gnss_port);
	else if (gnss_loops == ~0UL)
		fprintf(f, "GPS: port %d connected, no RMC yet\n", config.gnss_port);
	else
		fprintf(f, "GPS: FLARM RMC via XCSoar port %d, %.0f s ago\n", config.gnss_port,
			gnss_loops / 80.0);
	fclose(f);
	rename(FUSION_STATUS ".tmp", FUSION_STATUS);
	msglog_status_changes();
}

static void imu_cal_acc_step(void)
{
	static int status_timer = 0;
	bool ground = !flight.flying;
	float gs[3], dt = (float)imu_sensor.samples / MPU9150_SAMPLE_RATE_HZ;
	int k;

	if (acc_cal_requested) {
		acc_cal_requested = 0;
		imu_cal_start_acc(&imu_cal);
	}
	if (mount_ground_requested) {
		mount_ground_requested = 0;
		imu_cal_start_mount_ground(&imu_cal);
	}
	if (mag_cal_requested) {
		const char *why = !imu_sensor.mag_present ? "no magnetometer" :
				  !imu_sensor.aligned ? "panel rotation not known yet" :
				  !imu_cal.acc_valid ? "accelerometer not calibrated (six sides first)" :
				  !ground ? "not on the ground" : NULL;
		mag_cal_requested = 0;
		if (why) {
			mag_ground.state = MG_FAILED;
			mag_ground.why = why;
			snprintf(imu_cal.msg, sizeof(imu_cal.msg), "magnetometer ground calibration: not started (%s)", why);
			fprintf(stderr, "%s\n", imu_cal.msg);
		} else {
			float decl, incl;
			mg_start(&mag_ground);
			if (pos_have && larus_earth_field(pos_lat, pos_lon, &decl, &incl))
				mg_set_inclination(&mag_ground, incl);
			fprintf(stderr, "Magnetometer ground calibration started%s\n",
				pos_have ? "" : " (no GNSS position yet: vertical part learned in flight)");
		}
	}
	if (mag_ground.state == MG_MEASURING) {
		float f[3], w[3];
		if (mpu9150_last_body(&imu_sensor, f, w))
			mg_imu(&mag_ground, f, w, dt, ground);
	}
	for (k = 0; k < 3; k++)
		gs[k] = imu_sensor.gyro[k] - imu_sensor.gyro_bias[k];
	if (imu_cal_learn_acc(&imu_cal, imu_sensor.acc_raw, gs, dt, ground))
		imu_cal_use_now();

	if (imu_cal.gm_state == IMU_GM_MEASURING) {
		// calibrated specific force in the body frame, without the trim
		float a[3], f[3];
		for (k = 0; k < 3; k++)
			a[k] = imu_sensor.acc_raw[k];
		imu_cal_acc(&imu_cal, a);
		for (k = 0; k < 3; k++)
			f[k] = imu_sensor.axis_sign[k] * a[imu_sensor.axis_index[k]];
		if (!imu_sensor.aligned)
			imu_cal.gm_state = IMU_GM_FAILED;
		else if (imu_cal_learn_mount_ground(&imu_cal, imu_sensor.rotation, f, gs, dt, ground))
			imu_cal_use_now();
	}

	// status for sensord-fusion-imucal, twice a second
	if (++status_timer >= 40) {
		const char *side[6];
		status_timer = 0;
		imu_side_names(side);
		if (mag_ground.state == MG_MEASURING)
			mg_describe(&mag_ground, imu_cal.msg, sizeof(imu_cal.msg));
		imu_cal_write_status(&imu_cal, IMU_CAL_STATUS, side, ground, true);
	}
}

static void fusion_step(int static_updated, int reject)
{
	static bool was_init = false;
	static unsigned long restarts = 0;

	if (fusion.restarts != restarts) {
		restarts = fusion.restarts;
		fprintf(stderr, "Vario fusion: restarted, %s (classic vario until aligned and released)\n",
			fusion_restart_why ? fusion_restart_why : "implausible values");
		fusion_restart_why = NULL;
	}
	{
		static bool was_released = false, was_off = false;
		if (fusion.released != was_released) {
			was_released = fusion.released;
			if (was_released)
				fprintf(stderr, "Vario fusion: agrees with the classic vario, released\n");
		}
		if (fusion.sup_off && !was_off) {
			was_off = true;
			fprintf(stderr, "Vario fusion: differed from the classic vario %d times, "
				"classic vario until the next start\n", VF_SUP_MAX_TRIPS);
		}
	}
	if (fusion.kf_init != was_init) {
		was_init = fusion.kf_init;
		if (was_init)
			fprintf(stderr, "Vario fusion: aligned (waited %lu times for steady flight)\n", fusion.align_waits);
	}

	float f[3], w[3];
	int n = mpu9150_last_body(&imu_sensor, f, w);

	// dt = time covered by the FIFO samples, not the loop time
	if (n > 0) {
		float dt = (float)n / MPU9150_SAMPLE_RATE_HZ;

		vf_predict(&fusion, f, w, dt);
		larus_imu(f, w, n);

		// self calibration: 1 g reference at rest, mounting trim in
		// straight flight
		{
			bool ground = !flight.flying;
			float wc[3];
			int k;

			for (k = 0; k < 3; k++)
				wc[k] = w[k] - fusion.gyro_bias[k];
			if (ground && fusion.g_ref_time > 3.0f)
				imu_cal_learn_gref(&imu_cal, imu_sensor.rotation, fusion.g_ref);
			if (fusion.kf_init)
				imu_cal_learn_mount(&imu_cal, imu_sensor.rotation, fusion.airspeed_valid,
						    fusion.flight_state == VF_STRAIGHT, fusion.g_ref,
						    fusion.roll, fusion.pitch, f, wc, dt);
		}
		if (heading_wind_on() && fusion.kf_init) {
			float wc[3];
			int k;
			for (k = 0; k < 3; k++)
				wc[k] = w[k] - fusion.gyro_bias[k];
			hw_predict(&heading_wind, fusion.roll, fusion.pitch, fusion.alpha + fusion.x[5],
				   fusion.x[3], fusion.airspeed_valid, wc, dt);
		}
	}

	if (!reject) {
		if (static_updated)
			vf_update_static(&fusion, static_sensor.p);
		else
			vf_update_tek(&fusion, tep_sensor.p);
	}
	// dynamic_sensor.p is in hPa
	vf_update_dynamic(&fusion, dynamic_sensor.p * 100.0f);
}

/* free space of the raw log directory (MB), < 0: not known */
#define RAW_LOG_MIN_MB  300     // below: no raw log is started
#define RAW_LOG_STOP_MB 100     // below: a running raw log is stopped
static long raw_log_free_mb(void)
{
	struct statvfs v;

	if (statvfs(config.raw_log_dir, &v) != 0)
		return -1;
	return (long)((unsigned long long)v.f_bavail * v.f_frsize / (1024ULL * 1024ULL));
}

/**
* @brief Write one line of raw sensor data (config: raw_log)
*
* One line per measurement loop (12.5 ms). The two MS5611 are read
* alternately: odd loops update the static pressure, even loops the TEK
* pressure. The IMU values are the mean of the FIFO samples read in this
* loop, in the sensor frame and without gyro bias correction.
*/
static void write_raw_log(int meas_counter, int reject)
{
	static int lines = 0;
	struct timespec now;
	const t_mpu9150 *imu = &imu_sensor;

	clock_gettime(CLOCK_MONOTONIC, &now);
	fprintf(fp_rawlog, "%ld.%06ld,%d,%d,%.2f,%.2f,%.3f,%.5f,%.5f",
		(long)now.tv_sec, now.tv_nsec / 1000L,
		meas_counter & 1, reject,
		tep_sensor.p, static_sensor.p, dynamic_sensor.p * 100.0f,
		vkf.x_abs_, vkf.x_vel_);
	if (imu->samples > 0)
		fprintf(fp_rawlog, ",%d,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f",
			imu->samples, imu->acc_raw[0], imu->acc_raw[1], imu->acc_raw[2],
			imu->gyro[0], imu->gyro[1], imu->gyro[2]);
	else
		fprintf(fp_rawlog, ",0,,,,,,");
	if (fusion_active && fusion.kf_init)
		fprintf(fp_rawlog, ",%.4f,%.4f,%.3f,%.2f,%.2f,%.3f",
			fusion.te_vario, fusion.vz, fusion.airspeed_valid ? fusion.x[3] : 0.0,
			fusion.roll * 57.29578f, fusion.pitch * 57.29578f, fusion.x[5] * 57.29578f);
	else
		fprintf(fp_rawlog, ",,,,,,");
	if (imu->mag_new)
		fprintf(fp_rawlog, ",%.2f,%.2f,%.2f", imu->mag[0], imu->mag[1], imu->mag[2]);
	else
		fprintf(fp_rawlog, ",,,");
	if (gnss_new)
		fprintf(fp_rawlog, ",%.2f,%.2f", gnss_vn, gnss_ve);
	else
		fprintf(fp_rawlog, ",,");
	fprintf(fp_rawlog, ",%.3f", xcs_overload);
	if (heading_wind.init)
		fprintf(fp_rawlog, ",%.1f,%d,%.2f,%.2f,%d,%d\n", heading_wind.heading * 57.29578f,
			heading_wind.heading_valid, heading_wind.wind_n, heading_wind.wind_e,
			heading_wind.wind_valid, heading_wind.mag_state);
	else
		fprintf(fp_rawlog, ",,,,,,\n");

	// flush about once per second
	if (++lines >= 80) {
		static int seconds = 0;

		fflush(fp_rawlog);
		if (fp_rawgnss != NULL)
			fflush(fp_rawgnss);
		lines = 0;
		// once a minute: XCSoar needs the rest of the data partition
		if (++seconds >= 60) {
			long mb = raw_log_free_mb();

			seconds = 0;
			if (mb >= 0 && mb < RAW_LOG_STOP_MB) {
				fprintf(stderr, "Raw log: stopped, only %ld MB free in %s (delete old logs)\n",
					mb, config.raw_log_dir);
				fclose(fp_rawlog);
				fp_rawlog = NULL;
				if (fp_rawgnss != NULL)
					fclose(fp_rawgnss);
				fp_rawgnss = NULL;
			}
		}
	}
}

static double mono_now(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/* "<monotonic s> <system time UTC> " at the start of each line */
static void msglog_prefix(void)
{
	struct timespec rt;
	struct tm tm;
	char t[32];

	clock_gettime(CLOCK_REALTIME, &rt);
	gmtime_r(&rt.tv_sec, &tm);
	strftime(t, sizeof(t), "%H:%M:%S", &tm);
	fprintf(fp_msglog, "%.3f %s ", mono_now(), t);
}

/* stderr goes to the journal as before and into the .log file */
static ssize_t msglog_write(void *cookie, const char *buf, size_t size)
{
	size_t i, start = 0;

	(void)cookie;
	if (write(STDERR_FILENO, buf, size) < 0) {
		// journal not there: the file still gets it
	}
	if (fp_msglog == NULL)
		return (ssize_t)size;
	for (i = 0; i < size; i++) {
		if (msglog_line_start) {
			msglog_prefix();
			msglog_line_start = false;
		}
		if (buf[i] == '\n') {
			fwrite(buf + start, 1, i + 1 - start, fp_msglog);
			start = i + 1;
			msglog_line_start = true;
		}
	}
	if (start < size)
		fwrite(buf + start, 1, size - start, fp_msglog);
	fflush(fp_msglog);
	return (ssize_t)size;
}

/* a file copied into the .log (configuration, calibration) */
static void msglog_file(const char *title, const char *path)
{
	char line[256];
	FILE *f;

	if (fp_msglog == NULL || path[0] == '\0' || (f = fopen(path, "r")) == NULL)
		return;
	fprintf(fp_msglog, "# ---- %s (%s)\n", title, path);
	while (fgets(line, sizeof(line), f) != NULL) {
		if (line[0] == '#' || line[strspn(line, " \t\r\n")] == '\0')
			continue;       // comments of sensord.conf: not needed
		fputs("# ", fp_msglog);
		fputs(line, fp_msglog);
		if (line[strlen(line) - 1] != '\n')
			fputc('\n', fp_msglog);
	}
	fclose(f);
}

/*
 * GNSS time (UTC) against the monotonic clock of the raw log, at the first
 * time and then every 10 min: the system clock of the OpenVario may be
 * wrong (no RTC), the GNSS time is not
 */
static void msglog_gnss_time(double unix_time, const char *source)
{
	time_t sec;
	struct tm tm;
	char t[40];
	double now;

	if (fp_msglog == NULL || unix_time < 1.5e9)
		return;
	now = mono_now();
	if (now - msglog_clock_at < 600.0)
		return;
	msglog_clock_at = now;
	sec = (time_t)unix_time;
	gmtime_r(&sec, &tm);
	strftime(t, sizeof(t), "%Y-%m-%d %H:%M:%S", &tm);
	fprintf(stderr, "Clock: GNSS time %s.%02d UTC (%s) at monotonic %.3f s\n", t,
		(int)((unix_time - (double)sec) * 100.0), source, now);
}

/*
 * The lines of the status that tell what is used and sent: each change goes
 * into the .log, with the time (selection, release, fallback, GNSS source)
 */
static void msglog_status_changes(void)
{
	// take-off and landing ("Flight:"), what is used and sent, the state
	// of IMU and calibration. Of the heading check only the result: its
	// line also holds the offset and an age, which change all the time.
	static const char *const keys[] = { "Flight:", "GNSS source:", "Vario:", "Nav source:", "Attitude:",
					    "Heading:", "Wind:", "Larus:", "Magnetometer:",
					    "Heading check (GNSS vectors):", "Two antennas:",
					    "XCSoar device A", "IMU:", "Accelerometer:", "Mounting:" };
	static char last[sizeof(keys) / sizeof(keys[0])][160];
	char line[200];
	FILE *f;
	size_t k;

	if (fp_msglog == NULL || (f = fopen(FUSION_STATUS, "r")) == NULL)
		return;
	while (fgets(line, sizeof(line), f) != NULL) {
		line[strcspn(line, "\n")] = '\0';
		for (k = 0; k < sizeof(keys) / sizeof(keys[0]); k++) {
			size_t n = strlen(keys[k]);
			char what[sizeof(last[k])];

			if (strncmp(line, keys[k], n) != 0)
				continue;
			snprintf(what, sizeof(what), "%s", line + n);
			if (strncmp(keys[k], "Heading check", 13) == 0)
				what[strcspn(what, ",")] = '\0';
			if (strcmp(what, last[k]) != 0) {
				memcpy(last[k], what, sizeof(what));
				fprintf(stderr, "Status: %s\n", line);
			}
			break;
		}
	}
	fclose(f);
}

/* the directory of the logs, with its parents (as mkdir -p) */
static void make_dirs(const char *dir)
{
	char path[PATH_MAX];
	char *c;

	snprintf(path, sizeof(path), "%s", dir);
	for (c = path + 1; *c; c++)
		if (*c == '/') {
			*c = '\0';
			mkdir(path, 0755);
			*c = '/';
		}
	mkdir(path, 0755);
}

/*
 * Name of the logs of this run without extension:
 * <raw_log>/sensord-raw-<system time>[-n]. The OpenVario has no battery
 * clock: after each switch-on the system time may start at the same value,
 * so a name in use gets a number instead of replacing the earlier flight.
 */
static char log_base[PATH_MAX];

static bool log_base_name(void)
{
	char stamp[32], name[PATH_MAX + 16];
	static const char *const ext[] = { ".csv", ".log", ".gnss.csv" };
	time_t t = time(NULL);
	struct tm tm;
	long mb;
	int n;
	size_t e;

	if (config.raw_log_dir[0] == '\0')
		return false;
	make_dirs(config.raw_log_dir);
	mb = raw_log_free_mb();
	if (mb >= 0 && mb < RAW_LOG_MIN_MB) {
		fprintf(stderr, "Raw log: not started, only %ld MB free in %s (delete old logs)\n", mb,
			config.raw_log_dir);
		return false;
	}
	localtime_r(&t, &tm);
	strftime(stamp, sizeof(stamp), "%Y%m%d-%H%M%S", &tm);
	for (n = 1; n < 1000; n++) {
		bool used = false;

		if (n == 1)
			snprintf(log_base, sizeof(log_base), "%s/sensord-raw-%s", config.raw_log_dir, stamp);
		else
			snprintf(log_base, sizeof(log_base), "%s/sensord-raw-%s-%d", config.raw_log_dir, stamp, n);
		for (e = 0; e < sizeof(ext) / sizeof(ext[0]); e++) {
			snprintf(name, sizeof(name), "%s%s", log_base, ext[e]);
			if (access(name, F_OK) == 0)
				used = true;
		}
		if (!used)
			return true;
	}
	log_base[0] = '\0';
	return false;
}

/*
 * The message log, opened before the sensors are set up: what is found
 * and calibrated at the start is in it too (the journal of the OpenVario
 * is lost when it is switched off).
 */
static void open_msg_log(void)
{
	static const cookie_io_functions_t tee = { .write = msglog_write };
	char filename[PATH_MAX + 16];
	FILE *s;

	if (!log_base_name())
		return;
	snprintf(filename, sizeof(filename), "%s.log", log_base);
	fp_msglog = fopen(filename, "w");
	if (fp_msglog == NULL) {
		fprintf(stderr, "Cannot open message log %s: %s\n", filename, strerror(errno));
		return;
	}
	fprintf(fp_msglog, "# sensord_fusion messages, version %s; columns: monotonic s (as in the\n"
		"# raw log), system time UTC (may be wrong before GNSS time), message.\n"
		"# \"Clock:\" lines give the GNSS time (UTC) at a monotonic time,\n"
		"# \"Status:\" lines each change of what is used and sent.\n", VERSION_GIT);
	msglog_file("configuration", config_filename);
	s = fopencookie(NULL, "w", tee);
	if (s != NULL) {
		setvbuf(s, NULL, _IOLBF, 0);
		stderr = s;
	}
}

static void open_raw_log(void)
{
	char filename[PATH_MAX + 16];

	if (log_base[0] == '\0')
		return;
	if (fp_msglog != NULL) {
		char aid[PATH_MAX];

		// as in use now (the sensorboard may have replaced the file)
		msglog_file("IMU calibration", imu_cal_name);
		config_derived_name(aid, sizeof(aid), ".gnss");
		msglog_file("GNSS aiding (two antennas: dualflip)", aid);
		fflush(fp_msglog);
	}
	snprintf(filename, sizeof(filename), "%s.gnss.csv", log_base);
	fp_rawgnss = fopen(filename, "w");
	if (fp_rawgnss != NULL) {
		setvbuf(fp_rawgnss, NULL, _IOFBF, 16384);
		fprintf(fp_rawgnss, "t_mono_s,lat,lon,h_msl,h_ell,vn,ve,vd,sacc,hacc,num_sv,fix,dgnss_heading\n");
	}
	snprintf(filename, sizeof(filename), "%s.csv", log_base);

	fp_rawlog = fopen(filename, "w");
	if (fp_rawlog == NULL) {
		fprintf(stderr, "Cannot open raw log %s: %s\n", filename, strerror(errno));
		return;
	}
	setvbuf(fp_rawlog, NULL, _IOFBF, 65536);

	fprintf(fp_rawlog, "# sensord raw log, version %s\n", VERSION_GIT);
	{
		struct timespec rt;
		clock_gettime(CLOCK_REALTIME, &rt);
		fprintf(fp_rawlog, "# clock: monotonic %.3f s = system time %ld (Unix, may be wrong "
			"before GNSS time; GNSS time in the .log file)\n", mono_now(), (long)rt.tv_sec);
	}
	fprintf(fp_rawlog, "# imu calibration (%s): accelerometer %s, mounting trim %s; "
		"acc columns are uncalibrated, replay with fusion_replay -c\n",
		imu_cal_name, imu_cal.acc_valid ? "yes" : "no", imu_cal.mount_valid ? "yes" : "no");
	fprintf(fp_rawlog, "# imu: %s, gyro bias [deg/s] %.4f %.4f %.4f, orientation %s",
		imu_sensor.present ? "MPU9150" : "none",
		imu_sensor.gyro_bias[0], imu_sensor.gyro_bias[1], imu_sensor.gyro_bias[2],
		imu_sensor.aligned ? "" : "not set\n");
	if (imu_sensor.aligned) {
		int k;
		for (k = 0; k < 3; k++)
			fprintf(fp_rawlog, "%c%c ", imu_sensor.axis_sign[k] > 0 ? '+' : '-',
				'x' + imu_sensor.axis_index[k]);
		fprintf(fp_rawlog, "(assembly %s %c%c %c%c %c%c, rotation %d from %s)\n",
			imu_sensor.base_from_config ? "config" : "standard",
			imu_sensor.base_sign[0] > 0 ? '+' : '-', 'x' + imu_sensor.base_index[0],
			imu_sensor.base_sign[1] > 0 ? '+' : '-', 'x' + imu_sensor.base_index[1],
			imu_sensor.base_sign[2] > 0 ? '+' : '-', 'x' + imu_sensor.base_index[2],
			imu_sensor.rotation, imu_sensor.rotation_source);
	}
	fprintf(fp_rawlog, "t_mono_s,static_updated,reject,p_tek_pa,p_static_pa,p_dyn_pa,kf_p_hpa,kf_dp_hpa_s,"
		"imu_n,ax_ms2,ay_ms2,az_ms2,gx_dps,gy_dps,gz_dps,"
		"fus_te,fus_vz,fus_tas,fus_roll_deg,fus_pitch_deg,fus_aoa_offset_deg,"
		"mx_ut,my_ut,mz_ut,gnss_vn,gnss_ve,overload,"
		"hw_heading_deg,hw_heading_valid,hw_wind_n,hw_wind_e,hw_wind_valid,hw_mag_state\n");
	fprintf(stderr, "Writing raw sensor log to %s\n", filename);
}

/**
* @brief Timming routine for pressure measurement
* @param
* @return
*
* Timing handler to coordinate pressure measurement
* @date 17.04.2014 born
*
* The MS5611 has been shown to have multiple different error modes.  The most common is that it is sensitive to timing jitter.  For reasons that are unknown, whenever the
* MS5611 is sampled it appears to bias an internal node in the sampler.  As a result, the output for any given steady state conversion frequency there will be a fixed offset.
* Generally speaking, as long as the offset is fixed this isn't a big deal.  However, if there is a significant variation in timing, the the offset is no longer fixed and it
* will induce what appears to be a delta function that decays off as if going through a 1st order LPF.  This offset can be seen in both temperature and pressure readings
* and will be on both sensors.  The offset error is ratiometric between temperature and pressure, and as such if timing jitter is detected the pressure measurement handler
* can determine how much change there has been between the filtered temperature value and the present temperature value and then put that into a quadratic function to add
* a compensating value for pressure.  Since pressure on 1 and temperature on 2 are simultaneously measured (and vice versa) the temperature reading on one sensor is used to
* compensate the pressure reading on the other.
*
* Rarely, other glitches have been seen where the temperature and/or pressure reading on one sensor just drops a substantial amount.  As such, any reading that is more than 100,000
* away from the previous reading is rejected.
*/
static void pressure_measurement_handler(void)
{
	static int meas_counter = 1, glitch = 0;
	int reject = 0;
	static struct timespec kalman_prev;


	// Initialize timers if first time through.
	if (meas_counter==1) clock_gettime(CLOCK_MONOTONIC, &kalman_prev);

	// read ADS1110
	if (voltage_sensor.present && (meas_counter%4==0))
	{
		ads1110_measure(&voltage_sensor);
		ads1110_calculate(&voltage_sensor);
	}

	if (!io_mode.sensordata_from_file)
	{
		static int glitchstart = 0, deltaxmax = 0, shutoff = 0;

		// read AMS5915
		ams5915_measure(&dynamic_sensor);

		// if early, wait

		// if more than 2ms late, increase the glitch counter

		if ((sensor_wait(12500))>2000) { glitchstart=8; glitch+=8; }
		if (meas_counter&1) {
			// read pressure sensors
			int deltax;

			ms5611_read_temp(&tep_sensor,glitch);
			ms5611_read_pressure(&static_sensor);
			ms5611_start_pressure(&tep_sensor);
			sensor_wait_mark();
			ms5611_start_temp(&static_sensor);
			if (abs((int)static_sensor.D1l-(int) static_sensor.D1)>100e3)  reject=1;
			if (!glitch)
				if (tep_sensor.D2l>tep_sensor.D2+300) { glitchstart=8; glitch=8; }
			if (glitchstart) {
				if (glitch>glitchstart)
					deltax=abs((int) tep_sensor.D2l-(int)tep_sensor.D2);
				else
					deltax=abs((int)tep_sensor.D2f-(int)tep_sensor.D2);
				if (deltax>deltaxmax) deltaxmax=deltax;
				if ((--glitchstart)==0) {
					if (deltaxmax>15)
						glitch += ((int) round(log((double)(deltaxmax)*config.timing_log)*config.timing_mult))+config.timing_off;
					deltaxmax=0;
				}
			}

			// if there was a glitch, compensate for the glitch
			if (glitch) {
				double correction,cor2;

				if (--glitch>350) glitch=350;
				if ((++shutoff)>399) {
					shutoff=glitch=0;
					tep_sensor.D2f=tep_sensor.D2;
					static_sensor.D2f=static_sensor.D2;
				}
				// compensate for the glitch
				deltax = (int) tep_sensor.D2f-(int) tep_sensor.D2;
				if (!glitchstart)
					if (abs(deltax)<15) glitch=0;
				correction = deltax*deltax*static_sensor.comp2+deltax*static_sensor.comp1+static_sensor.comp0;
				cor2=static_sensor.p*1e-5;
				correction *= (cor2*cor2*static_sensor.Pcomp2+cor2*static_sensor.Pcomp1+static_sensor.Pcomp0);
				static_sensor.D1+=(int) round(correction);
			} else {
				static_sensor.D1f=(static_sensor.D1f*7+static_sensor.D1)/8;
				shutoff=0;
			}
			ms5611_calculate_pressure(&static_sensor);
		} else {
			// read pressure sensors
			int deltax;

			ms5611_read_pressure(&tep_sensor);
			ms5611_read_temp(&static_sensor,glitch);
			ms5611_start_temp(&tep_sensor);
			sensor_wait_mark();
			ms5611_start_pressure(&static_sensor);
			if (abs((int) tep_sensor.D1l-(int) tep_sensor.D1)>100e3) reject=1;
			if (!glitch)
				if (static_sensor.D2l>static_sensor.D2+300) { glitchstart=8; glitch=8; }
			if (glitchstart) {
				if (glitch>glitchstart)
					deltax=abs((int) static_sensor.D2l-(int)static_sensor.D2);
				else
					deltax=abs((int)static_sensor.D2f-(int) static_sensor.D2);
				if (deltax>deltaxmax) deltaxmax=deltax;
				if ((--glitchstart)==0) {
					if (deltaxmax>15)
						glitch += ((int) round(log((double)(deltaxmax)*config.timing_log)*config.timing_mult))+config.timing_off;
					deltaxmax=0;
				}
			}

			// if there was a glitch, compensate for the glitch
			if (glitch)
			{
				double correction,cor2;

				if (--glitch>350) glitch=350;
				// compensate for the glitch
				deltax = (int) static_sensor.D2f-(int) static_sensor.D2;
				if (!glitchstart)
					if (abs(deltax)<15) glitch=0;
				correction = deltax*deltax*tep_sensor.comp2+deltax*tep_sensor.comp1+tep_sensor.comp0;
				cor2=tep_sensor.p*1e-5;
				correction *= (cor2*cor2*tep_sensor.Pcomp2+cor2*tep_sensor.Pcomp1+tep_sensor.Pcomp0);
				tep_sensor.D1+=(int) round(correction);
			} else {
				tep_sensor.D1f = (tep_sensor.D1f*7+tep_sensor.D1)/8;
				shutoff=0;
			}
			ms5611_calculate_pressure(&tep_sensor);
		}
		ams5915_calculate(&dynamic_sensor);
		flight_step(&flight, 1.0f / 80.0f, dynamic_sensor.p * 100.0f);

		// drain the IMU FIFO (after the MS5611 conversions were started,
		// so the extra bus traffic does not shift their timing)
		if (imu_sensor.present) {
			if (mpu9150_read_fifo(&imu_sensor) > 0) {
				imu_idle_loops = 0;
				imu_cal_acc_step();
			} else {
				imu_watchdog();
			}
		}

		if (fusion_active)
			fusion_step(meas_counter & 1, reject);
		heading_wind_step();
		fusion_status_step();
		plane_step(!flight.flying);
	} else {

		// read from sensor data from file if desired
		if (fscanf(fp_sensordata, "%f,%f,%f", &tep_sensor.p, &static_sensor.p, &dynamic_sensor.p) == EOF)
		{
			fprintf(stderr, "End of File reached\n");
			fprintf(stderr, "Exiting ...\n");
			exit(EXIT_SUCCESS);
		}
	}
	// filtering
	//
	// of dynamic pressure
	p_dynamic = (15*p_dynamic + dynamic_sensor.p) / 16;
	//fprintf(stderr, "Pdyn: %f\n",p_dynamic*100);
	// mask speeds < 10km/h
	if (p_dynamic < 0.04)
	{
		p_dynamic = 0.0;
	}

	if (reject==0) {
		if (meas_counter&1) {
			// of static pressure
			p_static = (7*p_static + static_sensor.p) / 8;
		} else {
			// check tep_pressure input value for validity
			if ((tep_sensor.p/100 < 100) || (tep_sensor.p/100 > 1200))
			{
				// tep pressure out of range
				tep_sensor.valid = 0;
			} else {
				// of tep pressure
				struct timespec kalman_cur;

				tep_sensor.valid=1;
				clock_gettime(CLOCK_MONOTONIC, &kalman_cur);
				KalmanFiler1d_update(&vkf, tep_sensor.p/100, 0.25, timespec_delta_s(&kalman_cur, &kalman_prev));
				kalman_prev=kalman_cur;
			}
			if (io_mode.sensordata_to_file) {
				if (tj)
					fprintf(fp_datalog, "%.4f %.4f %f %u %u %u %u %u %u %u %u %d\n",tep_sensor.p,static_sensor.p,dynamic_sensor.p,static_sensor.D1,static_sensor.D1f,tep_sensor.D1,tep_sensor.D1f,static_sensor.D2,static_sensor.D2f,tep_sensor.D2,tep_sensor.D2f,glitch);
				else fprintf(fp_datalog, "%.4f,%.4f,%.4f\n",tep_sensor.p,static_sensor.p,dynamic_sensor.p);
			}
		}
	}
	if (fp_rawlog != NULL)
		write_raw_log(meas_counter, reject);

	meas_counter++;
}

static void temperature_measurement_handler(void)
{
	static int done = 0, temp_counter = 0, rollover=0;

	temp_sensor.temp_valid=temp_sensor.humidity_valid=0;
	if (temp_sensor.temp_present|temp_sensor.humidity_present) {
		switch (temp_sensor.sensor_type) {
			case DS18B20 :
				if (temp_sensor.temp_present) {
					if (temp_counter==0) {
						if (OWReset(&temp_sensor)==1) { // Reset
							if (OWWriteByte(&temp_sensor,0xCC)==1) { // Skip ROM
								OWWriteByte(&temp_sensor,0x44); // Initiate Conversion
							}
						}
						temp_counter=1;
						done=0;
					} else {
						if (!done) {
							if (OWReadByte(&temp_sensor)>0) {
								if (OWReset(&temp_sensor)==1) {  // Reset
									if (OWWriteByte(&temp_sensor,0xCC)==1) { // Skip ROM
										if (OWWriteByte(&temp_sensor,0xBE)==1) { //Read Scratchpad
											OWReadTemperature(&temp_sensor); // Convert output to temperature
											done = temp_sensor.temp_valid+1;
										}
									}
								}
							}
						}
						if (++temp_counter>=temp_sensor.rollover) {
							if (done) temp_counter=0;
								else if (temp_counter>temp_sensor.maxrollover) temp_counter=0;
						} else if (done==1) temp_counter=0;
					}
				}
				break;
			case AM2321 :
				if (++temp_counter>=temp_sensor.rollover) {
					if (!am2321_read(&temp_sensor)) done=temp_sensor.temp_valid+1;
					temp_counter=0;
				}
				break;
			case HTU21D :
				if (temp_counter==0) {
					if ((temp_sensor.humidity_present) && (rollover)) {
						si7021_read_humidity(&temp_sensor);
						fprintf(stderr, "Humidity: %f\n",temp_sensor.humidity);
					}
					if (temp_sensor.temp_present) si7021_start_temp(&temp_sensor);
					if (temp_sensor.temp_valid) temp_sensor.compensate=1; else temp_sensor.compensate=0;
				}
				if (temp_counter==temp_sensor.rollover/2) {
					if (temp_sensor.temp_present) {
						si7021_read_temp(&temp_sensor);
						fprintf(stderr, "Temperature: %f\n",temp_sensor.temperature);
					}
					if (temp_sensor.humidity_present) si7021_start_humidity(&temp_sensor);
				}
				if (++temp_counter>=temp_sensor.rollover) {
					temp_counter=0;
					rollover=1;
				}
				break;
			case HTU31D : case SI7021 : case SHT4X : case SHT85 :
				if (temp_counter==0) {
					if (rollover) si7021_read_humidity(&temp_sensor);
					si7021_start_humidity(&temp_sensor);
				}
				if (++temp_counter>=temp_sensor.rollover) {
					temp_counter=0;
					rollover=1;
				}
				break;

		}
	}
}

/*
 * Main loop. It does not depend on a connection to XCSoar (the classic
 * sensord measures only while XCSoar is connected on port 4353): device A
 * is connected and reconnected in the loop (heading_wind_step).
 */
/* SIGTERM: keep what was learned, close the logs */
static void terminate(void)
{
	fprintf(stderr, "Terminating (SIGTERM)\n");
	if (larus_guard.running)
		larus_nav_save();
	if (heading_wind_on() && fusion_active && fusion.kf_init)
		m3_store(&mag3d, &heading_wind, &imu_cal);
	if (imu_cal.dirty && imu_cal_name[0] != '\0')
		imu_cal_save(&imu_cal, imu_cal_name);
	if (fp_rawlog != NULL)
		fclose(fp_rawlog);
	if (fp_rawgnss != NULL)
		fclose(fp_rawgnss);
	if (fp_msglog != NULL) {
		FILE *f = fp_msglog;

		fflush(stderr);
		fp_msglog = NULL;
		fclose(f);
	}
	sync();
	exit(EXIT_SUCCESS);
}

static void measurement_loop(void)
{
	int j = 0;

	tep_sensor.D2f=tep_sensor.D2;
	static_sensor.D2f=static_sensor.D2;

	while (1)
	{
		if (tj)
			if ((++j)%1023==100) sensor_wait(250e3);
		pressure_measurement_handler();
		temperature_measurement_handler();
		larus_output();
		if (reload_requested)
			reload_vario_source();
		if (terminate_requested)
			terminate();
	}
}

int main (int argc, char **argv) {

	// local variables
	int i = 0;
	int result;

	t_24c16 eeprom;
	t_eeprom_data data;

	// for daemonizing
	pid_t pid;
	pid_t sid;

	io_mode.sensordata_from_file = false;
	io_mode.sensordata_to_file = false;

	// signals and action handlers
	struct sigaction sigact;

	// initialize variables
	static_sensor.offset = 0.0;
	static_sensor.linearity = 1.0;
	static_sensor.comp2 = -0.0000004875;
	static_sensor.comp1 = -0.2670286916;
	static_sensor.comp0 = -18.7077108239;
	static_sensor.address = 0x76;
	static_sensor.bus = 1;

	dynamic_sensor.offset = 0.0;
	dynamic_sensor.linearity = 1.0;

	tep_sensor.offset = 0.0;
	tep_sensor.linearity = 1.0;
	tep_sensor.comp2 = -0.0000015538;
	tep_sensor.comp1 = -0.2489404356;
	tep_sensor.comp0 = -27.3219042156;
	tep_sensor.Pcomp2 = static_sensor.Pcomp2 = -0.0000004638;
	tep_sensor.Pcomp1 = static_sensor.Pcomp1 =  0.9514328801;
	tep_sensor.Pcomp0 = static_sensor.Pcomp0 =  0.1658634996;
	tep_sensor.address = 0x77;
	tep_sensor.bus = 1;

	config.timing_log        = 0.066666666666666666666;
	config.timing_mult       = 50;
	config.timing_off        = 12;
	config.output_POV_E      = config.output_POV_P_Q = config.output_POV_T = config.output_POV_H = 0;
	config.xcsoar_port = 4353;
	config.larus_port = 8880;
	strcpy(config.gnss_usb, "auto");
	strcpy(config.plane, "auto");
	config.larus_nav = 1;
	config.mag_3d = 1;
	config.imu_autocal = 1;
	config.imu_require_cal = 1;

	vf_init(&fusion);
	imu_sensor.fd = -1;
	imu_sensor.address = MPU9150_DEFAULT_ADDRESS;
	imu_sensor.bus = 1;

	temp_sensor.rollover = temp_sensor.maxrollover = temp_sensor.databits = temp_sensor.sensor_type = temp_sensor.compensate = 0;

	//parse command line arguments
	cmdline_parser(argc, argv, &io_mode);
	if (g_imu_eeprom_erase)
		exit(imu_eeprom_erase() == 0 ? EXIT_SUCCESS : EXIT_FAILURE);

	// get config file options
	mpu9150_defaults(&imu_sensor);
	if (fp_config != NULL) {
		cfgfile_parser(fp_config, &static_sensor, &tep_sensor, &dynamic_sensor, &voltage_sensor, &temp_sensor, &imu_sensor, &fusion, &config);
		fclose(fp_config);
	}
	// raw_log auto: where the data export of the application in use finds it
	if (strcmp(config.raw_log_dir, "auto") == 0)
		snprintf(config.raw_log_dir, sizeof(config.raw_log_dir), "%s/sensord-logs", app_data_dirs()[0]);
	setup_imu_rotation();
	flight_init(&flight);
	hw_init(&heading_wind);
	if (config.gnss_latency > 0.0f)
		heading_wind.gnss_latency = config.gnss_latency;
	heading_wind.use_mag = imu_sensor.mag_enabled;
	m3_init(&mag3d);
	mag3d.enabled = config.mag_3d && imu_sensor.mag_enabled;
	if (config.larus_port <= 0) {
		fprintf(stderr, "larus_output 0: device A is the only output, using port 8880\n");
		config.larus_port = 8880;
	}
	link_init(&larus_link, "Device A (Larus)", config.larus_port);
	link_init(&gnss_link, "GNSS input", config.gnss_port);
	gnss_usb_init(&usb_gnss, strcmp(config.gnss_usb, "off") == 0 ? "" :
		      strcmp(config.gnss_usb, "auto") == 0 ? GNSS_USB_AUTO : config.gnss_usb);
	// a second receiver (moving base of two ZED-F9P) only with gnss_usb auto
	gnss_usb_pair_init(&usb_gnss, &usb_gnss2, strcmp(config.gnss_usb, "auto") == 0);
	// almanac, UTC parameters and last position of the receiver (aiding)
	if (usb_gnss.device[0]) {
		char aid[PATH_MAX];
		config_derived_name(aid, sizeof(aid), ".gnss");
		gnss_usb_set_aid_file(&usb_gnss, aid);
		gnss_usb_set_aid_file(&usb_gnss2, aid);
	}
	// Larus magnetometer calibration next to sensord.conf (data partition)
	config_derived_name(larus_store, sizeof(larus_store), ".larus");
	if (usb_gnss.device[0] && config.larus_nav)
		larus_nav_init(larus_store);
	aoa_coeff_config = fusion.aoa_coeff;

	// SIGHUP switches the vario source (sensord-vario-mode, XCSoar menu)
	sigact.sa_handler = sighupHandler;
	sigemptyset(&sigact.sa_mask);
	sigact.sa_flags = SA_RESTART;
	sigaction(SIGHUP, &sigact, NULL);
	sigact.sa_handler = sigusrHandler;
	sigaction(SIGUSR1, &sigact, NULL);
	sigaction(SIGUSR2, &sigact, NULL);
	sigaction(SIGRTMIN + 1, &sigact, NULL);
	sigact.sa_handler = sigtermHandler;
	sigaction(SIGTERM, &sigact, NULL);

	// check if we are a daemon or stay in foreground
	if (g_foreground)
	{
		// stay in foreground
		// install signal handler for CTRL-C
		sigact.sa_handler = sigintHandler;
		sigemptyset (&sigact.sa_mask);
		sigact.sa_flags = 0;
		sigaction(SIGINT, &sigact, NULL);
	}
	else
	{
		// implement handler for kill command
		fprintf(stderr, "Daemonizing ...\n");
		pid = fork();

		// something went wrong when forking
		if (pid < 0)
		{
			exit(EXIT_FAILURE);
		}

		// we are the parent
		if (pid > 0)
		{
			exit(EXIT_SUCCESS);
		}

		// set umask to zero
		umask(0);

		/* Try to create our own process group */
		sid = setsid();
		if (sid < 0)
		{
			syslog(LOG_ERR, "Could not create process group\n");
			exit(EXIT_FAILURE);
		}

		// close the standard file descriptors
		int null_fd = open("/dev/null", O_RDONLY);
		if (null_fd >= 0) {
			dup2(null_fd, STDIN_FILENO);
			close(null_fd);
		}

		//open file for log output
		int log_fd = open("sensord.log", O_CREAT|O_WRONLY|O_TRUNC,
				  0666);
		if (log_fd >= 0) {
			dup2(log_fd, STDOUT_FILENO);
			dup2(log_fd, STDERR_FILENO);
			close(log_fd);
		}
	}

	setbuf(stdout, NULL);
	setbuf(stderr, NULL);

	// ignore SIGPIPE
	signal(SIGPIPE, SIG_IGN);

	// messages from here on also into the .log next to the raw log
	open_msg_log();

	// get config from EEPROM
	// open eeprom object
	result = eeprom_open(&eeprom, 0x50);
	if (result != 0)
	{
		fprintf(stderr, "No EEPROM found !!\n");
	}
	else
	{
		if (eeprom_read_data(&eeprom, &data) == 0)
		{
			fprintf(stderr, "Using EEPROM calibration values ...\n");
			dynamic_sensor.offset = data.zero_offset;
		}
		else
		{
			fprintf(stderr, "EEPROM Checksum wrong !!\n");
		}
	}

	close(eeprom.fd);

	// print runtime config
	print_runtime_config();

	if (!io_mode.sensordata_from_file)
	{
		// we need hardware sensors for running !!
		// open sensor for static pressure
		if (ms5611_open(&static_sensor) != 0)
		{
			fprintf(stderr, "Open static sensor failed !!\n");
			return 1;
		}

		//initialize static pressure sensor
		ms5611_reset(&static_sensor);
		usleep(10000);
		ms5611_init(&static_sensor);
		static_sensor.secordcomp = g_secordcomp;
		static_sensor.valid = 1;

		// open sensor for velocity pressure
		if (ms5611_open(&tep_sensor) != 0)
		{
			fprintf(stderr, "Open tep sensor failed !!\n");
			return 1;
		}

		//initialize tep pressure sensor
		ms5611_reset(&tep_sensor);
		usleep(10000);
		ms5611_init(&tep_sensor);
		tep_sensor.secordcomp = g_secordcomp;
		tep_sensor.valid = 1;

		// open sensor for differential pressure
		/// @todo remove hardcoded i2c address for differential pressure
		if (ams5915_open(&dynamic_sensor, 0x28) != 0)
		{
			fprintf(stderr, "Open dynamic sensor failed !!\n");
			return 1;
		}

		// open sensor for battery voltage
		/// @todo remove hardcoded i2c address for voltage sensor
		if (ads1110_open(&voltage_sensor, 0x48) != 0)
		{
			fprintf(stderr, "Open voltage sensor failed !!\n");
		}

		// open temperature sensor and initialize
		if (config.output_POV_T|config.output_POV_H) {
			int autodetect=0,x=1;
			switch (temp_sensor.sensor_type) {
				case AUTO : fprintf(stderr, "Autodetecting temperature/humidity sensor\n");
					    autodetect=1;
					    // fallthrough
				case DS18B20 :
					if (!ds2482_open(&temp_sensor,0x18))
						fprintf (stderr,"DS2482 interface failure !!\n");
					else {
						ds2482_reset(&temp_sensor);
						if (OWConfigureBits(&temp_sensor)) {
							temp_sensor.temp_present=config.output_POV_T;
							temp_sensor.humidity_present=0;
							fprintf(stderr, "DS18B20 temperature sensor present\n");
							temp_sensor.sensor_type=DS18B20;
							autodetect=0;
							if (temp_sensor.rollover==0) {
								temp_sensor.rollover=80;
								temp_sensor.maxrollover=100;
							}
						} else {
							if (!autodetect) fprintf (stderr,"Open DS18B20 sensor failed!\n");
							else fprintf(stderr, "DS18B20 temperature sensor not detected\n");
							close (temp_sensor.fd);
						}
					}
					if (!autodetect) break;
					// fallthrough
				case AM2321 :
					if (am2321_open(&temp_sensor,0x5c)) {
						if (!autodetect) fprintf (stderr,"Open AM2321 temperature/humidity Sensor failed !!\n"); else
						fprintf(stderr, "AM2321 temperature/humidity sensor not detected\n");
						close(temp_sensor.fd);
					} else {
						fprintf(stderr, "AM2321 temperature/humidity sensor present\n");
						temp_sensor.humidity_present=config.output_POV_H;
						temp_sensor.temp_present=config.output_POV_T;
						temp_sensor.sensor_type=AM2321;
						if (temp_sensor.rollover==0) temp_sensor.rollover=160;
						autodetect=0;
					}
					if (!autodetect) break;
					// fallthrough
				case SHT4X : case SHT85 :
					switch (sht4x_open(&temp_sensor,0x45)) {
						case 0 : fprintf(stderr, "sensor present\n");
							 temp_sensor.humidity_present=config.output_POV_H;
							 temp_sensor.temp_present=config.output_POV_T;
							 if (temp_sensor.rollover==0) temp_sensor.rollover=80;
							 autodetect=0;
							 x=0;
							 break;
						case 3 : fprintf(stderr, "SHT4X sensor may be detected on 0x45, but not working\n");
							 fprintf (stderr,"SHT4X sensor may be detected on 0x45, but not working\n");
							 close(temp_sensor.fd);
							 break;
						case 4 : if ((temp_sensor.sensor_type)==SHT4X) {
								 fprintf(stderr, "SHT4X sensor detected on 0x45, but failed to read serial number\n");
								 fprintf (stderr,"SHT4X sensor detected on 0x45, but failed to read serial nunber\n");
							 }
							 temp_sensor.humidity_present=config.output_POV_H;
							 temp_sensor.temp_present=config.output_POV_T;
							 if (temp_sensor.rollover==0) temp_sensor.rollover=80;
							 autodetect=0;
							 break;
						default :
							close(temp_sensor.fd);
							break;
					}
					if (x)
						switch (sht4x_open(&temp_sensor,0x44)) {
							case 0 : fprintf(stderr, "sensor present\n");
								temp_sensor.humidity_present=config.output_POV_H;
								 temp_sensor.temp_present=config.output_POV_T;
								 if (temp_sensor.rollover==0) temp_sensor.rollover=80;
								 autodetect=0;
								 x=0;
							break;
							case 3 : fprintf(stderr, "SHT4X/SHT85 sensor may be detected on 0x44, but not working\n");
								 fprintf (stderr,"SHT4X/SHT85 sensor may be detected on 0x44, but not working\n");
								 close(temp_sensor.fd);
								 break;
							case 4 : if ((temp_sensor.sensor_type)==SHT4X) {
									fprintf(stderr, "SHT4X sensor detected on 0x44, but failed to read serial number\n");
									fprintf (stderr,"SHT4X sensor detected on 0x44, but failed to read serial nunber\n");
								 } else {
									fprintf(stderr, "SHT85 sensor detected, but failed to read serial number\n");
									fprintf (stderr,"SHT85 sensor detected, but failed to read serial number\n");
								 }
								 temp_sensor.humidity_present=config.output_POV_H;
								 temp_sensor.temp_present=config.output_POV_T;
								 if (temp_sensor.rollover==0) temp_sensor.rollover=80;
								 autodetect=0;
								 break;
							default : if (!autodetect) fprintf (stderr,"Open SHT4X/SHT85 temperature/humidity sensor failed !!\n"); else
									  fprintf(stderr, "SHT4X/SHT85 tenperature/humidity sensor not detected\n");
								close(temp_sensor.fd);
						}
					if (!autodetect) break;
					// fallthrough
				case SI7021 : case HTU21D : case HTU31D :
					if ((temp_sensor.sensor_type!=HTU21D) && (temp_sensor.sensor_type!=SI7021)) {
						switch (si7021_open(&temp_sensor,0x41)) {
							case 0 : fprintf(stderr, "sensor present on 0x41\n");
								temp_sensor.humidity_present=config.output_POV_H;
								temp_sensor.temp_present=config.output_POV_T;
								if (temp_sensor.rollover==0) temp_sensor.rollover=80;
								autodetect=0;
								x=0;
								break;
							case 3 : fprintf (stderr,"HTU31D may be detected on 0x41, but not working\n");
								fprintf(stderr, "HTU31D sensor may be detected on 0x41, but not working\n");
								close(temp_sensor.fd);
								break;
							case 4 : fprintf(stderr, "HTU31D sensor detected on 0x41, but failed to read serial number\n");
								 fprintf (stderr,"HTU31D sensor detected on 0x41, but failed to read serial number\n");
								temp_sensor.humidity_present=config.output_POV_H;
								temp_sensor.temp_present=config.output_POV_T;
								if (temp_sensor.rollover==0) temp_sensor.rollover=80;
								autodetect=0;
								break;
							default :
								close(temp_sensor.fd);
								break;
						}
					}
					if (x)
						switch (si7021_open(&temp_sensor,0x40)) {
							case 0 : fprintf(stderr, "sensor present on 0x40\n");
								 temp_sensor.humidity_present=config.output_POV_H;
								 temp_sensor.temp_present=config.output_POV_T;
								 if (temp_sensor.rollover==0) {
									 if (temp_sensor.sensor_type==HTU21D) temp_sensor.rollover=40; else temp_sensor.rollover=80;
								 }
								 autodetect=0;
								 break;
							case 3 : fprintf(stderr, "HTU31D sensor may be detected on 0x40, but not working\n");
								 fprintf (stderr,"HTU31D sensor may be detected on 0x40, but not working\n");
								 close(temp_sensor.fd);
								 break;
							case 4 : fprintf(stderr, "HTU31D sensor detected on 0x40, but failed to read serial number\n");
								 fprintf (stderr,"HTU31D sensor detected on 0x40, but failed to read serial number\n");
								temp_sensor.humidity_present=config.output_POV_H;
								temp_sensor.temp_present=config.output_POV_T;
								if (temp_sensor.rollover==0) temp_sensor.rollover=80;
								autodetect=0;
								break;
							case 6 : fprintf(stderr, "SI7021/HTU21D detected but failed to read serial number\n");
								fprintf (stderr, "SI7021/HTU21D detected but failed to read serial number\n");
								temp_sensor.humidity_present=config.output_POV_H;
								temp_sensor.temp_present=config.output_POV_T;
								if (temp_sensor.rollover==0) temp_sensor.rollover=80;
								autodetect=0;
								break;
							case 7 : fprintf(stderr, "failed to read firmware revision\n");
								fprintf (stderr, "SI7021 detected but failed to read firmware revision\n");
								temp_sensor.humidity_present=config.output_POV_H;
								temp_sensor.temp_present=config.output_POV_T;
								if (temp_sensor.rollover==0) temp_sensor.rollover=80;
								autodetect=0;
								break;
							case 2 : case 5 : default :
								if (!autodetect) fprintf (stderr,"Open SI7021/HTU21D/HTU31D temperature/humidity sensor failed !!\n"); else
								fprintf(stderr, "SI7021/HTU21D/HTU31D tenperature/humidity sensor not detected\n");
								close(temp_sensor.fd);
						}
					if (!autodetect) break;
					// fallthrough
				default :
					config.output_POV_T=config.output_POV_H=0;
					break;
			}
			if (autodetect) fprintf(stderr, "No temperature/humidity sensor detected !!\n");
		}
		//initialize differential pressure sensor
		ams5915_init(&dynamic_sensor);
		dynamic_sensor.valid = 1;

		//initialize voltage sensor
		// if(voltage_sensor.present)
		ads1110_init(&voltage_sensor);

		// open IMU and initialize; sensord keeps running without it
		if (imu_sensor.enabled)
		{
			if (mpu9150_open(&imu_sensor) != 0 || mpu9150_init(&imu_sensor) != 0)
			{
				fprintf(stderr, "IMU not available, continuing without it\n");
				imu_sensor.present = false;
			}
			else
			{
				mpu9150_mag_init(&imu_sensor);
				// self calibration: accelerometer now, trim and 1 g
				// reference once the rotation is known
				imu_cal_init(&imu_cal);
				imu_cal.learn = config.imu_autocal;
				config_derived_name(imu_cal_name, sizeof(imu_cal_name), ".cal");
				if (imu_cal_name[0] != '\0')
					imu_cal_load(&imu_cal, imu_cal_name, -1);
				// six sides and ground measurement: the sensorboard has them
				if (imu_eeprom_sync(&imu_cal) && imu_cal_name[0] != '\0' &&
				    imu_cal_save(&imu_cal, imu_cal_name) == 0)
					fprintf(stderr, "IMU calibration: saved to %s\n", imu_cal_name);
				imu_sensor.cal = &imu_cal;
				if (!imu_cal.acc_valid && imu_cal.gref_loaded)
					imu_sensor.g_ref = imu_cal.gref;
				mpu9150_calibration_start(&imu_sensor);
			}
		}

		// poll sensors for offset compensation
		tep_sensor.D2f=static_sensor.D2f=0;
		for (i=0;i<120;++i)
		{
			ms5611_start_temp(&static_sensor);
			ms5611_start_temp(&tep_sensor);
			if (i==0) sensor_wait_mark();
			sensor_wait(12500);
			sensor_wait_mark();
			ms5611_read_temp(&static_sensor,0);
			ms5611_read_temp(&tep_sensor,0);

			// the first samples after the IMU reset are skipped
			if (imu_sensor.present && mpu9150_read_fifo(&imu_sensor) > 0 && i >= 20)
				mpu9150_calibration_add(&imu_sensor);
		}

		if (imu_sensor.present) {
			int cal_ok = mpu9150_calibration_finish(&imu_sensor) == 0;
			if (!imu_sensor.gyro_bias_from_config)
				gyro_bias_file(cal_ok);
			if (imu_sensor.rotation_setting == IMU_ROTATION_AUTO)
				mpu9150_detect_rotation(&imu_sensor);
			imu_cal_set_rotation(&imu_cal, imu_sensor.rotation);
			if (!imu_cal.acc_valid && imu_cal.gref_valid)
				fusion.g_ref = imu_cal.gref;
			if (!imu_cal.acc_valid)
				fprintf(stderr, "IMU calibration: accelerometer not calibrated. On the ground lay the "
					"device on each of its six sides for 5 s (automatic, see %s)%s\n",
					imu_cal_name[0] ? imu_cal_name : "config",
					config.imu_require_cal ? "; until then no attitude and wind to XCSoar" : "");
		}

		if (config.fusion_enabled) {
			if (imu_sensor.present && imu_sensor.aligned) {
				fusion_active = true;
				fprintf(stderr, "Vario fusion running, vario to XCSoar: %s\n",
					vario_source_name(config.vario_source));
			} else {
				fprintf(stderr, "Vario fusion needs imu_sensor and a known mounting orientation, disabled\n");
			}
		}

		ms5611_start_pressure(&static_sensor);
		ms5611_start_temp(&tep_sensor);
		sensor_wait(12500);
		sensor_wait_mark();

		ms5611_read_pressure(&static_sensor);
		ms5611_read_temp(&tep_sensor,0);
		ms5611_start_pressure(&tep_sensor);
		ms5611_start_temp(&static_sensor);
		sensor_wait(12500);
		sensor_wait_mark();

		ms5611_read_pressure(&tep_sensor);
		ms5611_read_temp(&static_sensor,0);
		ms5611_calculate_pressure(&tep_sensor);
		ms5611_calculate_pressure(&static_sensor);
		ms5611_start_temp(&tep_sensor);
		ms5611_start_pressure(&static_sensor);

		ams5915_measure(&dynamic_sensor);
		ams5915_calculate(&dynamic_sensor);

		// initialize variables
		p_static = static_sensor.p;
		p_dynamic = dynamic_sensor.p;
	}
	else
	{
		p_static = 101325.0;
		p_dynamic = 0;
	}

	// initialize kalman filter
	KalmanFilter1d_reset(&vkf);
	vkf.var_x_accel_ = config.vario_x_accel;
	for(i=0; i < 1000; i++)
		KalmanFiler1d_update(&vkf, tep_sensor.p/100, 0.25, 25e-3);

	open_raw_log();

	if (g_inetd)
		fprintf(stderr, "inetd mode is not supported by sensord_fusion, ignored\n");
	measurement_loop();
	return 0;
}

void print_runtime_config(void)
{
	// print actual used config
	fprintf(stderr, "=========================================================================\n");
	fprintf(stderr, "Runtime Configuration:\n");
	fprintf(stderr, "----------------------\n");
	fprintf(stderr, "Vario:\n");
	fprintf(stderr, "  Kalman Accel:\t%f\n",config.vario_x_accel);
	fprintf(stderr, "Sensor TEK:\n");
	fprintf(stderr, "  Offset: \t%f\n",tep_sensor.offset);
	fprintf(stderr, "  Linearity: \t%f\n", tep_sensor.linearity);
	fprintf(stderr, "  Address: \t0x%x\n", tep_sensor.address);
	fprintf(stderr, "  Bus: \t\t%u\n", tep_sensor.bus);
	fprintf(stderr, "  Linearity: \t%f\n", static_sensor.linearity);
	fprintf(stderr, "Sensor TOTAL:\n");
	fprintf(stderr, "  Offset: \t%f\n",dynamic_sensor.offset);
	fprintf(stderr, "  Address: \t0x%x\n", static_sensor.address);
	fprintf(stderr, "  Bus: \t\t%u\n", static_sensor.bus);
	fprintf(stderr, "IMU:\n");
	fprintf(stderr, "  Enabled: \t%s\n", imu_sensor.enabled ? "yes" : "no");
	fprintf(stderr, "  Address: \t0x%x\n", imu_sensor.address);
	fprintf(stderr, "  Bus: \t\t%u\n", imu_sensor.bus);
	fprintf(stderr, "  Assembly: \t%s %c%c %c%c %c%c\n", imu_sensor.base_from_config ? "config" : "standard",
		imu_sensor.base_sign[0] > 0 ? '+' : '-', 'x' + imu_sensor.base_index[0],
		imu_sensor.base_sign[1] > 0 ? '+' : '-', 'x' + imu_sensor.base_index[1],
		imu_sensor.base_sign[2] > 0 ? '+' : '-', 'x' + imu_sensor.base_index[2]);
	fprintf(stderr, "  Rotation: \t%d (%s)\n", imu_sensor.rotation, imu_sensor.rotation_source);
	fprintf(stderr, "  Output A/G: \t%s\n", config.output_POV_A_G ? "yes" : "no");
	fprintf(stderr, "Raw log dir: \t%s\n", config.raw_log_dir[0] ? config.raw_log_dir : "(off)");
	fprintf(stderr, "Vario fusion: \t%s\n", !config.fusion_enabled ? "off" : vario_source_name(config.vario_source));
	fprintf(stderr, "XCSoar port: \t%d (LARUS %d, GNSS %d)\n", config.xcsoar_port, config.larus_port, config.gnss_port);
	if (config.fusion_enabled)
		fprintf(stderr, "  AoA coeff %.2f, TEK %s %.3f, output tau %.2f s\n", fusion.aoa_coeff,
			fusion.use_tek ? "on" : "off", fusion.tek_factor, fusion.out_tau);
}


