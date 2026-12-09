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

    The calls into the Larus navigator follow organizer_t of the Larus
    flight sensor firmware (larus-breeze/sw_algorithms_lib,
    NAV_Algorithms/organizer.h/.cpp and sensor_orientation_setup.cpp,
    Copyright 2021-2026 Dr. Klaus Schaefer, GPL-3.0-or-later).
*/

/*
 * Differences to the Larus firmware (the library in larus/ is unchanged):
 * - IMU: sensord_fusion reads the MPU-9150 FIFO every 12.5 ms; the mean of
 *   the n samples of a read is given n times at 100 Hz. Accelerometer
 *   calibration, gyro bias and mounting are sensord's (imu_cal.h); the
 *   data arrive in the body frame, Larus' sensor tilt stays 0.
 * - Magnetometer: the internal AK8975 only (no external magnetometer),
 *   scaled to about unit length (MAG_NORM_UT). The 3D calibration is
 *   computed in the 10 Hz step instead of a task of low priority.
 * - Start of the calibration: a stored Larus calibration, else our 1 Hz
 *   magnetometer model (larus_nav_seed_mag), else the identity (the
 *   firmware uses the sensor orientation).
 * - Storage: a file next to sensord.conf instead of the flash file system,
 *   written after each new calibration, not only after the landing.
 * - Configuration: the Larus defaults (persistent_data.cpp). Two antennas:
 *   the second antenna on the longitudinal axis (ANT_SLAVE_DOWN and
 *   ANT_SLAVE_RIGHT 0).
 */

#include "larus_nav.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include <navigator.h>
#include <earth_induction_model.h>
#include <compass_calibrator_3D.h>
#include <abstract_EEPROM_storage.h>
#include <signal_flight_event.h>

/*
 * The firmware environment the Larus sources expect
 */

// Larus defaults (Persistent_Data/persistent_data.cpp, PERSISTENT_DATA)
float configuration(EEPROM_PARAMETER_ID id)
{
	switch (id) {
	case PITOT_SPAN: return 1.0f;
	case VARIO_TC: return 2.0f;
	case VARIO_INT_TC: return 30.0f;
	case WIND_TC: return 5.0f;
	case MEAN_WIND_TC: return 30.0f;
	case VARIO_P_TC: return 3.0f;
	case GNSS_CONFIGURATION: return 1.0f;
	case ANT_BASELENGTH: return 1.0f;
	default: return 0.0f;
	}
}

// as sw_sensor Communication/magnetic_matrix_calculator.cpp; the firmware
// runs the calculation in a task of low priority, here in the 10 Hz step
static magnetic_calculation_data_t mag_calculation_data;
compass_calibrator_3D_t compass_calibrator_3D(mag_calculation_data);
compass_calibrator_3D_t external_compass_calibrator_3D(mag_calculation_data);
static bool mag_calculation_pending;

// our own calibration (mag3d.h), a second instance; the calculation
// buffers are only used during calculate() and can be shared
static compass_calibrator_3D_t ours_mag3d(mag_calculation_data);
static bool mag_unsaved;          // a calculation since the last save

void trigger_compass_calibrator_3D_calculation(bool use_external_magnetometer)
{
	if (!use_external_magnetometer)
		mag_calculation_pending = true;
}

/* The firmware keeps the magnetometer calibration in a flash file system;
 * here it is a RAM area, written to a file next to sensord.conf. */
enum { STORE_WORDS = 256 };
static uint32_t store_area[STORE_WORDS];
static bool store_dirty;
EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> permanent_data_file;

void FLASH_write(uint32_t *dest, uint32_t *source, unsigned n_words, bool synchronized)
{
	(void)synchronized;
	memcpy(dest, source, n_words * sizeof(uint32_t));
	store_dirty = true;
}

static int mag_source;

void signal_logger_event(uint32_t event)
{
	(void)event;
}

static void mag_calculation_step(void)
{
	if (!mag_calculation_pending)
		return;
	mag_calculation_pending = false;
	if (compass_calibrator_3D.calculate()) {
		mag_source = LARUS_MAG_LEARNED;
		mag_unsaved = true;
		fprintf(stderr, "Larus: magnetometer calibration updated\n");
		larus_nav_save();
	}
}

/*
 * The adapter
 */

// magnetometer: Larus expects about unit length (the expected induction is
// a unit vector; the 3D calibration maps to it). Earth field in Central
// Europe, the calibration absorbs the rest.
#define MAG_NORM_UT 48.0f

static navigator_t navigator;
static char store_name[256];
static unsigned induction_update_counter;
static bool dgnss_seen;

static float3vector vec(const float v[3])
{
	float3vector r;
	r[0] = v[0];
	r[1] = v[1];
	r[2] = v[2];
	return r;
}

static float3vector mag_vec(const float m[3])
{
	float3vector r;
	for (int i = 0; i < 3; i++)
		r[i] = m[i] / MAG_NORM_UT;
	return r;
}

static void fill_coordinates(D_GNSS_coordinates_t &c, const t_gnss_fix *f, const t_gnss_relpos *r)
{
	double whole = floor(f->sec);

	c = D_GNSS_coordinates_t();
	c.latitude = f->lat;
	c.longitude = f->lon;
	c.GNSS_MSL_altitude = f->h_msl;
	c.velocity[NORTH] = f->vn;
	c.velocity[EAST] = f->ve;
	c.velocity[DOWN] = f->vd;
	c.speed_acc = f->sacc;
	c.year = (uint8_t)(f->year % 100);
	c.month = (uint8_t)f->month;
	c.day = (uint8_t)f->day;
	c.hour = (uint8_t)f->hour;
	c.minute = (uint8_t)f->min;
	c.second = (uint8_t)whole;
	c.nano = (int32_t)((f->sec - whole) * 1e9);
	c.SATS_number = (uint8_t)(f->num_sv > 255 ? 255 : f->num_sv);
	// as the Larus driver: SAT_FIX with a 3D fix and gnssFixOK
	if ((f->fix_type == 3 || f->fix_type == 4) && f->fix_ok)
		c.sat_fix_type |= SAT_FIX;
	c.geo_sep_dm = (int16_t)lroundf((f->h_ell - f->h_msl) * 10.0f);
	c.pDOP = (uint16_t)lroundf(f->pdop * 100.0f);
	if (r != NULL && r->valid && (c.sat_fix_type & SAT_FIX)) {
		c.relPosHeading = r->heading * (float)(M_PI / 180.0);
		c.sat_fix_type |= SAT_HEADING;
	}
}

bool larus_earth_field(double latitude, double longitude, float *declination, float *inclination)
{
	induction_values v = earth_induction_model.get_induction_data_at(latitude, longitude);

	if (!v.valid)
		return false;
	// the model gives degrees
	*declination = v.declination * (M_PI_F / 180.0f);
	*inclination = v.inclination * (M_PI_F / 180.0f);
	return true;
}

static void update_magnetic_induction_data(double latitude, double longitude)
{
	induction_values v = earth_induction_model.get_induction_data_at(latitude, longitude);

	if (v.valid)
		navigator.update_magnetic_induction_data(v.declination, v.inclination);
	navigator.set_earth_rotation((float)latitude * M_PI_F / 180.0f);
}

static void store_reset(void)
{
	permanent_data_file.initialize_memory_area(store_area, store_area + STORE_WORDS);
	store_dirty = false;
}

void larus_nav_init(const char *store)
{
	float c[12] = { 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };   // identity: data in the body frame
	bool loaded = false;
	FILE *fp;

	snprintf(store_name, sizeof(store_name), "%s", store ? store : "");
	store_reset();
	if (store_name[0] && (fp = fopen(store_name, "rb")) != NULL) {
		size_t n = fread(store_area, sizeof(uint32_t), STORE_WORDS, fp);
		fclose(fp);
		if (n == STORE_WORDS &&
		    permanent_data_file.set_memory_to_existing_data(store_area, store_area + STORE_WORDS))
			loaded = permanent_data_file.retrieve_data(MAG_SENSOR_XFER_MATRIX, 12, c);
		if (!loaded)
			store_reset();
	}
	// as setup_compass_calibrator_3d(): a stored calibration, or the
	// sensor orientation (here the identity) as a first approximation
	compass_calibrator_3D.set_current_parameters(c, !loaded);
	mag_source = loaded ? LARUS_MAG_STORED : LARUS_MAG_NONE;
	fprintf(stderr, "Larus: navigator ready, magnetometer calibration %s\n",
		loaded ? "loaded" : "not learned yet (needs circling in both directions)");
	navigator.tune();
}

bool larus_nav_seed_mag(const float bias_ut[3], float field_ut)
{
	float c[12];

	if (mag_source != LARUS_MAG_NONE || field_ut < 20.0f || field_ut > 80.0f)
		return false;
	// calibrated[i] = (m[i] / MAG_NORM_UT - bias[i] / MAG_NORM_UT) * MAG_NORM_UT / field
	for (int i = 0; i < 3; i++) {
		c[4 * i] = -bias_ut[i] / field_ut;
		for (int j = 0; j < 3; j++)
			c[4 * i + 1 + j] = i == j ? MAG_NORM_UT / field_ut : 0.0f;
	}
	compass_calibrator_3D.set_current_parameters(c, false);
	compass_calibrator_3D.start_learning();   // sectors collected for the old status
	mag_source = LARUS_MAG_SEED;
	fprintf(stderr, "Larus: magnetometer starts from our model (cockpit field %.1f %.1f %.1f uT)\n",
		bias_ut[0], bias_ut[1], bias_ut[2]);
	return true;
}

bool larus_nav_seed_mag3d(const float p[12], float field_ut)
{
	float c[12];

	if (mag_source != LARUS_MAG_NONE || field_ut < 20.0f || field_ut > 80.0f)
		return false;
	// ours: calibrated_ut = p0 + p1..3 * m_ut; Larus: unit field from m / MAG_NORM_UT
	for (int i = 0; i < 3; i++) {
		c[4 * i] = p[4 * i] / field_ut;
		for (int j = 0; j < 3; j++)
			c[4 * i + 1 + j] = p[4 * i + 1 + j] * MAG_NORM_UT / field_ut;
	}
	compass_calibrator_3D.set_current_parameters(c, false);
	compass_calibrator_3D.start_learning();
	mag_source = LARUS_MAG_SEED;
	fprintf(stderr, "Larus: magnetometer starts from our 3D calibration\n");
	return true;
}

// organizer_t::initialize_after_first_measurement without the attitude
static void start_common(D_GNSS_coordinates_t &c, float p_static_pa)
{
	navigator.update_pressure(p_static_pa);
	if ((c.sat_fix_type & 0x03) > SAT_FIX_NONE) {
		update_magnetic_induction_data(c.latitude, c.longitude);
		navigator.initialize_QFF_density_metering(c.GNSS_MSL_altitude);
		navigator.reset_altitude(c.GNSS_MSL_altitude);
	} else {
		navigator.initialize_QFF_density_metering(navigator.get_pressure_altitude());
		navigator.reset_altitude(navigator.get_pressure_altitude());
	}
	induction_update_counter = 0;
}

void larus_nav_start(const t_gnss_fix *f, const t_gnss_relpos *r,
		     const float acc[3], const float mag_ut[3], float p_static_pa)
{
	D_GNSS_coordinates_t c = {};

	fill_coordinates(c, f, r);
	start_common(c, p_static_pa);
	if (c.sat_fix_type & SAT_HEADING)
		navigator.set_attitude(0.0f, 0.0f, c.relPosHeading);
	else
		navigator.set_from_acc_mag(vec(acc), mag_vec(mag_ut));
	navigator.update_GNSS_data(c);
}

void larus_nav_start_from(const t_gnss_fix *f, const t_gnss_relpos *r,
			  float roll, float pitch, float heading, float p_static_pa)
{
	D_GNSS_coordinates_t c = {};

	fill_coordinates(c, f, r);
	start_common(c, p_static_pa);
	navigator.set_attitude(roll, pitch, heading);
	navigator.update_GNSS_data(c);
}

void larus_nav_gnss(const t_gnss_fix *f, const t_gnss_relpos *r)
{
	D_GNSS_coordinates_t c;

	fill_coordinates(c, f, r);
	if ((c.sat_fix_type & SAT_HEADING) && !dgnss_seen) {
		dgnss_seen = true;
		navigator.set_gnss_type(GNSS_F9P_F9P);
		fprintf(stderr, "Larus: heading from two antennas (D-GNSS)\n");
	} else if (!dgnss_seen) {
		navigator.set_gnss_type(GNSS_M9N);
	}
	navigator.update_GNSS_data(c);
}

void larus_nav_100hz(const float acc[3], const float gyro[3], const float mag_ut[3],
		     float p_static_pa, float p_pitot_pa)
{
	float3vector none;

	// organizer_t::on_new_pressure_data, update_at_100_Hz
	navigator.update_pressure(p_static_pa);
	navigator.update_pitot(p_pitot_pa);
	navigator.update_at_100Hz(vec(acc), mag_vec(mag_ut), vec(gyro), none, false);
}

bool larus_nav_10hz(const t_gnss_fix *f, float p_static_pa)
{
	// organizer_t::update_at_10Hz without the firmware system state
	bool landed = navigator.update_at_10Hz();

	mag_calculation_step();

	if (!navigator.get_speed_accuracy_bad_status()) {
		navigator.feed_QFF_density_metering(p_static_pa, f->h_msl);
		if (++induction_update_counter > MAGNETIC_UPDATE_TIME_TENTH_SECS) {
			update_magnetic_induction_data(f->lat, f->lon);
			induction_update_counter = 0;
		}
	}
	if (landed)
		larus_nav_save();   // as cleanup_after_landing(), if not saved yet
	return landed;
}

void larus_nav_output(t_larus_out *o)
{
	state_vector_t d = {};
	float h;

	navigator.report_data(d);
	o->roll = d.euler.roll;
	o->pitch = d.euler.pitch;
	h = d.euler.yaw;
	while (h < 0.0f)
		h += 2.0f * M_PI_F;
	while (h >= 2.0f * M_PI_F)
		h -= 2.0f * M_PI_F;
	o->heading = h;
	o->heading_dgnss = dgnss_seen;
	o->vario = d.vario;
	o->vario_average = d.vario_average;
	o->wind_n = d.user_wind[NORTH];
	o->wind_e = d.user_wind[EAST];
	o->wind_avg_n = d.user_wind_average[NORTH];
	o->wind_avg_e = d.user_wind_average[EAST];
	o->circling = d.flight_mode == (float)CIRCLING;
	o->airborne = navigator.is_airborne();
	o->magnetic_disturbance = d.magnetic_disturbance;
	o->air_density = d.air_density;
	o->mag_source = mag_source;
}

void larus_nav_save(void)
{
	FILE *fp;
	char tmp[300];

	if (!mag_unsaved || store_name[0] == '\0')
		return;
	// as AHRS_type::write_calibration_into_EEPROM(); only the newest set
	// is kept in the area
	store_reset();
	permanent_data_file.store_data(MAG_SENSOR_XFER_MATRIX, 12, compass_calibrator_3D.get_current_parameters());
	if (!store_dirty)
		return;
	snprintf(tmp, sizeof(tmp), "%s.tmp", store_name);
	fp = fopen(tmp, "wb");
	if (fp == NULL)
		return;
	bool ok = fwrite(store_area, sizeof(uint32_t), STORE_WORDS, fp) == STORE_WORDS;

	if (fclose(fp) == 0 && ok && rename(tmp, store_name) == 0) {
		store_dirty = false;
		mag_unsaved = false;
		fprintf(stderr, "Larus: magnetometer calibration saved to %s\n", store_name);
	}
}

void larus_mag3d_reset(void)
{
	ours_mag3d.start_learning();
}

bool larus_mag3d_learn(const float observed[3], const float expected[3], float heading,
		       bool turning_right, float error)
{
	float3vector o, e;

	for (int i = 0; i < 3; i++) {
		o[i] = observed[i];
		e[i] = expected[i];
	}
	return ours_mag3d.learn(o, e, heading, turning_right, error, 0.0f);
}

bool larus_mag3d_calculate(void)
{
	return ours_mag3d.calculate();
}

bool larus_mag3d_available(void)
{
	return ours_mag3d.available();
}

void larus_mag3d_calibrate(const float in[3], float out[3])
{
	float3vector v;

	for (int i = 0; i < 3; i++)
		v[i] = in[i];
	v = ours_mag3d.calibrate(v);
	for (int i = 0; i < 3; i++)
		out[i] = v[i];
}

bool larus_mag3d_get(float p[12])
{
	const computation_float_type *c = ours_mag3d.get_current_parameters();

	if (c == 0)
		return false;
	for (int i = 0; i < 12; i++)
		p[i] = c[i];
	return true;
}

void larus_mag3d_set(const float p[12])
{
	ours_mag3d.set_current_parameters(p);
}
