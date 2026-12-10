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
 * Heading and wind estimation (extended Kalman filter).
 *
 * Inputs: attitude (roll, pitch), angle of attack and true airspeed from the
 * vario fusion, body angular rates, GNSS ground velocity (one antenna, e.g.
 * from FLARM through XCSoar) and optionally the magnetometer.
 *
 * Ground velocity = air velocity (heading, attitude, TAS) + wind. With one
 * GNSS antenna heading and wind can only be separated while the aircraft
 * turns; in straight flight the heading is carried by the gyro and, if it
 * agrees with the GNSS solution, by the magnetometer. The magnetometer model
 * (earth field in NED and the hard iron field of the cockpit in the body
 * frame) is learned against the GNSS heading; if it deviates too much it is
 * switched off, and relearned later.
 *
 * States: heading, heading rate bias, wind N/E, earth field N/E/D,
 * magnetometer bias X/Y/Z (body frame), magnetometer heading offset,
 * GNSS latency (separable from a heading error when the turn rate changes).
 *
 * The magnetometer is used in two steps: the field model (earth field and
 * cockpit hard iron) is learned from the vector measurement against the
 * GNSS heading, mostly while circling; it never moves the heading itself.
 * The heading computed from the corrected field is then used through an
 * offset state that is free while the aircraft turns (soft iron and the
 * remaining model error depend on the heading) and held in straight flight:
 * after every turn the magnetometer is aligned with the GNSS course, and on
 * the straight leg it keeps the heading, so wind changes stay observable.
 */

#pragma once

#include <stdbool.h>

#include "heading_check.h"

#define HW_NX 12
enum { HW_PSI, HW_BPSI, HW_WN, HW_WE, HW_MN, HW_ME, HW_MD, HW_BX, HW_BY, HW_BZ, HW_DM, HW_LAT };

// magnetometer use
enum {
	HW_MAG_NONE,    // no magnetometer data (yet)
	HW_MAG_LEARN,   // used, model not converged yet
	HW_MAG_ON,      // used and consistent with the GNSS heading
	HW_MAG_OFF,     // deviates too much: not used
};

#define HW_HIST 256

typedef struct {
	// --- parameters ---
	float gnss_latency;      // s, age of the GNSS velocity when it arrives (start value, adapted)
	bool latency_adapt;      // estimate the latency while circling
	float sig_gnss;          // m/s per component, incl. sideslip and TAS error
	float sig_psi;           // rad/sqrt(s), heading random walk (attitude errors)
	float sig_bpsi;          // rad/s/sqrt(s), heading rate bias random walk
	float sig_wind;          // m/s/sqrt(s), wind random walk
	float sig_mag;           // uT per axis, magnetometer measurement
	float sig_mag_earth;     // uT/sqrt(s), earth field random walk
	float sig_mag_bias;      // uT/sqrt(s), cockpit field random walk
	float sig_mag_heading;   // rad, magnetometer heading measurement
	float sig_dm;            // rad/sqrt(s), heading offset random walk in straight flight
	float dm_turn;           // offset freedom per sqrt(rad) of heading change
	float mag_off_deg;       // mean heading deviation that switches the magnetometer off
	float mag_on_deg;        // ... and that it has to be below to be used again
	float mag_on_time;       // s it has to be consistent before it is used again
	float mag_relearn_time;  // s off before the magnetometer model is relearned
	bool use_mag;

	// --- state ---
	double x[HW_NX];
	double P[HW_NX][HW_NX];
	bool init;
	bool mag_init;

	// last inputs
	float roll, pitch, aoa, tas;
	bool tas_valid;
	double t;                // s, time since start (sum of dt)
	double psi_int;          // integral of the measured heading rate (rad)
	float rate;              // last heading rate (rad/s)
	struct {
		double t, psi_int;
		float ax, ay;        // horizontal air velocity in the heading frame
		float rate;          // heading rate (rad/s)
	} hist[HW_HIST];
	int hist_pos, hist_n;

	// magnetometer ground calibration (hw_set_mag_prior)
	bool mag_prior;
	bool mag_prior_vertical;
	float mag_prior_bias[3];
	bool mag_prior_earth;    // earth field (model at the position) known
	float mag_prior_ned[3];  // uT
	bool mag_prior_dm_set;   // heading offset known (learned in an earlier flight)
	float mag_prior_dm;      // rad

	// earth field model at the position (hw_set_earth_model): the
	// direction of the learned earth field is held to it
	bool earth_have;
	float earth_decl, earth_incl;  // rad
	float sig_earth_dir;     // rad, accuracy of the model (and local anomaly)
	float earth_timer;       // s since the last model measurement

	// magnetometer health
	int mag_state;
	float mag_err;           // last heading deviation (rad)
	float mag_err_lp;        // low pass of the deviation (rad)
	float mag_norm_lp;       // low pass of |field| / |earth field model|
	float mag_timer;         // s in the current state
	float mag_good_time;     // s consistent while off
	float mag_turn;          // rad of heading change while learning
	unsigned long mag_rejected;
	unsigned long gnss_rejected;
	double t_gnss;           // time of the last used GNSS velocity
	bool gnss_lost;
	unsigned long gnss_used;
	int gnss_reject_run;

	// check of the headings against the GNSS vectors (heading_check.h):
	// the heading of this filter (with the magnetometer and the antennas)
	// and the heading of two antennas alone; a bad antenna heading is not used
	t_heading_check check_out;
	t_heading_check check_dual;
	float dual_heading;      // rad, last heading of two antennas ...
	double dual_t;           // ... its time (history time base)
	double dual_psi_int;     // ... and the heading integral then
	bool dual_seen;
	// another heading under test (Larus navigator), not used by the filter
	t_heading_check check_ext;
	float ext_heading;       // rad, last heading ...
	double ext_t;            // ... its time (history time base)
	double ext_psi_int;      // ... and the heading integral then
	bool ext_seen;

	// --- outputs ---
	bool heading_valid;
	bool wind_valid;
	float heading;           // rad, 0 .. 2 pi, true north
	float wind_n, wind_e;    // m/s, air mass velocity (blowing towards)
} t_heading_wind;

void hw_init(t_heading_wind *hw);

// every IMU step: attitude (rad), angle of attack (rad, body X to air
// velocity), TAS (m/s), body angular rates (rad/s), dt (s)
void hw_predict(t_heading_wind *hw, float roll, float pitch, float aoa,
		float tas, bool tas_valid, const float gyro_body[3], float dt);

// GNSS ground velocity north/east (m/s). Returns 1 if used.
int hw_update_gnss(t_heading_wind *hw, float vn, float ve);

// cockpit field from the ground calibration (uT, body frame), before the
// first magnetometer sample: the field model starts from it and the
// magnetometer is used without a full circle first. vertical: the vertical
// part is known (else learned in flight). earth_ned: earth field at the
// position (uT, from the earth field model and the measured strength) or
// NULL; with it the magnetometer gives the heading from the start.
void hw_set_mag_prior(t_heading_wind *hw, const float bias[3], bool vertical, const float earth_ned[3]);

// learned in an earlier flight: heading offset of the magnetometer (rad),
// after hw_set_mag_prior
void hw_set_mag_prior_offset(t_heading_wind *hw, float dm);

// earth field model at the position (Larus, from the World Magnetic
// Model): declination and inclination (rad). The direction of the learned
// earth field is held to it (separates the vertical earth field from the
// vertical cockpit field, which circling alone hardly does).
void hw_set_earth_model(t_heading_wind *hw, float decl, float incl);

// the magnetometer input changed its frame (new 3D calibration, mag3d.h):
// the input is now the earth field earth_ned (uT) itself; cockpit field
// and heading offset are learned again from zero
void hw_mag_frame_changed(t_heading_wind *hw, const double earth_ned[3]);

// R^T(psi, pitch, roll) * v_ned: the body components of a NED vector
void hw_ned_to_body(double psi, double pitch, double roll, const double v[3], double out[3]);

// heading of two GNSS antennas on the longitudinal axis (rad, true
// north), latency (s), sigma (rad). Returns 1 if used; not used while it
// deviates from the GNSS vectors (check_dual).
int hw_update_heading(t_heading_wind *hw, float heading, float latency, float sigma);

// magnetometer in the body frame (uT). Returns 1 if used.
int hw_update_mag(t_heading_wind *hw, const float m_body[3]);

const char *hw_mag_state_name(int state);

// the heading of the filter deviates from the GNSS vectors: neither heading
// nor wind should be sent
bool hw_heading_bad(const t_heading_wind *hw);

// another heading (Larus navigator) to be checked against the GNSS vectors
// like ours, every loop while it exists; NAN: none (resets its check)
void hw_set_ext_heading(t_heading_wind *hw, float heading);
bool hw_ext_heading_bad(const t_heading_wind *hw);

// wind for display: direction it comes from (deg, 0..360) and speed (km/h)
void hw_wind_from(const t_heading_wind *hw, float *dir_deg, float *speed_kmh);
