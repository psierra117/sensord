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
 * Inertial/pressure sensor fusion for a total energy vario.
 *
 * 1. Attitude (roll/pitch) from the gyro, corrected towards the gravity
 *    direction measured by the accelerometer. The centripetal and
 *    longitudinal accelerations are removed using the airspeed, so the
 *    attitude stays correct while circling.
 * 2. Kalman filter with the states
 *      h   altitude (m)            vz  vertical speed (m/s, up)
 *      bz  vertical accel bias     v   true airspeed (m/s)
 *      bx  longitudinal accel bias
 *      da  angle of attack offset (rad): zero lift angle of the wing and
 *          pitch mounting angle of the sensorboard; observable whenever
 *          the load factor changes (pull-up, entering a turn)
 *    The vertical acceleration and the acceleration along the flight path
 *    (body X turned by the angle of attack, estimated from load factor and
 *    dynamic pressure) from the IMU drive the
 *    prediction; the static pressure (altitude), the TEK pressure (energy
 *    altitude h + k*v^2/2g, optional) and the dynamic pressure (airspeed)
 *    correct it.
 * 3. TE vario = vz + v * dv/dt / g, i.e. d/dt (h + v^2 / 2g).
 *
 * All inputs are in the aircraft body frame: X forward, Y right wing, Z down.
 * The code has no I/O and no global state, so it runs in sensord and in the
 * offline replay tool alike.
 */

#pragma once

enum { VF_STRAIGHT, VF_TRANSITION, VF_CIRCLING };

#include <stdbool.h>

#define VF_NX 6

typedef struct {
	// --- configuration (vf_init sets defaults) ---
	float ahrs_kp;          // attitude correction gain (1/s)
	float ahrs_ki;          // gyro bias integration gain (1/s^2)
	float sig_acc_up;       // process noise vertical acceleration (m/s^2)
	float sig_bz;           // random walk vertical accel bias (m/s^2/sqrt(s))
	float sig_acc_x;        // process noise longitudinal acceleration (m/s^2)
	float sig_bx;           // random walk longitudinal accel bias (m/s^2/sqrt(s))
	float sig_da;           // random walk angle of attack offset (rad/sqrt(s))
	float aoa_offset;       // initial angle of attack offset (rad)
	float sig_da0;          // initial uncertainty of the offset (rad)
	float sig_h_static;     // static altitude measurement (m)
	float sig_h_tek;        // TEK energy altitude measurement (m)
	float sig_q;            // dynamic pressure measurement (Pa)
	float sig_v_min;        // airspeed measurement floor (m/s)
	float tek_factor;       // TEK probe compensation factor k
	float aoa_coeff;        // angle of attack per (load * g / q): mass / (wing area * dCL/dalpha), kg/m^2
	bool use_tek;           // use the TEK pressure as measurement
	float out_tau;          // output low pass (2 stages of out_tau/2), delay about out_tau (s), 0 = off
	float att_fc;           // 2nd order low pass (Hz) against vibration of the instrument
	                        // panel, for the nonlinear paths: attitude correction
	                        // (centripetal term v * omega) and angle of attack
	float aoa_fc;           // 2nd order low pass (Hz) of the load factor for the angle of attack
	float input_fc;         // 2nd order low pass (Hz) of the Kalman inputs in the earth/path
	                        // frame; vibration is zero mean there and is integrated away

	// --- attitude state ---
	double quat[4];         // body to NED, w x y z
	float gyro_bias[3];     // residual gyro bias (rad/s)
	bool ahrs_init;
	double init_f[3];       // accumulated specific force for the initial attitude
	float init_t;           // time accumulated (s)
	double init_w[3];       // accumulated rotation rate (alignment check)
	double align_v0, align_v; // airspeed at the start / end of the alignment window
	// flight state after Larus (AHRS_type::update_circling_state): turn
	// rate low pass, counter 0 .. CIRCLE_LIMIT (s), into circling above
	// 4 deg/s, out below 0.5 deg/s
	float turn_rate_lp;         // rad/s, signed (body rates projected on down)
	float circling_counter;     // s
	int flight_state;           // VF_STRAIGHT, VF_TRANSITION, VF_CIRCLING
	// |specific force| at rest on the ground (m/s^2): 1 g as the
	// (possibly uncalibrated) accelerometer shows it
	float g_ref, g_ref_lp, g_ref_time;
	unsigned long align_waits;  // alignment postponed (accelerating / turning)
	unsigned long restarts;     // restarts after divergence
	float run_t;            // time since the attitude was initialised (s)

	// --- Kalman filter ---
	double x[VF_NX];
	double P[VF_NX][VF_NX];
	bool kf_init;
	bool airspeed_valid;
	int reject_count[5];    // consecutive gated measurements (static, tek, dynamic, gnss vz, gnss v)

	// --- filtered IMU signals ---
	float f_lp1[3], f_slow[3];  // specific force, low pass stage 1 and 2 (m/s^2)
	float w_lp1[3], w_slow[3];  // angular rate, low pass stage 1 and 2 (rad/s)
	float fz_aoa[2];            // f_z for the angle of attack, two stages
	float in_lp[2][3];       // two stage low pass of acc_up, acc_x, acc_n
	bool lp_init;

	// --- last inputs ---
	float acc_up;           // vertical acceleration (m/s^2, up)
	float acc_x;            // acceleration along the flight path (m/s^2)
	float alpha;            // estimated angle of attack (rad), without the offset da
	float acc_n;            // d acc_x / d alpha: inertial acceleration normal to the path (m/s^2)
	float rho;              // air density (kg/m^3)
	float t_air;            // outside air temperature (K) for rho, 0: standard lapse

	// --- outputs ---
	float te_vario;         // m/s (after output low pass)
	float te_lp1;           // output low pass, first stage
	float te_vario_raw;     // m/s
	float vz;               // m/s, not compensated
	// vertical air mass motion (m/s, up) as the 3D wind triangle gives it:
	// climb of the aircraft minus the vertical part of its air velocity
	// (TAS along body X turned by the angle of attack, rotated with the
	// attitude). Independent of the polar and of the TEK probe.
	float w_air;            // after the output low pass
	float w_air_raw, w_air_lp1;
	float roll, pitch;      // rad

	// --- GNSS aided attitude (vf_update_gnss_velocity) ---
	// integral of the specific force in NED (m/s), with its time: the
	// velocity change of the receiver over a window minus this integral is
	// gravity, independent of the airspeed and of gusts
	double fint_ned[3];
	double fint_t[64], fint_hist[64][3];
	int fint_pos, fint_n;
	double gv_t[16], gv_hist[16][3];  // receiver velocities NED and times (run_t)
	int gv_pos, gv_n;
	float gnss_e[3];        // attitude correction from the receiver (body frame)
	float gnss_e_age;       // s since it was computed; used while below 0.5 s
	float gnss_window;      // s, window of the velocity difference
	unsigned long gnss_att_used;

	// --- sensor checks ---
	float last_f[3], last_w[3];
	int same_f, same_w;     // identical inputs in a row
	bool imu_stuck;         // the IMU delivers the same values again and again

	// --- supervision against the classic vario (vf_supervise) ---
	bool released;          // te_vario may be sent
	float sup_fast, sup_slow;  // low passed difference to the classic vario (m/s)
	float sup_agree;        // s of agreement in a row (before the release)
	unsigned long sup_trips;   // restarts because of a lasting difference
	bool sup_off;           // too many: the fusion vario is not sent any more
} t_vario_fusion;

void vf_init(t_vario_fusion *vf);

// IMU step: mean specific force (m/s^2) and angular rate (rad/s, bias
// corrected as far as known) in the body frame over dt seconds. dt must be the
// time covered by the samples (number of samples / sample rate), not the
// time between calls, or the attitude drifts when the panel vibrates.
// start again: new alignment, new vertical filter (keeps parameters)
void vf_restart(t_vario_fusion *vf);

void vf_predict(t_vario_fusion *vf, const float f_body[3], const float gyro_body[3], float dt);

// pressure measurements in Pa
void vf_update_static(t_vario_fusion *vf, float p_static);
void vf_update_tek(t_vario_fusion *vf, float p_tek);
void vf_update_dynamic(t_vario_fusion *vf, float q);

// GNSS vertical velocity (m/s, up) of an own receiver, latency (s): its
// age when it arrives, sigma (m/s). Corrects the climb state together
// with the pressures.
void vf_update_gnss_vz(t_vario_fusion *vf, float vz_up, float latency, float sigma);

// airspeed from an own receiver (m/s): GNSS velocity minus the mean wind.
// Unlike the pitot it does not follow horizontal gusts, so the energy
// term of the TE vario stays free of gust energy (as the GNSS/INS vario of
// Larus). latency (s), sigma (m/s).
void vf_update_gnss_airspeed(t_vario_fusion *vf, float v, float latency, float sigma);

// receiver velocity NED (m/s), latency (s), at 5 Hz or more: the attitude
// is corrected with gravity from the velocity change instead of the
// airspeed model (as the Larus AHRS with GNSS acceleration). heading: true
// heading (rad, heading_wind.h): the attitude here has no heading of its
// own, and while circling the horizontal acceleration (8 m/s^2 at 40 deg
// bank) turns a heading error into a roll error.
void vf_update_gnss_velocity(t_vario_fusion *vf, const float v_ned[3], float latency, float heading);

/*
 * Supervision with the classic vario (Kalman filter on the TEK pressure,
 * independent of the IMU), called with its value every dt seconds:
 * - te_vario is released only after both agreed for some seconds. After an
 *   alignment in flight the filter needs up to 20 s to settle and may be
 *   wrong by several m/s meanwhile.
 * - a lasting difference restarts the fusion (returns 1); after
 *   VF_SUP_MAX_TRIPS restarts the fusion vario stays off (sup_off).
 * Send te_vario only while vf->released.
 */
#define VF_SUP_MAX_TRIPS 3
int vf_supervise(t_vario_fusion *vf, float te_classic, float dt);

// pressure altitude in the standard atmosphere (m)
float vf_pressure_altitude(float p);
