/*
	sensord - Sensor Interface for XCSoar Glide Computer - http://www.openvario.org/
    Copyright (C) 2014-2026  The openvario project
    A detailed list of copyright holders can be found in the file "AUTHORS"

    The circling state (turn rate limits, 10 s hysteresis) and the gyro bias
    integration in straight flight only follow the Larus flight sensor,
    larus-breeze/sw_algorithms_lib (commit ff3db42), NAV_Algorithms/AHRS.cpp
    and NAV_tuning_parameters.h, Copyright 2021 Dr. Klaus Schaefer, GNU
    General Public License, version 3 or (at your option) any later version.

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

#include "vario_fusion.h"

#include <math.h>
#include <string.h>

#define G 9.80665

// below this dynamic pressure the aircraft is considered on the ground
// (about 25 km/h) and the airspeed is not used
#define Q_MIN_PA 30.0f

// innovation gate (sigma) and how many rejected measurements in a row are
// tolerated before the gate is ignored (to recover from a wrong state)
#define GATE_SIGMA 6.0
#define GATE_MAX_REJECT 40

// initial attitude from the mean specific force over this time (s), then a
// fast alignment phase with a higher correction gain
#define INIT_TIME 0.5f
#define ALIGN_TIME 5.0f
#define ALIGN_KP 1.0f

// initial alignment only without acceleration (|f| = g) and rotation
#define ALIGN_G_TOL 0.04
#define G_REF_RATE_MAX (1.0 * M_PI / 180.0)   // at rest
#define G_REF_MAX_DEV 0.25
#define G_REF_TAU 1.0

// a vertical speed beyond this means the filter diverged (a winch launch
// reaches 20 to 25 m/s)
#define DIVERGED_MS 40.0

// identical IMU values in a row: the sensor is stuck (noise never repeats)
#define STUCK_N 20

// supervision against the classic vario
#define SUP_FAST_TAU 3.0f      // s
#define SUP_AGREE_MS 1.0f      // m/s: fast difference below = agreement
#define SUP_AGREE_TIME 5.0f    // s of agreement before the release
#define SUP_SLOW_TAU 30.0f     // s
#define SUP_LIMIT_MS 3.0f      // m/s: slow difference above = fault (normal: below 1)
#define ALIGN_RATE_MAX (3.0 * M_PI / 180.0)
// started in flight (airspeed above): steady for this long, speed change
// below ALIGN_DV_MAX (0.03 g -> < 2 deg pitch error)
#define ALIGN_FLYING_MS 15.0
#define ALIGN_FLIGHT_TIME 3.0f
#define ALIGN_DV_MAX 0.3

// largest angular rate (rad/s) at which the gyro bias is learned
#define BIAS_RATE_MAX (3.0 * M_PI / 180.0)
// circling state, values from Larus NAV_tuning_parameters.h
#define CIRCLE_LIMIT 10.0          // s into / out of circling
#define HIGH_TURN_RATE (4.0 * M_PI / 180.0)
#define LOW_TURN_RATE (0.5 * M_PI / 180.0)
#define TURN_RATE_TAU 0.5          // s

// limit of the angle of attack offset (rad)
#define DA_MAX 0.26

enum { XH = 0, XVZ, XBZ, XV, XBX, XDA };

void vf_init(t_vario_fusion *vf)
{
	memset(vf, 0, sizeof(*vf));
	vf->align_v0 = -1.0;
	vf->g_ref = (float)G;

	vf->ahrs_kp = 0.15f;
	vf->gnss_window = 0.5f;
	vf->gnss_e_age = 1.0f;
	vf->ahrs_ki = 0.01f;
	vf->sig_acc_up = 0.3f;
	vf->sig_bz = 0.02f;
	vf->sig_acc_x = 0.3f;
	vf->sig_bx = 0.01f;
	vf->sig_da = 0.0005f;
	vf->aoa_offset = 0.0f;
	vf->sig_da0 = 0.15f;
	vf->sig_h_static = 0.15f;
	vf->sig_h_tek = 1.0f;
	vf->sig_q = 0.5f;
	vf->sig_v_min = 0.05f;
	vf->tek_factor = 1.0f;
	vf->aoa_coeff = 6.0f;
	vf->use_tek = true;
	vf->out_tau = 0.5f;
	vf->att_fc = 3.0f;
	vf->aoa_fc = 10.0f;
	vf->input_fc = 30.0f;

	vf->quat[0] = 1.0;
	vf->rho = 1.225f;
}

float vf_pressure_altitude(float p)
{
	return 44330.77f * (1.0f - powf(p / 101325.0f, 0.190263f));
}

// rotation matrix body -> NED from the quaternion
static void quat_to_dcm(const double q[4], double R[3][3])
{
	double w = q[0], x = q[1], y = q[2], z = q[3];

	R[0][0] = 1 - 2 * (y * y + z * z);
	R[0][1] = 2 * (x * y - w * z);
	R[0][2] = 2 * (x * z + w * y);
	R[1][0] = 2 * (x * y + w * z);
	R[1][1] = 1 - 2 * (x * x + z * z);
	R[1][2] = 2 * (y * z - w * x);
	R[2][0] = 2 * (x * z - w * y);
	R[2][1] = 2 * (y * z + w * x);
	R[2][2] = 1 - 2 * (x * x + y * y);
}

static void ahrs_init_from_acc(t_vario_fusion *vf, const float f[3])
{
	// at rest the accelerometer measures -gravity
	double gx = -f[0], gy = -f[1], gz = -f[2];
	double n = sqrt(gx * gx + gy * gy + gz * gz);
	double roll, pitch, cr, sr, cp, sp;

	if (n < 1e-3)
		return;
	pitch = asin(fmax(-1.0, fmin(1.0, -gx / n)));
	roll = atan2(gy, gz);

	cr = cos(roll / 2); sr = sin(roll / 2);
	cp = cos(pitch / 2); sp = sin(pitch / 2);
	// yaw = 0
	vf->quat[0] = cr * cp;
	vf->quat[1] = sr * cp;
	vf->quat[2] = cr * sp;
	vf->quat[3] = -sr * sp;
	vf->ahrs_init = true;
}

/*
 * f, gyro: full rate (the gyro integration must follow every motion of the
 * sensor, including panel vibration, so the specific force is rotated into
 * the earth frame correctly).
 * fs, ws: slow aircraft motion for the gravity reference; a vibrating panel
 * would otherwise produce huge centripetal terms (v * omega).
 */
static void ahrs_update(t_vario_fusion *vf, const float fs[3], const float ws[3], const float gyro[3], float dt)
{
	const float *f = fs;
	double R[3][3];
	double w[3], e[3] = {0, 0, 0};
	double gm[3], n, *q = vf->quat;
	double kp;
	bool learn_bias;
	int k;

	quat_to_dcm(q, R);

	// measured gravity in the body frame: g = a - f, with the inertial
	// acceleration of a coordinated flight (no sideslip)
	gm[0] = -f[0];
	gm[1] = -f[1];
	gm[2] = -f[2];
	if (vf->airspeed_valid) {
		// velocity along (cos a, 0, sin a) in the body frame:
		// a = dv/dt * e_v + w x (v * e_v)
		double v = vf->x[XV];
		double vdot = vf->acc_x - vf->x[XBX] + vf->x[XDA] * vf->acc_n;
		double ca = cos(vf->alpha + vf->x[XDA]), sa = sin(vf->alpha + vf->x[XDA]);

		gm[0] += vdot * ca + v * ws[1] * sa;
		gm[1] += v * (ws[2] * ca - ws[0] * sa);
		gm[2] += vdot * sa - v * ws[1] * ca;
	}
	n = sqrt(gm[0] * gm[0] + gm[1] * gm[1] + gm[2] * gm[2]);

	if (vf->gnss_e_age < 0.5f) {
		// gravity from the receiver (vf_update_gnss_velocity)
		for (k = 0; k < 3; k++)
			e[k] = vf->gnss_e[k];
		vf->gnss_e_age += dt;
	} else if (fabs(n - vf->g_ref) < 0.2 * G) {
		// only trust it if it looks like gravity
		double d[3] = { gm[0] / n, gm[1] / n, gm[2] / n };
		// estimated down direction in the body frame
		double de[3] = { R[2][0], R[2][1], R[2][2] };

		e[0] = d[1] * de[2] - d[2] * de[1];
		e[1] = d[2] * de[0] - d[0] * de[2];
		e[2] = d[0] * de[1] - d[1] * de[0];
	}

	// circling state (after Larus AHRS_type::update_circling_state): turn
	// rate about the vertical, low pass, with a 10 s hysteresis counter
	{
		double r = R[2][0] * (ws[0] - vf->gyro_bias[0]) + R[2][1] * (ws[1] - vf->gyro_bias[1]) +
			   R[2][2] * (ws[2] - vf->gyro_bias[2]);
		double ra;

		vf->turn_rate_lp += (float)((r - vf->turn_rate_lp) * dt / (TURN_RATE_TAU + dt));
		ra = fabs(vf->turn_rate_lp);
		if (ra > HIGH_TURN_RATE && vf->circling_counter < CIRCLE_LIMIT)
			vf->circling_counter = (float)fmin(CIRCLE_LIMIT, vf->circling_counter + dt);
		if (ra < LOW_TURN_RATE && vf->circling_counter > 0)
			vf->circling_counter = (float)fmax(0.0, vf->circling_counter - dt);
		vf->flight_state = vf->circling_counter <= 0 ? VF_STRAIGHT :
			vf->circling_counter >= CIRCLE_LIMIT ? VF_CIRCLING : VF_TRANSITION;
	}

	kp = vf->run_t < ALIGN_TIME ? ALIGN_KP : vf->ahrs_kp;
	// gyro bias only in calm straight flight: in turns the gravity reference
	// has small systematic errors that the integrator would collect as bias
	// (several degrees of attitude error after circling)
	{
		double r0 = ws[0] - vf->gyro_bias[0], r1 = ws[1] - vf->gyro_bias[1], r2 = ws[2] - vf->gyro_bias[2];
		learn_bias = vf->run_t >= ALIGN_TIME && sqrt(r0 * r0 + r1 * r1 + r2 * r2) < BIAS_RATE_MAX &&
			vf->flight_state == VF_STRAIGHT;
	}
	for (k = 0; k < 3; k++) {
		if (learn_bias)
			vf->gyro_bias[k] -= vf->ahrs_ki * e[k] * dt;
		w[k] = gyro[k] - vf->gyro_bias[k] + kp * e[k];
	}

	// q += 0.5 * q x (0, w) * dt
	{
		double dq0 = -q[1] * w[0] - q[2] * w[1] - q[3] * w[2];
		double dq1 =  q[0] * w[0] + q[2] * w[2] - q[3] * w[1];
		double dq2 =  q[0] * w[1] - q[1] * w[2] + q[3] * w[0];
		double dq3 =  q[0] * w[2] + q[1] * w[1] - q[2] * w[0];

		q[0] += 0.5 * dq0 * dt;
		q[1] += 0.5 * dq1 * dt;
		q[2] += 0.5 * dq2 * dt;
		q[3] += 0.5 * dq3 * dt;
		n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
		for (k = 0; k < 4; k++)
			q[k] /= n;
	}
}

static void kf_predict(t_vario_fusion *vf, float dt)
{
	double *x = vf->x;
	double (*P)[VF_NX] = vf->P;
	double F[VF_NX][VF_NX] = {{0}};
	double FP[VF_NX][VF_NX];
	double au = vf->acc_up - x[XBZ];
	double ax = vf->acc_x - x[XBX] + x[XDA] * vf->acc_n;
	double dt2 = dt * dt;
	double sa2 = vf->sig_acc_up * vf->sig_acc_up;
	int i, j, k;

	x[XH] += x[XVZ] * dt + 0.5 * au * dt2;
	x[XVZ] += au * dt;
	if (vf->airspeed_valid)
		x[XV] += ax * dt;

	for (i = 0; i < VF_NX; i++)
		F[i][i] = 1.0;
	F[XH][XVZ] = dt;
	F[XH][XBZ] = -0.5 * dt2;
	F[XVZ][XBZ] = -dt;
	if (vf->airspeed_valid) {
		F[XV][XBX] = -dt;
		F[XV][XDA] = vf->acc_n * dt;
	}

	for (i = 0; i < VF_NX; i++)
		for (j = 0; j < VF_NX; j++) {
			double s = 0;
			for (k = 0; k < VF_NX; k++)
				s += F[i][k] * P[k][j];
			FP[i][j] = s;
		}
	for (i = 0; i < VF_NX; i++)
		for (j = 0; j < VF_NX; j++) {
			double s = 0;
			for (k = 0; k < VF_NX; k++)
				s += FP[i][k] * F[j][k];
			P[i][j] = s;
		}

	P[XH][XH] += sa2 * dt2 * dt2 / 4;
	P[XH][XVZ] += sa2 * dt2 * dt / 2;
	P[XVZ][XH] += sa2 * dt2 * dt / 2;
	P[XVZ][XVZ] += sa2 * dt2;
	P[XBZ][XBZ] += vf->sig_bz * vf->sig_bz * dt;
	P[XV][XV] += vf->sig_acc_x * vf->sig_acc_x * dt2;
	P[XBX][XBX] += vf->sig_bx * vf->sig_bx * dt;
	P[XDA][XDA] += vf->sig_da * vf->sig_da * dt;
}

// scalar measurement update; returns 0 if applied, 1 if rejected
static int kf_update(t_vario_fusion *vf, const double H[VF_NX], double y, double r, int gate)
{
	double (*P)[VF_NX] = vf->P;
	double PH[VF_NX], K[VF_NX], S = r;
	double Pn[VF_NX][VF_NX];
	int i, j;

	for (i = 0; i < VF_NX; i++) {
		PH[i] = 0;
		for (j = 0; j < VF_NX; j++)
			PH[i] += P[i][j] * H[j];
		S += H[i] * PH[i];
	}

	if (y * y > GATE_SIGMA * GATE_SIGMA * S) {
		if (++vf->reject_count[gate] < GATE_MAX_REJECT)
			return 1;
	}
	vf->reject_count[gate] = 0;

	for (i = 0; i < VF_NX; i++) {
		K[i] = PH[i] / S;
		vf->x[i] += K[i] * y;
	}
	if (vf->x[XDA] > DA_MAX) vf->x[XDA] = DA_MAX;
	if (vf->x[XDA] < -DA_MAX) vf->x[XDA] = -DA_MAX;
	// P = P - K (H P), symmetrised
	for (i = 0; i < VF_NX; i++)
		for (j = 0; j < VF_NX; j++)
			Pn[i][j] = P[i][j] - K[i] * PH[j];
	for (i = 0; i < VF_NX; i++)
		for (j = 0; j < VF_NX; j++)
			P[i][j] = 0.5 * (Pn[i][j] + Pn[j][i]);
	return 0;
}

static void compute_output(t_vario_fusion *vf, float dt)
{
	float te = vf->x[XVZ];

	if (vf->airspeed_valid)
		te += vf->x[XV] * (vf->acc_x - vf->x[XBX] + vf->x[XDA] * vf->acc_n) / G;

	vf->te_vario_raw = te;
	vf->vz = vf->x[XVZ];
	{
		double R[3][3], a = vf->alpha + vf->x[XDA];
		double v = vf->airspeed_valid ? vf->x[XV] : 0.0;
		// down component of the air velocity v * (cos a, 0, sin a)
		quat_to_dcm(vf->quat, R);
		vf->w_air_raw = (float)(vf->x[XVZ] + v * (R[2][0] * cos(a) + R[2][2] * sin(a)));
	}
	if (vf->out_tau > 0.0f) {
		// two first order stages: same delay as one stage of out_tau, but
		// much stronger damping of panel vibration
		float c = dt / (0.5f * vf->out_tau + dt);

		vf->te_lp1 += (te - vf->te_lp1) * c;
		vf->te_vario += (vf->te_lp1 - vf->te_vario) * c;
		vf->w_air_lp1 += (vf->w_air_raw - vf->w_air_lp1) * c;
		vf->w_air += (vf->w_air_lp1 - vf->w_air) * c;
	} else {
		vf->te_vario = te;
		vf->w_air = vf->w_air_raw;
	}
}

void vf_restart(t_vario_fusion *vf)
{
	int k;

	vf->ahrs_init = false;
	vf->kf_init = false;
	vf->lp_init = false;
	vf->init_t = 0;
	vf->run_t = 0;
	vf->align_v0 = -1.0;
	for (k = 0; k < 3; k++) {
		vf->init_f[k] = vf->init_w[k] = 0.0;
		if (!isfinite(vf->gyro_bias[k]) || fabs(vf->gyro_bias[k]) > 0.2)
			vf->gyro_bias[k] = 0.0f;
	}
	vf->te_vario = vf->te_lp1 = vf->te_vario_raw = 0.0f;
	vf->fint_n = vf->gv_n = 0;
	vf->gnss_e_age = 1.0f;
	vf->released = false;
	vf->sup_fast = vf->sup_slow = vf->sup_agree = 0.0f;
	vf->restarts++;
}

int vf_supervise(t_vario_fusion *vf, float te_classic, float dt)
{
	float d;

	if (!vf->kf_init || !isfinite(te_classic)) {
		vf->released = false;
		vf->sup_fast = vf->sup_slow = vf->sup_agree = 0.0f;
		return 0;
	}
	d = vf->te_vario - te_classic;
	vf->sup_fast += (d - vf->sup_fast) * dt / (SUP_FAST_TAU + dt);
	vf->sup_slow += (d - vf->sup_slow) * dt / (SUP_SLOW_TAU + dt);

	if (!vf->released) {
		vf->sup_agree = fabsf(vf->sup_fast) < SUP_AGREE_MS ? vf->sup_agree + dt : 0.0f;
		if (vf->sup_agree >= SUP_AGREE_TIME && !vf->sup_off) {
			vf->released = true;
			vf->sup_slow = vf->sup_fast;
		}
		return 0;
	}
	if (fabsf(vf->sup_slow) > SUP_LIMIT_MS) {
		vf_restart(vf);
		if (++vf->sup_trips >= VF_SUP_MAX_TRIPS)
			vf->sup_off = true;
		return 1;
	}
	return 0;
}

void vf_predict(t_vario_fusion *vf, const float f_body[3], const float gyro_body[3], float dt)
{
	double R[3][3];

	if (dt <= 0.0f || dt > 0.5f)
		dt = 0.0125f;

	// a stuck sensor repeats its values exactly; a working one never does
	vf->same_f = memcmp(f_body, vf->last_f, sizeof(vf->last_f)) == 0 ? vf->same_f + 1 : 0;
	vf->same_w = memcmp(gyro_body, vf->last_w, sizeof(vf->last_w)) == 0 ? vf->same_w + 1 : 0;
	memcpy(vf->last_f, f_body, sizeof(vf->last_f));
	memcpy(vf->last_w, gyro_body, sizeof(vf->last_w));
	if (vf->same_f >= STUCK_N || vf->same_w >= STUCK_N) {
		if (!vf->imu_stuck) {
			vf->imu_stuck = true;
			vf_restart(vf);
		}
		return;
	}
	vf->imu_stuck = false;

	// what the accelerometer shows as 1 g: on the ground at rest. An
	// uncalibrated MPU-9150 may be off by 15 % (offsets up to 150 mg),
	// the alignment checks compare with this value
	if (!vf->airspeed_valid) {
		double n = sqrt((double)f_body[0] * f_body[0] + (double)f_body[1] * f_body[1] + (double)f_body[2] * f_body[2]);
		double w = sqrt((double)(gyro_body[0] - vf->gyro_bias[0]) * (gyro_body[0] - vf->gyro_bias[0]) +
				(double)(gyro_body[1] - vf->gyro_bias[1]) * (gyro_body[1] - vf->gyro_bias[1]) +
				(double)(gyro_body[2] - vf->gyro_bias[2]) * (gyro_body[2] - vf->gyro_bias[2]));

		if (w < G_REF_RATE_MAX && fabs(n - G) < G_REF_MAX_DEV * G) {
			vf->g_ref_time += dt;
			vf->g_ref_lp += (n - vf->g_ref_lp) * dt / (G_REF_TAU + dt);
			if (vf->g_ref_time < dt * 1.5)
				vf->g_ref_lp = (float)n;
			if (vf->g_ref_time > 3 * G_REF_TAU)
				vf->g_ref = vf->g_ref_lp;
		} else {
			vf->g_ref_time = 0;
		}
	}

	if (!vf->ahrs_init) {
		// average first: a vibrating panel makes single samples useless
		int k;
		for (k = 0; k < 3; k++) {
			vf->init_f[k] += f_body[k] * dt;
			vf->init_w[k] += (gyro_body[k] - vf->gyro_bias[k]) * dt;
		}
		vf->init_t += dt;
		if (vf->init_t >= INIT_TIME) {
			float fm[3];
			double n, w;
			for (k = 0; k < 3; k++)
				fm[k] = vf->init_f[k] / vf->init_t;
			n = sqrt((double)fm[0] * fm[0] + (double)fm[1] * fm[1] + (double)fm[2] * fm[2]);
			w = sqrt(vf->init_w[0] * vf->init_w[0] + vf->init_w[1] * vf->init_w[1] +
				 vf->init_w[2] * vf->init_w[2]) / vf->init_t;
			/*
			 * The attitude from the accelerometer is only right without
			 * acceleration: on the ground or in straight flight. Started in
			 * a turn (sensord restarted in flight) wait for straight flight.
			 */
			bool flying = vf->align_v > ALIGN_FLYING_MS;
			double dv = fabs(vf->align_v - vf->align_v0) / vf->init_t;

			// in flight: longer window, also no speed change (a pull-up
			// or push-over looks like a pitch angle to the accelerometer)
			if (flying && vf->init_t < ALIGN_FLIGHT_TIME)
				return;
			if (fabs(n - vf->g_ref) < ALIGN_G_TOL * G && w < ALIGN_RATE_MAX &&
			    (!flying || dv < ALIGN_DV_MAX)) {
				ahrs_init_from_acc(vf, fm);
				vf->run_t = 0;
			} else {
				vf->align_waits++;
				vf->init_t = 0;
				vf->align_v0 = -1.0;
				for (k = 0; k < 3; k++)
					vf->init_f[k] = vf->init_w[k] = 0.0;
			}
		}
		return;
	}
	vf->run_t += dt;

	// aircraft motion without panel vibration: two stage low pass at att_fc
	{
		float c = dt / (1.0f / (2 * (float)M_PI * vf->att_fc) + dt);
		int k;

		for (k = 0; k < 3; k++) {
			if (!vf->lp_init) {
				vf->f_lp1[k] = vf->f_slow[k] = f_body[k];
				vf->w_lp1[k] = vf->w_slow[k] = gyro_body[k];
			}
			vf->f_lp1[k] += c * (f_body[k] - vf->f_lp1[k]);
			vf->f_slow[k] += c * (vf->f_lp1[k] - vf->f_slow[k]);
			vf->w_lp1[k] += c * (gyro_body[k] - vf->w_lp1[k]);
			vf->w_slow[k] += c * (vf->w_lp1[k] - vf->w_slow[k]);
		}
	}

	ahrs_update(vf, vf->f_slow, vf->w_slow, gyro_body, dt);
	quat_to_dcm(vf->quat, R);

	// integral of the specific force in NED for the GNSS aided attitude
	{
		int k, j;
		for (k = 0; k < 3; k++)
			for (j = 0; j < 3; j++)
				vf->fint_ned[k] += R[k][j] * f_body[j] * dt;
		vf->fint_pos = (vf->fint_pos + 1) % 64;
		vf->fint_t[vf->fint_pos] = vf->run_t;
		for (k = 0; k < 3; k++)
			vf->fint_hist[vf->fint_pos][k] = vf->fint_ned[k];
		if (vf->fint_n < 64)
			vf->fint_n++;
	}

	// angle of attack from lift coefficient: alpha = m * n * g / (q S CLa)
	// (constant offsets are learned in the state da); load factor from f_z
	// low passed at aoa_fc: it has to follow a pull-up within a few 10 ms
	{
		double c = dt / (1.0 / (2 * M_PI * vf->aoa_fc) + dt);

		if (!vf->lp_init)
			vf->fz_aoa[0] = vf->fz_aoa[1] = f_body[2];
		vf->fz_aoa[0] += c * (f_body[2] - vf->fz_aoa[0]);
		vf->fz_aoa[1] += c * (vf->fz_aoa[0] - vf->fz_aoa[1]);
	}
	vf->alpha = 0.0f;
	if (vf->airspeed_valid) {
		double q = 0.5 * vf->rho * vf->x[XV] * vf->x[XV];
		vf->alpha = fmax(-0.3, fmin(0.3, vf->aoa_coeff * -vf->fz_aoa[1] / q));
	}

	// vertical acceleration (up) and acceleration along the flight path
	// (a = f + g projected on the velocity direction (cos a, 0, sin a)),
	// computed at full rate with the current attitude, then low pass
	// filtered in the earth/path frame where panel vibration is a pure
	// alternating signal
	{
		double ax = f_body[0] + R[2][0] * G;   // inertial acceleration, body X
		double az = f_body[2] + R[2][2] * G;   // inertial acceleration, body Z
		double a = vf->alpha + (vf->kf_init ? vf->x[XDA] : 0.0);
		double raw[3], c;
		int k;

		raw[0] = -(R[2][0] * f_body[0] + R[2][1] * f_body[1] + R[2][2] * f_body[2] + G);
		// the offset da is applied linearly in the filter:
		// acc_path(alpha + da) ~ acc_x + da * acc_n
		raw[2] = az * cos(a) - ax * sin(a);
		raw[1] = ax * cos(a) + az * sin(a) - vf->x[XDA] * raw[2];

		c = dt / (1.0 / (2 * M_PI * vf->input_fc) + dt);
		for (k = 0; k < 3; k++) {
			if (!vf->lp_init)
				vf->in_lp[0][k] = vf->in_lp[1][k] = raw[k];
			vf->in_lp[0][k] += c * (raw[k] - vf->in_lp[0][k]);
			vf->in_lp[1][k] += c * (vf->in_lp[0][k] - vf->in_lp[1][k]);
		}
		vf->lp_init = true;
		vf->acc_up = vf->in_lp[1][0];
		vf->acc_x = vf->in_lp[1][1];
		// acc_n multiplies the offset da: from the vibration free signals,
		// otherwise the filter mistakes vibration for information on da
		{
			double sx = vf->f_slow[0] + R[2][0] * G;
			double sz = vf->f_slow[2] + R[2][2] * G;
			vf->acc_n = sz * cos(a) - sx * sin(a);
		}
		vf->acc_x += vf->x[XDA] * (raw[2] - vf->acc_n);
	}

	vf->roll = atan2(R[2][1], R[2][2]);
	vf->pitch = asin(fmax(-1.0, fmin(1.0, -R[2][0])));

	if (vf->kf_init) {
		kf_predict(vf, dt);
		compute_output(vf, dt);

		// safety net: never send nonsense, start again (the Kalman vario
		// is used meanwhile)
		if (!isfinite(vf->te_vario) || !isfinite(vf->x[XVZ]) ||
		    fabs(vf->te_vario) > DIVERGED_MS || fabs(vf->x[XVZ]) > DIVERGED_MS ||
		    !isfinite(vf->roll) || !isfinite(vf->pitch))
			vf_restart(vf);
	}
}

void vf_update_static(t_vario_fusion *vf, float p_static)
{
	double h = vf_pressure_altitude(p_static);
	double H[VF_NX] = { 1, 0, 0, 0, 0 };
	double t;
	int i, j;

	if (p_static < 10000.0f || p_static > 120000.0f)
		return;

	// density from the static pressure and the outside air temperature,
	// standard temperature lapse without a temperature sensor
	t = vf->t_air > 200.0f ? vf->t_air : 288.15 - 0.0065 * h;
	vf->rho = p_static / (287.05 * t);

	if (!vf->kf_init) {
		// the vertical channel needs the attitude
		if (!vf->ahrs_init)
			return;
		memset(vf->x, 0, sizeof(vf->x));
		for (i = 0; i < VF_NX; i++)
			for (j = 0; j < VF_NX; j++)
				vf->P[i][j] = 0;
		vf->x[XH] = h;
		vf->P[XH][XH] = 1.0;
		vf->P[XVZ][XVZ] = 1.0;
		vf->P[XBZ][XBZ] = 0.25;
		vf->P[XV][XV] = 100.0;
		vf->P[XBX][XBX] = 1.0;
		vf->x[XDA] = vf->aoa_offset;
		vf->P[XDA][XDA] = vf->sig_da0 * vf->sig_da0;
		vf->kf_init = true;
		return;
	}

	kf_update(vf, H, h - vf->x[XH], vf->sig_h_static * vf->sig_h_static, 0);
}

void vf_update_tek(t_vario_fusion *vf, float p_tek)
{
	double k = vf->tek_factor;
	double v, H[VF_NX] = { 1, 0, 0, 0, 0 };
	double pred;

	if (!vf->kf_init || !vf->use_tek)
		return;
	if (p_tek < 10000.0f || p_tek > 120000.0f)
		return;

	// TEK pressure = p_static - k * q -> energy altitude h + k * v^2 / 2g
	v = vf->airspeed_valid ? vf->x[XV] : 0.0;
	pred = vf->x[XH] + k * v * v / (2 * G);
	H[XV] = k * v / G;

	kf_update(vf, H, vf_pressure_altitude(p_tek) - pred, vf->sig_h_tek * vf->sig_h_tek, 1);
}

void vf_update_gnss_vz(t_vario_fusion *vf, float vz_up, float latency, float sigma)
{
	double H[VF_NX] = { 0, 1, latency, 0, 0 };
	double au;

	if (!vf->kf_init)
		return;
	// the receiver saw the climb of latency seconds ago
	au = vf->acc_up - vf->x[XBZ];
	kf_update(vf, H, vz_up - (vf->x[XVZ] - au * latency), sigma * sigma, 3);
}

void vf_update_gnss_airspeed(t_vario_fusion *vf, float v, float latency, float sigma)
{
	double H[VF_NX] = { 0, 0, 0, 1, latency, 0 };
	double ax;

	if (!vf->kf_init || !vf->airspeed_valid)
		return;
	ax = vf->acc_x - vf->x[XBX] + vf->x[XDA] * vf->acc_n;
	H[XDA] = -vf->acc_n * latency;
	kf_update(vf, H, v - (vf->x[XV] - ax * latency), sigma * sigma, 4);
}

/* integral of the specific force at time t (linear between stored steps) */
static bool fint_at(const t_vario_fusion *vf, double t, double out[3])
{
	int i, k, p = vf->fint_pos;

	for (i = 0; i < vf->fint_n - 1; i++) {
		int q = (p - 1 + 64) % 64;
		if (vf->fint_t[q] <= t && t <= vf->fint_t[p]) {
			double d = vf->fint_t[p] - vf->fint_t[q];
			double u = d > 0 ? (t - vf->fint_t[q]) / d : 1.0;
			for (k = 0; k < 3; k++)
				out[k] = vf->fint_hist[q][k] + u * (vf->fint_hist[p][k] - vf->fint_hist[q][k]);
			return true;
		}
		p = q;
	}
	return false;
}

void vf_update_gnss_velocity(t_vario_fusion *vf, const float v_ned[3], float latency, float heading)
{
	double t = vf->run_t - latency, f1[3], f0[3], g[3], n, R[3][3], dn[3], en[3];
	double yaw, c, s;
	int k, j, i0 = -1, i;

	if (!vf->ahrs_init || vf->run_t < 5.0f)
		return;
	// the receiver velocity in the azimuth frame of this attitude
	quat_to_dcm(vf->quat, R);
	yaw = atan2(R[1][0], R[0][0]);
	c = cos(yaw - heading);
	s = sin(yaw - heading);
	vf->gv_pos = (vf->gv_pos + 1) % 16;
	vf->gv_t[vf->gv_pos] = t;
	vf->gv_hist[vf->gv_pos][0] = c * v_ned[0] - s * v_ned[1];
	vf->gv_hist[vf->gv_pos][1] = s * v_ned[0] + c * v_ned[1];
	vf->gv_hist[vf->gv_pos][2] = v_ned[2];
	if (vf->gv_n < 16)
		vf->gv_n++;
	// the oldest stored velocity at least one window ago
	for (i = 1; i < vf->gv_n; i++) {
		int p = (vf->gv_pos - i + 16) % 16;
		if (t - vf->gv_t[p] >= vf->gnss_window) {
			i0 = p;
			break;
		}
	}
	if (i0 < 0 || t - vf->gv_t[i0] > 2.0 * vf->gnss_window)
		return;
	if (!fint_at(vf, t, f1) || !fint_at(vf, vf->gv_t[i0], f0))
		return;
	{
		double dt = t - vf->gv_t[i0];
		// gravity = (velocity change - specific force integral) / time
		for (k = 0; k < 3; k++)
			g[k] = ((vf->gv_hist[vf->gv_pos][k] - vf->gv_hist[i0][k]) - (f1[k] - f0[k])) / dt;
	}
	n = sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
	if (fabs(n - G) > 0.2 * G)
		return;
	// measured down direction (NED) x estimated (0, 0, 1), into the body frame
	for (k = 0; k < 3; k++)
		dn[k] = g[k] / n;
	en[0] = dn[1];
	en[1] = -dn[0];
	en[2] = 0.0;
	for (k = 0; k < 3; k++) {
		vf->gnss_e[k] = 0.0f;
		for (j = 0; j < 3; j++)
			vf->gnss_e[k] += (float)(R[j][k] * en[j]);
	}
	vf->gnss_e_age = 0.0f;
	vf->gnss_att_used++;
}

void vf_update_dynamic(t_vario_fusion *vf, float q)
{
	double H[VF_NX] = { 0, 0, 0, 1, 0 };
	double v, sv;

	if (!vf->ahrs_init) {
		// before the alignment: airspeed to detect a start in flight
		double v = q > Q_MIN_PA ? sqrt(2.0 * q / 1.225) : 0.0;
		if (vf->init_t == 0.0f || vf->align_v0 < 0.0)
			vf->align_v0 = v;
		vf->align_v = v;
		return;
	}
	if (!vf->kf_init)
		return;

	if (q < Q_MIN_PA) {
		// on the ground (or sensor problem): no airspeed, TE = vz
		vf->airspeed_valid = false;
		return;
	}

	v = sqrt(2.0 * q / vf->rho);

	if (!vf->airspeed_valid) {
		int i;
		for (i = 0; i < VF_NX; i++)
			vf->P[XV][i] = vf->P[i][XV] = vf->P[XBX][i] = vf->P[i][XBX] = 0;
		vf->x[XV] = v;
		vf->x[XBX] = 0;
		vf->P[XV][XV] = 1.0;
		vf->P[XBX][XBX] = 1.0;
		vf->airspeed_valid = true;
		return;
	}

	sv = vf->sig_q / (vf->rho * v);
	kf_update(vf, H, v - vf->x[XV], sv * sv + vf->sig_v_min * vf->sig_v_min, 2);
}
