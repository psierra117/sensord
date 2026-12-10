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
 * Self calibration of the IMU, stored in a file and applied at the next
 * start. The procedures are taken over from the Larus flight sensor
 * (larus-breeze/sw_algorithms_lib, commit ff3db42, Copyright Dr. Klaus
 * Schaefer, GPL-3.0):
 *
 * 1. Accelerometer offset and gain per axis from six resting positions
 *    (organizer_t::manage_acceleration_calibration): the device is laid on
 *    each of its six sides for a few seconds. Runs automatically whenever
 *    the device rests on the ground; complete after all six positions.
 *    The calibration is in the sensor frame, independent of the mounting.
 *
 * 2. Mounting trim (organizer_t::fine_tune_sensor_orientation): the
 *    residual tilt of the instrument panel. Larus measures the gravity
 *    direction in straight flight on a pilot command; here it is averaged
 *    automatically over calm straight flight (roll and pitch of the
 *    aircraft are taken as zero there). Only with a calibrated
 *    accelerometer: in straight flight an offset looks like a tilt. The
 *    trim belongs to one panel rotation.
 *
 * 2b. sensord: the trim can also be measured on the ground, with the
 *    aircraft in flight attitude (wings level, tail raised until the
 *    reference line of the weighing report is level). That is the
 *    reference: in flight only a roll offset of at most 2 deg is learned
 *    on top of it, the pitch stays as measured (the fuselage pitch in
 *    straight flight depends on the airspeed).
 *
 * Storage: the six position calibration and the ground measurement go to
 * the EEPROM of the sensorboard (written only when one of them is done, see
 * imu_cal_eeprom_encode) and to the file; what is learned automatically
 * (trim in flight, 1 g reference) only to the file. The file names the
 * board it belongs to.
 *
 * Not taken over: the 3D magnetometer calibration (compass_calibrator_3D).
 * It fits against the heading and attitude while circling; with the 1 Hz
 * GNSS of a FLARM this reference is not good enough, the calibrated field
 * made heading and wind worse in the simulation than the hard iron model
 * of heading_wind.c.
 *
 * In addition (sensord): the |specific force| at rest, i.e. 1 g as an
 * uncalibrated accelerometer shows it, for the alignment checks of the
 * fusion after a start in flight.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define IMU_CAL_GROUND_PA 50.0f   // dynamic pressure below: on the ground (about 30 km/h)

// block in the sensorboard EEPROM (24C16, I2C 0x50): after the data of the
// classic sensord, outside the range sensorcal -i clears (0x00..0x7f)
#define IMU_CAL_EEPROM_OFFSET 0x80
#define IMU_CAL_EEPROM_SIZE   64

// result of imu_cal_eeprom_decode
enum { IMU_EE_VALID, IMU_EE_EMPTY, IMU_EE_CORRUPT, IMU_EE_NEWER };

// ground measurement of the mounting (aircraft in flight attitude on the ground)
enum { IMU_GM_IDLE, IMU_GM_MEASURING, IMU_GM_DONE, IMU_GM_FAILED };

typedef struct {
	// --- calibration in use (loaded at start) ---
	bool acc_valid;
	float acc_off[3];       // m/s^2, sensor frame
	float acc_gain[3];      // sensitivity, a_cal = (a - off) / gain
	// stored trims, each for one panel rotation (rad)
	bool gnd_loaded;        // ground measurement (EEPROM / file)
	int gnd_rotation;
	float gnd_roll, gnd_pitch;
	bool ofs_loaded;        // roll offset learned in flight on the ground measurement (file)
	int ofs_rotation;
	float ofs_roll;
	int rotation;           // panel rotation in use, -1 not known yet
	// trim in use
	bool mount_valid;
	bool mount_ground;      // from the ground measurement (plus mount_ofs)
	int mount_rotation;     // panel rotation the trim belongs to
	float mount_roll;       // rad, body = Ry(pitch) Rx(roll) * mapped
	float mount_pitch;      // rad
	float mount_ofs;        // rad, roll offset from flight included in mount_roll
	float mount_m[3][3];
	bool gref_valid;        // 1 g as the accelerometer shows it at rest
	bool gref_loaded;
	int gref_rotation;
	float gref;             // m/s^2
	// magnetometer ground calibration (mag_ground.h), for one panel rotation;
	// only in the file: the cockpit field belongs to the aircraft
	bool mag_loaded;
	bool mag_vertical;      // vertical part known (position known)
	int mag_rotation;
	float mag_bias[3];      // uT, body frame
	float mag_field;        // uT, earth field (mag_vertical) or horizontal field
	// magnetometer model learned in flight (heading filter, mag3d.h), for
	// one panel rotation; only in the file. Start value of the next flight,
	// before the ground calibration; a new ground calibration replaces it.
	bool magfl_loaded;
	int magfl_rotation;
	float magfl_bias[3];    // uT, cockpit field left after the 3D calibration
	float magfl_field;      // uT, earth field
	float magfl_dm;         // rad, heading offset
	bool magfl_3d;          // 3D calibration (raw -> calibrated field)
	float magfl_p[12];

	// --- sensorboard (EEPROM) ---
	bool board_present;     // EEPROM block can be used (read and written)
	uint32_t board_id;      // 0: none yet (made at the first write)
	uint16_t board_seq;     // write counter of the block
	bool board_dirty;       // six sides or ground measurement changed: write the block
	bool file_board_known;  // the file names a board
	uint32_t file_board_id;
	uint16_t file_board_seq;   // block write the file was saved after

	// --- learners ---
	bool learn;             // automatic calibration enabled
	char msg[240];          // last message (status)
	// accelerometer, six positions
	bool acc_armed;         // started by command (also without learn)
	bool acc_complete;      // six positions done in this session
	int acc_seen;           // position the device lies in now, -1 none
	int acc_position;       // position in progress, -1 none
	float acc_still;        // s resting in this position
	double acc_sum[3];
	double acc_sum_n;
	unsigned acc_done;      // bit mask of the six positions
	float acc_mean[6][3];   // m/s^2, mean of all axes per position
	// mounting trim
	float mount_f_lp[3], mount_w_lp[3];
	float mount_steady;     // s calm straight flight in a row
	float mount_settle;     // s to wait after a new roll offset
	double mount_sum_roll, mount_time;
	double mount_saved_at;  // mount_time of the last result
	// ground measurement of the mounting
	int gm_state;
	float gm_still, gm_total;
	double gm_sum[3], gm_n;
	// results of this session to be saved (applied at the next start)
	bool new_acc, new_mount, new_ofs, new_gref;
	float next_acc_off[3], next_acc_gain[3];
	int next_mount_rotation;           // new_mount: ground measurement
	float next_mount_roll, next_mount_pitch;
	int next_ofs_rotation;             // new_ofs: roll offset on the ground measurement
	float next_ofs_roll;
	float next_gref;
	int next_gref_rotation;
	bool dirty;             // something to save
} t_imu_cal;

void imu_cal_init(t_imu_cal *cal);
// load the stored calibration; rotation = panel rotation in use (0..3),
// -1 = not known yet: then call imu_cal_set_rotation() once it is
int imu_cal_load(t_imu_cal *cal, const char *path, int rotation);
// mounting trim and the 1 g reference belong to one panel rotation
void imu_cal_set_rotation(t_imu_cal *cal, int rotation);
// write calibration in use plus the new results; clears dirty
int imu_cal_save(t_imu_cal *cal, const char *path);

// --- sensorboard EEPROM block (no I/O here, see imu_eeprom.c) ---
// the six position calibration and the ground measurement in use
void imu_cal_eeprom_encode(const t_imu_cal *cal, uint8_t buf[IMU_CAL_EEPROM_SIZE]);
// IMU_EE_VALID: board_id, accelerometer and ground measurement taken over
// (they replace those of the file); other results change nothing
int imu_cal_eeprom_decode(t_imu_cal *cal, const uint8_t buf[IMU_CAL_EEPROM_SIZE]);
// forget everything that came from the file (it belongs to another board)
void imu_cal_forget(t_imu_cal *cal);
// magnetometer ground calibration for the panel rotation in use
void imu_cal_set_mag(t_imu_cal *cal, const float bias[3], bool vertical, float field);
bool imu_cal_mag(const t_imu_cal *cal, float bias[3], bool *vertical, float *field);
// magnetometer model learned in flight for the panel rotation in use; p3d
// NULL: no 3D calibration
void imu_cal_set_mag_flight(t_imu_cal *cal, const float bias[3], float field, float dm, const float p3d[12]);
bool imu_cal_mag_flight(const t_imu_cal *cal, float bias[3], float *field, float *dm, float p3d[12], bool *have3d);

// apply the results of this session now (on the ground): acc / mount.
// Returns true if something changed (the fusion must align again); sets
// board_dirty if the six sides or the ground measurement changed.
bool imu_cal_apply(t_imu_cal *cal);
// human readable state; side[6] = names of the positions +X up .. -Z up
int imu_cal_write_status(const t_imu_cal *cal, const char *path, const char *const side[6],
			 bool on_ground, bool running);

// --- commands ---
// start the six position calibration again (forget measured positions)
void imu_cal_start_acc(t_imu_cal *cal);
// measure the mounting on the ground: aircraft wings level, tail raised to
// flight attitude, at rest for 10 s
void imu_cal_start_mount_ground(t_imu_cal *cal);

// --- application ---
void imu_cal_acc(const t_imu_cal *cal, float a_sensor[3]);
void imu_cal_mount(const t_imu_cal *cal, float v_body[3]);

// --- learning ---
// raw accelerometer and gyro (sensor frame, gyro bias corrected, deg/s),
// mean over dt; on_ground: dynamic pressure below IMU_CAL_GROUND_PA.
// Returns 1 when all six positions are complete and the new calibration
// is plausible.
int imu_cal_learn_acc(t_imu_cal *cal, const float a_raw[3], const float gyro_dps[3], float dt, bool on_ground);
// |specific force| at rest on the ground as learned by the fusion (m/s^2):
// stored so a start in flight knows it too (uncalibrated accelerometer)
void imu_cal_learn_gref(t_imu_cal *cal, int rotation, float g_ref);
// attitude of the fusion (rad) in the trimmed body frame, specific force
// (m/s^2) and rates (rad/s, bias corrected) in the body frame. straight:
// circling state is straight flight; flying: airspeed valid and aligned;
// g_ref: 1 g as the accelerometer shows it (vario_fusion g_ref).
// Returns 1 when a new trim is available.
// ground measurement: f_body = calibrated specific force in the body frame
// without trim (m/s^2), gyro (deg/s, bias corrected). Returns 1 when done.
int imu_cal_learn_mount_ground(t_imu_cal *cal, int rotation, const float f_body[3], const float gyro_dps[3],
			       float dt, bool on_ground);
int imu_cal_learn_mount(t_imu_cal *cal, int rotation, bool flying, bool straight, float g_ref,
			float roll, float pitch, const float f_body[3], const float w_body[3], float dt);
