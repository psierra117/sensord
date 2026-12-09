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

#include "imu_eeprom.h"
#include "24c16.h"

#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static int ee_open(t_24c16 *ee)
{
	if (eeprom_open(ee, EEPROM_ADR) != 0) {
		if (ee->fd >= 0)
			close(ee->fd);
		return -1;
	}
	return 0;
}

static uint32_t new_board_id(void)
{
	uint32_t id = 0;
	int fd = open("/dev/urandom", O_RDONLY);

	if (fd >= 0) {
		if (read(fd, &id, sizeof(id)) != sizeof(id))
			id = 0;
		close(fd);
	}
	if (id == 0)
		id = (uint32_t)time(NULL) ^ ((uint32_t)getpid() << 16);
	return id ? id : 1;
}

static int ee_write(const uint8_t buf[IMU_CAL_EEPROM_SIZE])
{
	uint8_t check[IMU_CAL_EEPROM_SIZE];
	t_24c16 ee;
	int err;

	if (ee_open(&ee) != 0)
		return -1;
	err = eeprom_write_block(&ee, buf, IMU_CAL_EEPROM_OFFSET, IMU_CAL_EEPROM_SIZE) ||
	      eeprom_read_block(&ee, check, IMU_CAL_EEPROM_OFFSET, IMU_CAL_EEPROM_SIZE) ||
	      memcmp(buf, check, IMU_CAL_EEPROM_SIZE) != 0;
	close(ee.fd);
	return err ? -1 : 0;
}

int imu_eeprom_write(t_imu_cal *cal)
{
	uint8_t buf[IMU_CAL_EEPROM_SIZE];

	if (!cal->board_present)
		return -1;
	if (cal->board_id == 0)
		cal->board_id = new_board_id();
	cal->board_seq++;
	imu_cal_eeprom_encode(cal, buf);
	if (ee_write(buf) != 0) {
		// the file keeps the newer write count: it wins at the next start
		fprintf(stderr, "IMU calibration: writing the sensorboard EEPROM FAILED, kept in the file\n");
		return -1;
	}
	cal->board_dirty = false;
	fprintf(stderr, "IMU calibration: stored in the sensorboard EEPROM (board %08x, write %u)\n",
		(unsigned)cal->board_id, (unsigned)cal->board_seq);
	return 0;
}

int imu_eeprom_erase(void)
{
	uint8_t buf[IMU_CAL_EEPROM_SIZE];

	memset(buf, 0xff, sizeof(buf));
	if (ee_write(buf) != 0) {
		fprintf(stderr, "IMU calibration: erasing the sensorboard EEPROM block failed\n");
		return -1;
	}
	fprintf(stderr, "IMU calibration: sensorboard EEPROM block erased\n");
	return 0;
}

/* the file has a calibration for this board: copy it into the block */
static void take_file(t_imu_cal *cal, uint32_t id, uint16_t seq, const char *why)
{
	if (!cal->acc_valid && !cal->gnd_loaded)
		return;
	cal->board_id = id;
	cal->board_seq = seq;
	fprintf(stderr, "IMU calibration: %s, copying the file into the sensorboard EEPROM\n", why);
	imu_eeprom_write(cal);
}

bool imu_eeprom_sync(t_imu_cal *cal)
{
	uint8_t buf[IMU_CAL_EEPROM_SIZE], mine[IMU_CAL_EEPROM_SIZE];
	t_imu_cal ee;
	t_24c16 dev;
	int st, err;
	bool same_board;

	if (ee_open(&dev) != 0) {
		fprintf(stderr, "IMU calibration: no sensorboard EEPROM, file only\n");
		return false;
	}
	err = eeprom_read_block(&dev, buf, IMU_CAL_EEPROM_OFFSET, IMU_CAL_EEPROM_SIZE);
	close(dev.fd);
	if (err) {
		fprintf(stderr, "IMU calibration: reading the sensorboard EEPROM failed, file only\n");
		return false;
	}

	ee = *cal;
	st = imu_cal_eeprom_decode(&ee, buf);
	if (st == IMU_EE_NEWER) {
		fprintf(stderr, "IMU calibration: EEPROM block of a newer sensord, not used and not changed\n");
		return false;
	}
	cal->board_present = true;

	switch (st) {
	case IMU_EE_VALID:
		same_board = cal->file_board_known && cal->file_board_id == ee.board_id;
		if (same_board && cal->file_board_seq > ee.board_seq) {
			// the last write failed or was cut off: the file is newer
			take_file(cal, ee.board_id, cal->file_board_seq, "EEPROM older than the file");
			return true;
		}
		if (!same_board && (cal->ofs_loaded || cal->gref_loaded))
			fprintf(stderr, "IMU calibration: the file belongs to %s, values learned in flight not used\n",
				cal->file_board_known ? "another sensorboard" : "no sensorboard (older sensord)");
		if (!same_board)
			ee.ofs_loaded = ee.gref_loaded = false;
		// the magnetometer ground calibration contains the offset of the
		// magnetometer chip: not valid for another sensorboard
		if (!same_board && cal->file_board_known && cal->mag_loaded) {
			fprintf(stderr, "IMU calibration: magnetometer ground calibration belongs to another "
				"sensorboard, not used (repeat it)\n");
			ee.mag_loaded = false;
		}
		// the file is saved again if it does not show the block
		imu_cal_eeprom_encode(cal, mine);
		*cal = ee;
		cal->board_present = true;
		fprintf(stderr, "IMU calibration: from the sensorboard EEPROM (board %08x): accelerometer %s, "
			"ground measurement %s\n", (unsigned)cal->board_id, cal->acc_valid ? "yes" : "no",
			cal->gnd_loaded ? "yes" : "no");
		imu_cal_eeprom_encode(cal, buf);
		return !same_board || cal->file_board_seq != cal->board_seq || memcmp(mine + 12, buf + 12, 50) != 0;

	case IMU_EE_EMPTY:
		if (cal->file_board_known) {
			// a new board, or its block was erased: the file is not for it
			fprintf(stderr, "IMU calibration: the file belongs to sensorboard %08x, this board has no "
				"calibration: not used. Calibrate the six sides again.\n", (unsigned)cal->file_board_id);
			imu_cal_forget(cal);
			return true;
		}
		take_file(cal, 0, 0, "first start with the EEPROM storage");
		return cal->board_id != 0;

	default:   // IMU_EE_CORRUPT
		if (cal->file_board_known)
			take_file(cal, cal->file_board_id, cal->file_board_seq, "EEPROM block damaged");
		else
			take_file(cal, 0, 0, "EEPROM block damaged");
		return cal->board_id != 0;
	}
}
