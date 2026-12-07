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
 * IMU calibration in the EEPROM of the sensorboard: the six position
 * calibration and the ground measurement of the mounting, so they stay with
 * the board (new SD card image, device moved to another computer). The
 * block format is in imu_cal.c (imu_cal_eeprom_encode).
 */
#pragma once
#include "imu_cal.h"

// at start, after imu_cal_load(): compare the file with the EEPROM block and
// take what belongs to this board. Returns true if the file must be saved
// again (board id, other values).
bool imu_eeprom_sync(t_imu_cal *cal);
// write the block (six sides or ground measurement changed); 0 = ok
int imu_eeprom_write(t_imu_cal *cal);
// erase the block (sensord-fusion-imucal reset); 0 = ok
int imu_eeprom_erase(void);
