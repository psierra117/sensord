/*
	sensord - Sensor Interface for XCSoar Glide Computer - http://www.openvario.org/
    Copyright (C) 2014-2026  The openvario project
    A detailed list of copyright holders can be found in the file "AUTHORS"

    Copy of 24c16.h of the classic sensord with block read and write.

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

#define EEPROM_ADR 0x50

#define EEPROM_DATA_VERSION 1

// define struct for MS5611 sensor
typedef struct {
	int fd;
	unsigned char address;
} t_24c16;

typedef struct {
	char header[3];
	char data_version;
	char serial[6];
	float zero_offset;
	char checksum;
} t_eeprom_data;

// prototypes
int eeprom_open(t_24c16 *, unsigned char);
char eeprom_write(t_24c16 *, char *, unsigned char, unsigned char);
char eeprom_read(t_24c16 *, char *, char, char);
int update_checksum(t_eeprom_data*);
char verify_checksum(t_eeprom_data*);
int eeprom_read_data(t_24c16 *, t_eeprom_data *);
// block access within the first 256 bytes: page writes (16 bytes) with
// acknowledge polling instead of one byte per 10 ms; 0 = ok
int eeprom_read_block(t_24c16 *, unsigned char *buf, unsigned offset, unsigned count);
int eeprom_write_block(t_24c16 *, const unsigned char *buf, unsigned offset, unsigned count);



