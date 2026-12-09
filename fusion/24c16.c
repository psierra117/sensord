/*
	sensord - Sensor Interface for XCSoar Glide Computer - http://www.openvario.org/
    Copyright (C) 2014-2026  The openvario project
    A detailed list of copyright holders can be found in the file "AUTHORS"

    Copy of 24c16.c of the classic sensord with block read and write.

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

#include "24c16.h"

#include <stdio.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <time.h>

int update_checksum(t_eeprom_data* data)
{
	char* p_data;
	char checksum=0x00;

	p_data = (char*)data;

	for (size_t i=0; i<sizeof(*data); i++)
	{
		checksum += *p_data;
		p_data++;
	}

	//fprintf(stderr, "Checksum: %x\n", checksum);
	data->checksum = checksum;
	return (0);
}

int eeprom_read_data(t_24c16 *eeprom, t_eeprom_data *data)
{
	// read eeprom data to struct
	if (eeprom_read(eeprom, (char*)data, 0x00, sizeof(*data))==1)
		return 1;						// Failed to read the EEPROM

	// verify checksum
	if (!verify_checksum(data))
	{
		fprintf(stderr, "EEPROM content not valid !!\n");
		fprintf(stderr, "Please use -i to initialize EEPROM !!\n");
		return 2;
	}
	else
	{
		return 0;
	}
}

char verify_checksum(t_eeprom_data* data)
{
	char* p_data;
	char checksum=0x00;

	p_data = (char*)data;

	for (size_t i=0; i<sizeof(*data); i++)
	{
		checksum += *p_data;
		p_data++;
	}
	//fprintf(stderr, "Checksum read: %x\n", data->checksum);
	//fprintf(stderr, "Checksum calc: %x\n", checksum);
	if (checksum == data->checksum)
	{
		return (1);
	}
	else
	{
		return(0);
	}
}

int eeprom_open(t_24c16 *eeprom, unsigned char i2c_address)
{
	// local variables
	int fd;
	char s;
	int ret_code = 0;
	char offset = 0x00;

	// try to open I2C Bus
	fd = open("/dev/i2c-1", O_RDWR);

	if (fd < 0) {
		fprintf(stderr, "Error opening file: %s\n", strerror(errno));
		ret_code = 1;
	}

	if (ioctl(fd, I2C_SLAVE, i2c_address) < 0) {
		fprintf(stderr, "ioctl error: %s\n", strerror(errno));
		ret_code = 1;
	}

	// assign file handle to sensor object
	eeprom->fd = fd;
	eeprom->address = i2c_address;

	//write address offset to eeprom
	if ((write(eeprom->fd, (void*)&offset, 1)) != 1) {				// Send register we want to read from
		//fprintf(stderr, "Error writing to i2c slave (%s)\n", __func__);
		ret_code = 1;
	}

	if (read(eeprom->fd, &s, 1) != 1) {		// Read back data into buf[]
		ret_code = 1;
	}

	if (ret_code == 0)
	{
		fprintf(stderr, "Opened 24C16 on 0x%x\n", i2c_address);

	}
	else
	{
		fprintf(stderr, "Opened 24C16 on 0x%x failed !!!\n", i2c_address);
	}
	return (ret_code);
}

char eeprom_write(t_24c16 *eeprom, char *s, unsigned char offset, unsigned char count)
{
	unsigned char buf[2];
	int i;

	//memcpy(&buf[1], s, count);

	//write data at offset to eeprom
	buf[0] = offset;														// This is the register we want to read from

	// write byte by byte to EEPROM
	for (i=0; i<count;i++)
	{
		// copy data to write buffer
		buf[1]=*(s);
		//fprintf(stderr, "buf[1]: '%c'\n",buf[1]);
		// Write data to EEPROM
		if ((write(eeprom->fd, &buf[0], 2)) != 2) {				// Send register we want to read from
			fprintf(stderr, "Error writing to i2c slave (%s)\n", __func__);
			return(1);
		}

		// give EEPROM time for write ...
		usleep(10000);
		buf[0]++;
		s++;
	}
	return(0);
}

char eeprom_read(t_24c16 *eeprom, char *s, char offset, char count)
{
	//write address offset to eeprom
	if ((write(eeprom->fd, &offset, 1)) != 1) {				// Send register we want to read from
		fprintf(stderr, "Error writing to i2c slave (%s)\n", __func__);
		return(1);
	}

	if (read(eeprom->fd, s, count) != count) {		// Read back data into buf[]
		fprintf(stderr, "Unable to read from slave\n");
		return(1);
	}

	return(0);
}

#define EEPROM_PAGE 16

int eeprom_read_block(t_24c16 *eeprom, unsigned char *buf, unsigned offset, unsigned count)
{
	unsigned char a = (unsigned char)offset;

	if (offset + count > 256)
		return -1;
	if (write(eeprom->fd, &a, 1) != 1 || read(eeprom->fd, buf, count) != (ssize_t)count)
		return -1;
	return 0;
}

int eeprom_write_block(t_24c16 *eeprom, const unsigned char *buf, unsigned offset, unsigned count)
{
	unsigned char page[EEPROM_PAGE + 1];

	if (offset + count > 256)
		return -1;
	while (count > 0) {
		// a page write must not cross a page boundary
		unsigned n = EEPROM_PAGE - offset % EEPROM_PAGE;
		int tries;

		if (n > count)
			n = count;
		page[0] = (unsigned char)offset;
		memcpy(page + 1, buf, n);
		if (write(eeprom->fd, page, n + 1) != (ssize_t)(n + 1))
			return -1;
		// the chip does not acknowledge while it writes (at most 5 ms)
		for (tries = 0; tries < 20; tries++) {
			usleep(1000);
			if (write(eeprom->fd, page, 1) == 1)
				break;
		}
		if (tries == 20)
			return -1;
		offset += n;
		buf += n;
		count -= n;
	}
	return 0;
}
