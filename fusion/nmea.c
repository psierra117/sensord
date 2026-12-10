/*
	sensord - Sensor Interface for XCSoar Glide Computer - http://www.openvario.org/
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

#include "nmea.h"
#include "log.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

/**
* @brief Implements the $POV NMEA Sentence for pressure data
* @param sentence char pointer for created string
* @param static_pressure
* @param dynamic_pressure
* @param tek_pressure // not implemented yet !!
* @return result
*
* Implementation of the properitary NMEA sentence for AKF Glidecomputer
* \n
*
*     $POV,P,static_pressure,Q,dynamic_pressure*CRC
*       |  |        |        |         |
*       1  2        3        4         5
*
*     1: $P            		Properitary NMEA Sentence
*        OV         		Manufacturer Code: OpenVario
*
*     2: P               	Code for static pressure in hPa
*
*     3: static_pressure    Format: 1013.34
*                     		Range: 0..1500
*
*     4: Q                  Code for dynamic pressure in Pa
*
*     5: dynamic_pressure   Format: 12.34
* 							Range: -999 .. 999
*
*
* @date 23.02.2014 born
*
*/

int Compose_Pressure_POV_slow(char *sentence, float static_pressure, float dynamic_pressure)
{
	int length;
	int success = 1;

	// check static_pressure input value for validity
	if ((static_pressure < 0) || (static_pressure > 2000))
	{
		static_pressure = 9999;
		success = 10;
	}

	// check dynamic_pressure input value for validity
	/// @todo add useful range for dynamic_pressure vales !!
	if ((dynamic_pressure < -999.0) || (dynamic_pressure > 9998.0))
	{
		dynamic_pressure = 9999;
		success = 20;
	}

	// compose NMEA String
	length = sprintf(sentence, "$POV,P,%+07.4f,Q,%+05.2f", static_pressure, (dynamic_pressure));

	// Calculate NMEA checksum and add to string
	sprintf(sentence + length, "*%02X\r\n", NMEA_checksum(sentence));

	//print sentence for debug
	debug_print("POV slow NMEA sentence: %s\n", sentence);
	return (success);
}

/**
* @brief Implements the $POV NMEA Sentence for fast data
* @param sentence char pointer for created string
* @param TE vario
* @return result
*
* Implementation of the properitary NMEA sentence for AKF Glidecomputer
* \n
*
*     $POV,E,TE_vario*CRC
*       |  |    |      |
*       1  2    3      4
*
*     1: $P            		Properitary NMEA Sentence
*        OV         		Manufacturer Code: OpenVario
*
*     2: E               	Code for TE vario in m/s
*
*     3: TE vario           Format: 3.4
*
* @date 09.03.2014 born
*
*/

int Compose_Pressure_POV_fast(char *sentence, float te_vario)
{
	int length;
	int success = 1;

	// check te_vario input value for validity
	if ((te_vario < -50) || (te_vario > 50))
	{
		te_vario = 99;
		success = 10;
	}

	// compose NMEA String
	length = sprintf(sentence, "$POV,E,%+05.4f", te_vario);

	// Calculate NMEA checksum and add to string
	sprintf(sentence + length, "*%02X\r\n", NMEA_checksum(sentence));

	//print sentence for debug
	debug_print("NMEA sentence: %s\n", sentence);
	return (success);
}

/**
* @brief Implements the $POV NMEA Sentence for voltage data
* @param sentence char pointer for created string
* @param Battery Voltage
* @return result
*
* Implementation of the properitary NMEA sentence for AKF Glidecomputer
* \n
*
*     $POV,V,Bat_voltage*CRC
*       |  |      |       |
*       1  2      3       4
*
*     1: $P            		Properitary NMEA Sentence
*        OV         		Manufacturer Code: OpenVario
*
*     2: V               	Code for Battery Voltage in V
*
*     3: Battery Voltage           Format: 12.02
*
* @date 13.03.2016 born
*
*/

int Compose_Voltage_POV(char *sentence, float voltage)
{
	int length;
	int success = 1;

	// check voltage input value for validity
	if (voltage < 2.)
	{
		voltage = 0.;
		success = 10;
	}
    else if (voltage > 20.)
	{
		voltage = 99.9;
		success = 10;
	}

	// compose NMEA String
	length = sprintf(sentence, "$POV,V,%+05.2f", voltage);

	// Calculate NMEA checksum and add to string
	sprintf(sentence + length, "*%02X\r\n", NMEA_checksum(sentence));

	//print sentence for debug
	debug_print("NMEA sentence: %s\n", sentence);
	return (success);
}

/**
* @brief Implements the $POV NMEA Sentence for temperature data
* @param sentence char pointer for created string
* @param Temperature
* @return result
*
* Implementation of the properitary NMEA sentence for AKF Glidecomputer
* \n
*
*     $POV,T,Temperature*CRC
*       |  |      |       |
*       1  2      3       4
*
*     1: $P            		Properitary NMEA Sentence
*        OV         		Manufacturer Code: OpenVario
*
*     2: T               	Code for Temperature in C
*
*     3: Temperature        Format: 27.125
*
* @date 13.03.2016 born
*
*/

int Compose_Temperature_POV(char *sentence, float temperature)
{
	int length;
	int success = 1;

 	// check voltage input value for validity
 	if ((temperature < -55) || (temperature > 125)) {
 		temperature = 23;
 		success = 10;
	}

	// compose NMEA String
	length = sprintf(sentence, "$POV,T,%+05.4f", temperature);

	// Calculate NMEA checksum and add to string
	sprintf(sentence + length, "*%02X\r\n", NMEA_checksum(sentence));

	//print sentence for debug
	debug_print("NMEA sentence: %s\n", sentence);
	return (success);
}

/**
* @brief Implements the $POV NMEA Sentence for humidity data
* @param sentence char pointer for created string
* @param Humidity
* @return result
*
* Implementation of the properitary NMEA sentence for AKF Glidecomputer
* \n
*
*     $POV,H,Humidity*CRC
*       |  |      |       |
*       1  2      3       4
*
*     1: $P                     Properitary NMEA Sentence
*        OV                     Manufacturer Code: OpenVario
*
*     2: H                      Code for Humidity in C
*
*     3: Humidity        Format: 27.1
*
* @date 13.03.2016 born
*
*/

int Compose_Humidity_POV(char *sentence, float humidity)
{
	int length;
	int success = 1;

	// check voltage input value for validity
	if ((humidity < 0) || (humidity > 100)) {
		humidity = 50;
		success = 10;
	}

	// compose NMEA String
	length = sprintf(sentence, "$POV,H,%05.4f", humidity);

	// Calculate NMEA checksum and add to string
	sprintf(sentence + length, "*%02X\r\n", NMEA_checksum(sentence));

	//print sentence for debug
	debug_print("NMEA sentence: %s\n", sentence);
	return (success);
}


/**
* @brief Implements the $POV NMEA Sentence for acceleration data
* @param sentence char pointer for created string
* @param type 'A' (aligned with the aircraft axes) or 'a' (sensor axes)
* @param acc acceleration X, Y, Z in m/s^2
* @return result
*
*     $POV,A,x,y,z*CRC
*
*     A: body frame (X forward, Y right, Z down), see OpenVario_Protocol.md
*/
int Compose_Acceleration_POV(char *sentence, char type, const float acc[3])
{
	int length;
	int success = 1;
	int k;
	float v[3];

	for (k = 0; k < 3; k++) {
		v[k] = acc[k];
		// out of the +-8 g range of the sensor
		if (!(v[k] > -100.0f && v[k] < 100.0f)) {
			v[k] = 0.0f;
			success = 10;
		}
	}

	length = sprintf(sentence, "$POV,%c,%+.4f,%+.4f,%+.4f", type, v[0], v[1], v[2]);
	sprintf(sentence + length, "*%02X\r\n", NMEA_checksum(sentence));

	debug_print("NMEA sentence: %s\n", sentence);
	return (success);
}

/**
* @brief Implements the $POV NMEA Sentence for angular rate (gyro) data
* @param sentence char pointer for created string
* @param type 'G' (aligned with the aircraft axes) or 'g' (sensor axes)
* @param gyro angular rate X, Y, Z in deg/s
* @return result
*
*     $POV,G,x,y,z*CRC
*/
int Compose_Gyro_POV(char *sentence, char type, const float gyro[3])
{
	int length;
	int success = 1;
	int k;
	float v[3];

	for (k = 0; k < 3; k++) {
		v[k] = gyro[k];
		// out of the +-500 deg/s range of the sensor
		if (!(v[k] > -600.0f && v[k] < 600.0f)) {
			v[k] = 0.0f;
			success = 10;
		}
	}

	length = sprintf(sentence, "$POV,%c,%+.3f,%+.3f,%+.3f", type, v[0], v[1], v[2]);
	sprintf(sentence + length, "*%02X\r\n", NMEA_checksum(sentence));

	debug_print("NMEA sentence: %s\n", sentence);
	return (success);
}

/**
* @brief Implements the NMEA Checksum
* @param char* NMEA string
* @return int Calculated Checksum for string
*
* The NMEA Checksum is calulated over the NMEA string between $ and *\n
* The checksum is a hexadecimal number representing the XOR of all bytes
*/

unsigned char NMEA_checksum(char *string)
{
  unsigned char value=0;
	int i=1;
	int l;

	l = strlen(string);

	for (; i < l; i++)
	{
    value ^= string[i];
  }
  return value;
}

/**
* @brief LARUS attitude sentence $PLARA (XCSoar driver "Larus")
* roll (deg, positive right wing down), pitch (deg, nose up), true heading
* (deg, empty if not known)
*/
int Compose_PLARA(char *sentence, float roll, float pitch, int heading_valid, float heading)
{
	int length;

	if (heading_valid)
		length = sprintf(sentence, "$PLARA,%.1f,%.1f,%.1f", roll, pitch, heading);
	else
		length = sprintf(sentence, "$PLARA,%.1f,%.1f,", roll, pitch);
	sprintf(sentence + length, "*%02X\r\n", NMEA_checksum(sentence));
	return 1;
}

/**
* @brief LARUS wind sentence $PLARW, average wind: direction it comes from
* (deg) and speed (km/h). XCSoar 7.46 uses only the average ('A'), not the
* instant wind ('I'), so only 'A' is sent.
*/
int Compose_PLARW(char *sentence, float direction, float speed_kmh)
{
	int length = sprintf(sentence, "$PLARW,%.0f,%.1f,A,A", direction, speed_kmh);

	sprintf(sentence + length, "*%02X\r\n", NMEA_checksum(sentence));
	return 1;
}

/**
* @brief LARUS vario sentence $PLARV: TE vario and its average (m/s),
* pressure altitude (m, standard atmosphere), true airspeed (km/h) and load
* factor (g). An empty vario field (vario_valid 0) leaves XCSoar without a
* vario from this device; tas_kmh < 0 and g_load < 0 leave those empty.
*/
int Compose_PLARV(char *sentence, int vario_valid, float vario, float average,
		  float altitude, float tas_kmh, float g_load)
{
	int length = sprintf(sentence, "$PLARV,");

	if (vario_valid)
		length += sprintf(sentence + length, "%.2f,%.2f,", vario, average);
	else
		length += sprintf(sentence + length, ",,");
	length += sprintf(sentence + length, "%.1f,", altitude);
	if (tas_kmh >= 0.0f)
		length += sprintf(sentence + length, "%.1f,", tas_kmh);
	else
		length += sprintf(sentence + length, ",");
	if (g_load >= 0.0f)
		length += sprintf(sentence + length, "%.2f", g_load);
	sprintf(sentence + length, "*%02X\r\n", NMEA_checksum(sentence));
	return 1;
}

/**
* @brief LARUS sentence $PLARB: supply voltage (V), outside temperature
* (deg C) and relative humidity (%), both optional
*/
int Compose_PLARB(char *sentence, float voltage, int temp_valid, float temp_c,
		  int humidity_valid, float humidity)
{
	int length = sprintf(sentence, "$PLARB,%.2f", voltage);

	if (temp_valid) {
		length += sprintf(sentence + length, ",%.1f", temp_c);
		if (humidity_valid)
			length += sprintf(sentence + length, ",%.1f", humidity);
	}
	sprintf(sentence + length, "*%02X\r\n", NMEA_checksum(sentence));
	return 1;
}

/**
* @brief LARUS sentence $PLARD: air density (kg/m^3, sent as g/m^3),
* kind 'M' measured or 'E' estimated
*/
int Compose_PLARD(char *sentence, float density, char kind)
{
	int length = sprintf(sentence, "$PLARD,%.2f,%c", density * 1000.0f, kind);

	sprintf(sentence + length, "*%02X\r\n", NMEA_checksum(sentence));
	return 1;
}

/**
* @brief Check the checksum of a received sentence "$...*hh"
* @return 1 if valid, 0 otherwise
*/
int NMEA_verify(const char *line)
{
	const char *star = strrchr(line, '*');
	unsigned char value = 0;
	unsigned int given;
	const char *p;

	if (line[0] != '$' || !star)
		return 0;
	for (p = line + 1; p < star; p++)
		value ^= (unsigned char)*p;
	if (sscanf(star + 1, "%2x", &given) != 1)
		return 0;
	return value == given;
}

/* n-th comma separated field (0 = sentence name), copied to buf */
static int nmea_field(const char *line, int n, char *buf, int size)
{
	const char *p = line, *end;
	int len;

	while (n-- > 0) {
		p = strchr(p, ',');
		if (!p)
			return 0;
		p++;
	}
	end = p + strcspn(p, ",*\r\n");
	len = end - p;
	if (len >= size)
		len = size - 1;
	memcpy(buf, p, len);
	buf[len] = '\0';
	return 1;
}

/**
* @brief Position from $GPRMC / $GNRMC with a fix (deg, north and east positive)
* @return 1 if parsed
*/
int Parse_RMC_position(const char *line, double *lat, double *lon)
{
	char status[4], la[20], ns[4], lo[20], ew[4];
	double v;

	if (strlen(line) < 7 || line[0] != '$' || strncmp(line + 3, "RMC,", 4) != 0)
		return 0;
	if (!NMEA_verify(line))
		return 0;
	if (!nmea_field(line, 2, status, sizeof(status)) || status[0] != 'A')
		return 0;
	if (!nmea_field(line, 3, la, sizeof(la)) || !nmea_field(line, 4, ns, sizeof(ns)) ||
	    !nmea_field(line, 5, lo, sizeof(lo)) || !nmea_field(line, 6, ew, sizeof(ew)) ||
	    la[0] == '\0' || lo[0] == '\0')
		return 0;
	v = atof(la);
	*lat = floor(v / 100.0) + fmod(v, 100.0) / 60.0;
	if (ns[0] == 'S')
		*lat = -*lat;
	v = atof(lo);
	*lon = floor(v / 100.0) + fmod(v, 100.0) / 60.0;
	if (ew[0] == 'W')
		*lon = -*lon;
	return 1;
}

/**
* @brief UTC time of a valid $GPRMC / $GNRMC (any talker) as Unix time
* @return 1 if the sentence is a valid RMC with a fix, time and date
*/
int Parse_RMC_time(const char *line, double *unix_time)
{
	char status[4], tm_s[20], date[12];
	int hh, mm, dd, mo, yy;
	double ss;
	long days;

	if (strlen(line) < 7 || line[0] != '$' || strncmp(line + 3, "RMC,", 4) != 0)
		return 0;
	if (!NMEA_verify(line))
		return 0;
	if (!nmea_field(line, 2, status, sizeof(status)) || status[0] != 'A')
		return 0;
	if (!nmea_field(line, 1, tm_s, sizeof(tm_s)) || !nmea_field(line, 9, date, sizeof(date)))
		return 0;
	if (sscanf(tm_s, "%2d%2d%lf", &hh, &mm, &ss) != 3 || sscanf(date, "%2d%2d%2d", &dd, &mo, &yy) != 3)
		return 0;
	if (hh > 23 || mm > 59 || ss >= 61.0 || dd < 1 || dd > 31 || mo < 1 || mo > 12)
		return 0;
	// days since 1970-01-01 (civil calendar, years 2000..2099)
	{
		int y = 2000 + yy - (mo <= 2);
		int era = y / 400, yoe = y - era * 400;
		int doy = (153 * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + dd - 1;
		int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
		days = (long)era * 146097 + doe - 719468;
	}
	*unix_time = days * 86400.0 + hh * 3600.0 + mm * 60.0 + ss;
	return 1;
}

/**
* @brief Ground velocity from $GPRMC / $GNRMC (any talker)
* @return 1 if the sentence is a valid RMC with a fix, 0 otherwise
*/
int Parse_RMC(const char *line, float *vn, float *ve)
{
	char status[4], speed[16], track[16];
	double v, a;

	if (strlen(line) < 7 || line[0] != '$' || strncmp(line + 3, "RMC,", 4) != 0)
		return 0;
	if (!NMEA_verify(line))
		return 0;
	if (!nmea_field(line, 2, status, sizeof(status)) || status[0] != 'A')
		return 0;
	if (!nmea_field(line, 7, speed, sizeof(speed)) || !nmea_field(line, 8, track, sizeof(track)) ||
	    speed[0] == '\0')
		return 0;
	v = atof(speed) * 0.514444;            // knots -> m/s
	a = track[0] ? atof(track) * M_PI / 180.0 : 0.0;
	*vn = (float)(v * cos(a));
	*ve = (float)(v * sin(a));
	return 1;
}

/**
* @brief Settings from the host (XCSoar or OpenSoar, Larus driver):
* $PLARS,H,<key>,<value> (MC MacCready m/s, BAL water ballast, BUGS bugs %,
* QNH hPa). BAL: XCSoar sends the fraction 0..1 with three decimals,
* OpenSoar the overload 1.00..1.60 with two.
* @param decimals digits after the decimal point of the value (may be NULL)
* @return 1 if parsed
*/
int Parse_PLARS(const char *line, char *key, int key_size, float *value, int *decimals)
{
	char v[24];
	const char *dot;

	if (strncmp(line, "$PLARS,H,", 9) != 0 || !NMEA_verify(line))
		return 0;
	if (!nmea_field(line, 2, key, key_size) || !nmea_field(line, 3, v, sizeof(v)) || v[0] == '\0')
		return 0;
	*value = (float)atof(v);
	if (decimals != NULL) {
		dot = strchr(v, '.');
		*decimals = dot != NULL ? (int)strspn(dot + 1, "0123456789") : 0;
	}
	return 1;
}
