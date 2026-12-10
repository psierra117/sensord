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

#ifndef NMEA_H
#define NMEA_H

unsigned char NMEA_checksum(char *);
int Compose_Pressure_POV_slow(char *, float, float);
int Compose_Pressure_POV_fast(char *, float);
int Compose_Voltage_POV(char *sentence, float voltage);
int Compose_Temperature_POV(char *sentence, float temperature);
int Compose_Humidity_POV(char *sentence, float temperature);
int Compose_Acceleration_POV(char *sentence, char type, const float acc[3]);
int Compose_Gyro_POV(char *sentence, char type, const float gyro[3]);
int Compose_PLARA(char *sentence, float roll, float pitch, int heading_valid, float heading);
int Compose_PLARW(char *sentence, float direction, float speed_kmh);
int Compose_PLARV(char *sentence, int vario_valid, float vario, float average,
		  float altitude, float tas_kmh, float g_load);
int Compose_PLARB(char *sentence, float voltage, int temp_valid, float temp_c,
		  int humidity_valid, float humidity);
int Compose_PLARD(char *sentence, float density, char kind);
int NMEA_verify(const char *line);
int Parse_RMC(const char *line, float *vn, float *ve);
int Parse_RMC_position(const char *line, double *lat, double *lon);
int Parse_RMC_time(const char *line, double *unix_time);
int Parse_PLARS(const char *line, char *key, int key_size, float *value, int *decimals);

#endif
