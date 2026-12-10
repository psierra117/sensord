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

#include "configfile_parser.h"
#include "ds2482.h"
#include "ms5611.h"
#include "ams5915.h"
#include "ads1110.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>

int vario_source_parse(const char *mode)
{
	if (strcmp(mode, "fusion") == 0 || strcmp(mode, "te") == 0)
		return VARIO_FUSION;
	if (strcmp(mode, "larus") == 0)
		return VARIO_LARUS;
	return VARIO_CLASSIC;
}

const char *vario_source_name(int source)
{
	switch (source) {
	case VARIO_FUSION: return "Fusion";
	case VARIO_LARUS: return "Larus";
	default: return "Classic";
	}
}

int cfgfile_parser(FILE *fp, t_ms5611 *static_sensor, t_ms5611 *tek_sensor, t_ams5915 *dynamic_sensor, t_ads1110 *voltage_sensor, t_ds2482 *temp_sensor, t_mpu9150 *imu_sensor, t_vario_fusion *fusion, t_config *config)
{
	char line[256];
	char tmp[20],tmp2[20];
	float data;

	// is config file used ??
	if (fp)
	{
		// read whole config file
		while (! feof(fp))
		{
			// get line from config file
			if (fgets(line, sizeof(line), fp)!=NULL) {
				//fprintf(stderr, "getting line: '%69s'\n", line);

				// check if line is comment
				if((!(line[0] == '#')) && (!(line[0] == '\n')))
				{

					// get first config tag; a line of blanks only (or the
					// empty line of a file with CR LF line ends) has none
					// and must not repeat the tag of the line before
					tmp[0] = '\0';
					if (sscanf(line, "%19s", tmp) != 1)
						continue;

					// check for output of POV_E sentence
					if (strcmp(tmp,"output_POV_E") == 0)
					{
						config->output_POV_E = 1;
						//fprintf(stderr, "OUTput POV_E enabled !! \n");
					}

					// check for output of POV_P_Q sentence
					if (strcmp(tmp,"output_POV_P_Q") == 0)
					{
						config->output_POV_P_Q = 1;
						//fprintf(stderr, "OUTput POV_P_Q enabled !! \n");
					}

					// check for output of POV_V sentence
					if (strcmp(tmp,"output_POV_V") == 0)
					{
						config->output_POV_V= 1;
						//fprintf(stderr, "OUTput POV_V enabled !! \n");
					}

					// check for output of POV_T sentence
					if (strcmp(tmp,"output_POV_T") == 0)
					{
						config->output_POV_T = 1;
						//fprintf(stderr, "OUTput POV_T enabled !! \n");
					}

				       // check for output of POV_H sentence
					if (strcmp(tmp,"output_POV_H") == 0)
					{
						config->output_POV_H = 1;
						//fprintf(stderr, "OUTput POV_H enabled !! \n");
					}

					// check for output of POV_A and POV_G sentences (IMU)
					if (strcmp(tmp,"output_POV_A_G") == 0)
					{
						config->output_POV_A_G = 1;
					}

					// check for IMU (MPU-9150 on the sensorboard)
					// format: imu_sensor [i2c address] [i2c bus]
					if (strcmp(tmp,"imu_sensor") == 0)
					{
						imu_sensor->enabled = true;
						sscanf(line, "%19s %hhx %hhu", tmp, &imu_sensor->address, &imu_sensor->bus);
					}

					// sensorboard assembly orientation, only if the device is
					// assembled differently from the standard OpenVario
					// format: imu_orientation [sensor axis along body X] [.. body Y] [.. body Z]
					// (display in landscape, rotation 0)
					if (strcmp(tmp,"imu_orientation") == 0)
					{
						char ax[8], ay[8], az[8];

						if (sscanf(line, "%19s %7s %7s %7s", tmp, ax, ay, az) != 4 ||
						    mpu9150_parse_orientation(imu_sensor, ax, ay, az) != 0)
							fprintf(stderr, "Ignoring invalid line: %s", line);
						else
							imu_sensor->base_from_config = true;
					}

					// rotation of the device in the panel
					// format: imu_rotation [auto|0|1|2|3|off]
					// auto (default): detected from gravity at startup
					// off: imu_orientation as is
					if (strcmp(tmp,"imu_rotation") == 0)
					{
						char arg[8] = "";

						sscanf(line, "%19s %7s", tmp, arg);
						if (strcmp(arg, "auto") == 0)
							imu_sensor->rotation_setting = IMU_ROTATION_AUTO;
						else if (strcmp(arg, "off") == 0)
							imu_sensor->rotation_setting = IMU_ROTATION_OFF;
						else if (arg[0] >= '0' && arg[0] <= '3' && arg[1] == '\0')
							imu_sensor->rotation_setting = arg[0] - '0';
						else
							fprintf(stderr, "Ignoring invalid line: %s", line);
					}

					// port of the main connection to XCSoar ($POV, OpenVario driver)
					// format: xcsoar_port <port>
					if (strcmp(tmp,"xcsoar_port") == 0)
						sscanf(line, "%19s %d", tmp, &config->xcsoar_port);

					// XCSoar device with the Larus driver: all output of
					// sensord_fusion, settings back as $PLARS
					// format: larus_output [port]
					if (strcmp(tmp,"larus_output") == 0)
					{
						config->larus_port = 8880;
						sscanf(line, "%19s %d", tmp, &config->larus_port);
					}

					// water ballast from XCSoar ($PLARS,H,BAL, a fraction):
					// mass without water and the maximum water ballast
					// format: fusion_mass [kg]   fusion_ballast_max [kg]
					if (strcmp(tmp,"fusion_mass") == 0)
						sscanf(line, "%19s %f", tmp, &config->glider_mass);
					if (strcmp(tmp,"fusion_ballast_max") == 0)
						sscanf(line, "%19s %f", tmp, &config->ballast_max);

					// GNSS from XCSoar (device with the NmeaOut driver, e.g.
					// FLARM data) for heading and wind
					// format: gnss_input [port]
					if (strcmp(tmp,"gnss_input") == 0)
					{
						config->gnss_port = 8881;
						sscanf(line, "%19s %d", tmp, &config->gnss_port);
					}

					// format: gnss_latency [s]
					if (strcmp(tmp,"gnss_latency") == 0)
						sscanf(line, "%19s %f", tmp, &config->gnss_latency);

					// own GNSS receiver (u-blox, USB): used at 10 Hz
					// instead of the FLARM while its fix is good
					// format: gnss_usb auto|off|[device]
					if (strcmp(tmp,"gnss_usb") == 0)
						sscanf(line, "%19s %47s", tmp, config->gnss_usb);

					// aircraft from the XCSoar/OpenSoar plane file
					// format: fusion_plane auto|off|[file.xcp]
					if (strcmp(tmp,"fusion_plane") == 0)
						sscanf(line, "%19s %159s", tmp, config->plane);

					// USB GNSS (Single- or Dual-GNSS): the Larus
					// navigator (default on)
					// format: larus_nav [on|off]
					if (strcmp(tmp,"larus_nav") == 0)
					{
						char arg[8] = "on";
						sscanf(line, "%19s %7s", tmp, arg);
						config->larus_nav = strcmp(arg, "off") != 0;
					}

					// attitude, heading and wind sent to XCSoar:
					// our filters or, for comparison, the Larus
					// navigator (own receiver; not ready: ours)
					// format: nav_source [fusion|larus]
					if (strcmp(tmp,"nav_source") == 0)
					{
						char arg[8] = "fusion";
						sscanf(line, "%19s %7s", tmp, arg);
						config->nav_source = strcmp(arg, "larus") == 0 ? NAV_LARUS : NAV_FUSION;
					}

					// 3D magnetometer calibration of the heading
					// filter, learned while circling (default on)
					// format: mag_3d [on|off]
					if (strcmp(tmp,"mag_3d") == 0)
					{
						char arg[8] = "on";
						sscanf(line, "%19s %7s", tmp, arg);
						config->mag_3d = strcmp(arg, "off") != 0;
					}

					// IMU self calibration after Larus (default on)
					// format: imu_autocal [on|off]
					if (strcmp(tmp,"imu_autocal") == 0)
					{
						char arg[8] = "on";
						sscanf(line, "%19s %7s", tmp, arg);
						config->imu_autocal = strcmp(arg, "off") != 0;
					}

					// attitude and wind to XCSoar only after the six position
					// accelerometer calibration (default on)
					// format: imu_require_cal [on|off]
					if (strcmp(tmp,"imu_require_cal") == 0)
					{
						char arg[8] = "on";
						sscanf(line, "%19s %7s", tmp, arg);
						config->imu_require_cal = strcmp(arg, "off") != 0;
					}

					// magnetometer of the MPU-9150 (default on)
					// format: imu_mag [on|off]
					if (strcmp(tmp,"imu_mag") == 0)
					{
						char arg[8] = "on";
						sscanf(line, "%19s %7s", tmp, arg);
						imu_sensor->mag_enabled = strcmp(arg, "off") != 0;
					}

					// check for raw sensor data log (CSV, one line per 12.5 ms loop)
					// format: raw_log [directory]
					if (strcmp(tmp,"raw_log") == 0)
					{
						if (sscanf(line, "%19s %159s", tmp, config->raw_log_dir) != 2)
							config->raw_log_dir[0] = '\0';
					}

					// inertial vario fusion (needs imu_sensor and imu_orientation)
					// format: vario_fusion [classic|fusion|larus]
					//   the fusion always runs; the value selects the vario
					//   XCSoar gets ("on" = classic, "te" = fusion as before)
					if (strcmp(tmp,"vario_fusion") == 0)
					{
						char mode[8] = "classic";

						sscanf(line, "%19s %7s", tmp, mode);
						config->fusion_enabled = 1;
						config->vario_source = vario_source_parse(mode);
					}

					// format: fusion_aoa_coeff [mass / (wing area * dCL/dalpha), kg/m^2]
					if (strcmp(tmp,"fusion_aoa_coeff") == 0)
						config->aoa_coeff_set =
							sscanf(line, "%19s %f", tmp, &fusion->aoa_coeff) == 2;

					// format: fusion_tek [k factor of the TEK probe | off]
					if (strcmp(tmp,"fusion_tek") == 0)
					{
						char arg[8] = "";

						sscanf(line, "%19s %7s", tmp, arg);
						if (strcmp(arg, "off") == 0)
							fusion->use_tek = false;
						else
							sscanf(arg, "%f", &fusion->tek_factor);
					}

					// format: fusion_output_tau [s]
					if (strcmp(tmp,"fusion_output_tau") == 0)
						sscanf(line, "%19s %f", tmp, &fusion->out_tau);

					// check for fixed gyro bias (deg/s, sensor axes)
					if (strcmp(tmp,"imu_gyro_bias") == 0)
					{
						if (sscanf(line, "%19s %f %f %f", tmp, &imu_sensor->gyro_bias[0], &imu_sensor->gyro_bias[1], &imu_sensor->gyro_bias[2]) == 4)
							imu_sensor->gyro_bias_from_config = true;
						else
							fprintf(stderr, "Ignoring invalid line: %s", line);
					}

					// check for static_sensor
					if (strcmp(tmp,"static_sensor") == 0)
					{
						// get config data for static sensor
						sscanf(line, "%19s %f %f %hhx %hhu", tmp, &static_sensor->offset, &static_sensor->linearity, &static_sensor->address, &static_sensor->bus);
						static_sensor->offset*=16;
					}

					// check for temp_sensor_type
					if (strcmp(tmp,"temp_sensor_type") == 0)
					{
						// get config data for temp sensor type
						sscanf(line, "%19s %19s", tmp, tmp2);
						char *s = tmp2;
						while (*s) {
							*s = toupper((unsigned char) *s);
							s++;
						}
						if (!strcmp(tmp2,"AUTO")) temp_sensor->sensor_type=AUTO;
						else if (!strcmp(tmp2,"HTU21D")) temp_sensor->sensor_type=HTU21D;
							else if (!strcmp(tmp2,"HTU31D")) temp_sensor->sensor_type=HTU31D;
								else if (!strcmp(tmp2,"SHT85")) temp_sensor->sensor_type=SHT85;
									else if (!strcmp(tmp2,"SHT4X")) temp_sensor->sensor_type=SHT4X;
										else if (!strcmp(tmp2,"SI7021")) temp_sensor->sensor_type=SI7021;
											else if (!strcmp(tmp2,"DS18B20")) temp_sensor->sensor_type=DS18B20;
												else if (!strcmp(tmp2,"AM2321")) temp_sensor->sensor_type=AM2321;
													else fprintf(stderr, "Invalid sensor type.  Supported types are: auto, htu21d, htu31d, sht4x, sht85, si7021, ds18b20, and am2321 !!\n");
					}

					if (strcmp(tmp,"static_comp") == 0)
					{
						// get compensation data for static sensor
						sscanf(line, "%19s %lf %lf %lf",tmp, &static_sensor->comp2, &static_sensor->comp1, &static_sensor->comp0);
					}

					if (strcmp(tmp,"static_Pcomp") == 0)
					{
						// get pressure compensation data for static sensor
						sscanf(line, "%19s %lf %lf %lf",tmp, &static_sensor->Pcomp2, &static_sensor->Pcomp1, &static_sensor->Pcomp0);
					}

					// check for tek_sensor
					if (strcmp(tmp,"tek_sensor") == 0)
					{
						// get config data for tek sensor
						sscanf(line, "%19s %f %f %hhx %hhu", tmp, &tek_sensor->offset, &tek_sensor->linearity, &tek_sensor->address, &tek_sensor->bus);
						tek_sensor->offset*=16;
					}

					if (strcmp(tmp,"tek_comp") == 0)
					{
						// get compensation data for tek sensor
						sscanf (line, "%19s %lf %lf %lf",tmp, &tek_sensor->comp2, &tek_sensor->comp1, &tek_sensor->comp0);
					}

					if (strcmp(tmp,"tek_Pcomp") == 0)
					{
						// get pressure compensation data for tek sensor
						sscanf(line, "%19s %lf %lf %lf",tmp, &tek_sensor->Pcomp2, &tek_sensor->Pcomp1, &tek_sensor->Pcomp0);
					}

					// check for glitch watchdog_timing
					if (strcmp(tmp,"glitch_timing") == 0)
					{
						// get config data for glitch watchdog timer
						sscanf(line, "%19s %lf %lf %lf", tmp, &config->timing_log, &config->timing_mult, &config->timing_off);
					}

					// check for dynamic_sensor
					if (strcmp(tmp,"dynamic_sensor") == 0)
					{
						// get config data for dynamic sensor
						sscanf(line, "%19s %f %f", tmp, &dynamic_sensor->offset, &dynamic_sensor->linearity);
					}

					// check for vario config
					if (strcmp(tmp,"vario_config") == 0)
					{
						// get config data for dynamic sensor
						sscanf(line, "%19s %f", tmp, &config->vario_x_accel);
					}

					// check for voltage sensor config
					if (strcmp(tmp,"voltage_config") == 0)
					{
						// get config data for dynamic sensor
						sscanf(line, "%19s %f %f", tmp, &voltage_sensor->scale,&voltage_sensor->offset);
						voltage_sensor->scale=1.0/voltage_sensor->scale;
					}

					// check for temperature sensor config
					if (strcmp(tmp,"temp_databits") == 0) {
						// get config data for temperature sensor
						sscanf(line,"%19s %d",tmp, &temp_sensor->databits);
					}

					// check for temperature sensor sample rate
					if (strcmp(tmp,"temp_rate") == 0) {
						// get config data for temperature sensor sample rate
						sscanf (line,"%19s %f",tmp, &data);
						temp_sensor->rollover=((int)(round(80.0/data)));
						temp_sensor->maxrollover=temp_sensor->rollover+40;
						if (temp_sensor->maxrollover<100) temp_sensor->maxrollover=100;
					}

				}
			}

		}
		return(1);
	}
	else
	{
		// no config file used
		return (0);
	}
}
