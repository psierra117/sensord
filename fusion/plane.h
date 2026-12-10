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
 * The aircraft XCSoar or OpenSoar flies with: the plane file (.xcp) named
 * by PlanePath in the profile, and the crew mass of the profile
 * (CrewWeightTemplate, XCSoar default 90 kg). Mass without water =
 * PlaneEmptyMass + crew, as XCSoar computes it; water at 100 % =
 * MaxBallast; wing area for the angle of attack model. The polar (three
 * points at PolarReferenceMass) is read and shown, not used by the filters
 * yet.
 *
 * Which profile is active is not written anywhere by XCSoar: the most
 * recently changed *.prf in the data directory is taken (on the OpenVario
 * there is normally one).
 */

#pragma once

#include <stdbool.h>
#include <time.h>

typedef struct {
	bool valid;                 // plane file read, mass and wing area known
	char profile[512];          // profile file used
	char file[512];             // plane file
	char registration[64];
	char type[64];
	float empty_mass;           // kg
	float crew_mass;            // kg
	float mass;                 // kg without water: empty + crew (reference mass if no empty mass)
	float ballast_max;          // kg water at 100 %
	float wing_area;            // m^2
	float polar_ref_mass;       // kg
	float polar_v[3], polar_w[3];  // km/h, m/s (sink negative)
	time_t profile_mtime, file_mtime;
} t_plane;

// searches the profiles in the data directories (NULL-terminated list) and
// reads the plane; true if something changed since the last call
bool plane_load(t_plane *p, const char *const *data_dirs);

// read one plane file (and the crew mass of one profile, NULL: 90 kg)
bool plane_read(t_plane *p, const char *xcp, const char *prf);

// angle of attack coefficient: mass / (wing area * dCL/dalpha 5.5)
float plane_aoa_coeff(const t_plane *p);

// one line for the status
void plane_describe(const t_plane *p, char *s, int size);
