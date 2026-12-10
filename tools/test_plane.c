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

/* plane file and profile of XCSoar: make test_plane */

#define _GNU_SOURCE
#include "../fusion/plane.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static int fails;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s\n", msg); fails++; } else printf("ok: %s\n", msg); } while (0)

static void put(const char *path, const char *text)
{
	FILE *f = fopen(path, "w");
	if (f == NULL || fputs(text, f) < 0) abort();
	fclose(f);
}

int main(void)
{
	char dir[256], p[300], s[200];
	const char *dirs[2];
	t_plane pl;

	memset(&pl, 0, sizeof(pl));

	snprintf(dir, sizeof(dir), "%s/test_planeXXXXXX", getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp");
	if (!mkdtemp(dir)) abort();
	dirs[0] = dir;
	dirs[1] = NULL;
	snprintf(p, sizeof(p), "%s/planes", dir);
	mkdir(p, 0755);
	/* a plane file as XCSoar 7.46 writes it (LS-4, no water set) */
	snprintf(p, sizeof(p), "%s/planes/D-0000.xcp", dir);
	put(p, "Registration=\"D-0000\"\nCompetitionID=\"XX\"\nType=\"LS-4\"\nHandicap=\"104\"\n"
	       "PolarName=\"LS-4\"\nPolarInformation=\"100.000,-0.690,120.000,-0.870,150.000,-1.440\"\n"
	       "PolarReferenceMass=\"361.000000\"\nPolarDryMass=\"0.000000\"\nPlaneEmptyMass=\"235.000000\"\n"
	       "MaxBallast=\"0.000000\"\nMaxTakeoffMass=\"0.000000\"\nDumpTime=\"0.000000\"\n"
	       "MaxSpeed=\"0.000000\"\nWingArea=\"10.500000\"\nWeGlideAircraftType=\"479\"\n");

	CHECK(!plane_load(&pl, dirs) && !pl.valid && pl.profile[0] == '\0', "no profile: no plane");

	snprintf(p, sizeof(p), "%s/openvario.prf", dir);
	put(p, "PilotName=\"x\"\nPlanePath=\"%LOCAL_PATH%\\\\planes\\\\D-0000.xcp\"\n");
	CHECK(plane_load(&pl, dirs) && pl.valid, "profile with PlanePath: plane read");
	plane_describe(&pl, s, sizeof(s)); printf("  %s\n", s);
	CHECK(fabsf(pl.mass - 325.0f) < 0.01f && pl.ballast_max == 0.0f && fabsf(pl.wing_area - 10.5f) < 0.01f,
	      "mass = empty 235 + crew 90 (XCSoar default), no water, 10.5 m2");
	CHECK(fabsf(plane_aoa_coeff(&pl) - 325.0f / (10.5f * 5.5f)) < 0.01f, "AoA coeff = mass / (wing area * 5.5)");
	CHECK(pl.polar_v[2] == 150.0f && fabsf(pl.polar_w[2] + 1.44f) < 0.001f && pl.polar_ref_mass == 361.0f,
	      "polar read");
	CHECK(!plane_load(&pl, dirs), "unchanged: nothing new");

	/* crew mass of the profile; folder written "Planes" */
	{
		char q[300];
		snprintf(p, sizeof(p), "%s/planes", dir);
		snprintf(q, sizeof(q), "%s/Planes", dir);
		if (rename(p, q) != 0) abort();
	}
	sleep(1);
	snprintf(p, sizeof(p), "%s/openvario.prf", dir);
	put(p, "CrewWeightTemplate=\"80\"\nPlanePath=\"%LOCAL_PATH%\\\\planes\\\\D-0000.xcp\"\n");
	CHECK(plane_load(&pl, dirs) && pl.valid && fabsf(pl.mass - 315.0f) < 0.01f,
	      "crew mass of the profile, plane folder with capital P found");

	/* a second, newer profile without a plane wins */
	sleep(1);
	snprintf(p, sizeof(p), "%s/other.prf", dir);
	put(p, "PilotName=\"y\"\n");
	CHECK(plane_load(&pl, dirs) && !pl.valid, "newest profile has no plane: none");
	plane_describe(&pl, s, sizeof(s)); printf("  %s\n", s);

	/* XCSoar 7.46 keeps the profiles in the folder "profiles" */
	sleep(1);
	snprintf(p, sizeof(p), "%s/profiles", dir);
	mkdir(p, 0755);
	snprintf(p, sizeof(p), "%s/profiles/default.prf", dir);
	put(p, "CrewWeightTemplate=\"75\"\nPlanePath=\"%LOCAL_PATH%\\\\planes\\\\D-0000.xcp\"\n");
	CHECK(plane_load(&pl, dirs) && pl.valid && fabsf(pl.mass - 310.0f) < 0.01f,
	      "profile in the folder profiles (XCSoar 7.46) found");
	plane_describe(&pl, s, sizeof(s)); printf("  %s\n", s);

	printf(fails ? "SOME FAILED\n" : "ALL OK\n");
	return fails != 0;
}
