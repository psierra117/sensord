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

#include "plane.h"
#include <glob.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#define CREW_DEFAULT 90.0f      // kg, XCSoar default of CrewWeightTemplate
#define DCL_DALPHA   5.5f       // 1/rad, as fusion_aoa_coeff

/* value of Key="value" in an XCSoar profile or plane file */
static bool get_value(const char *path, const char *key, char *out, size_t size)
{
	char line[512];
	size_t n = strlen(key);
	FILE *f = fopen(path, "r");
	bool found = false;

	if (f == NULL)
		return false;
	while (!found && fgets(line, sizeof(line), f) != NULL) {
		char *v, *e;

		if (strncmp(line, key, n) != 0 || line[n] != '=')
			continue;
		v = line + n + 1;
		if (*v == '"')
			v++;
		e = v + strcspn(v, "\"\r\n");
		*e = '\0';
		snprintf(out, size, "%s", v);
		found = true;
	}
	fclose(f);
	return found;
}

static bool get_float(const char *path, const char *key, float *out)
{
	char v[64], *end;
	float x;

	if (!get_value(path, key, v, sizeof(v)))
		return false;
	x = strtof(v, &end);
	if (end == v)
		return false;
	*out = x;
	return true;
}

static time_t mtime(const char *path)
{
	struct stat st;

	return stat(path, &st) == 0 ? st.st_mtime : 0;
}

bool plane_read(t_plane *p, const char *xcp, const char *prf)
{
	char v[64];
	int n = 0;

	memset(p, 0, sizeof(*p));
	snprintf(p->file, sizeof(p->file), "%s", xcp);
	if (prf != NULL)
		snprintf(p->profile, sizeof(p->profile), "%s", prf);
	p->file_mtime = mtime(xcp);
	p->profile_mtime = prf != NULL ? mtime(prf) : 0;
	if (get_value(xcp, "Registration", v, sizeof(v)))
		snprintf(p->registration, sizeof(p->registration), "%s", v);
	if (get_value(xcp, "Type", v, sizeof(v)))
		snprintf(p->type, sizeof(p->type), "%s", v);
	get_float(xcp, "PlaneEmptyMass", &p->empty_mass);
	get_float(xcp, "MaxBallast", &p->ballast_max);
	get_float(xcp, "WingArea", &p->wing_area);
	get_float(xcp, "PolarReferenceMass", &p->polar_ref_mass);
	if (get_value(xcp, "PolarInformation", v, sizeof(v)))
		n = sscanf(v, "%f,%f,%f,%f,%f,%f", &p->polar_v[0], &p->polar_w[0], &p->polar_v[1],
			   &p->polar_w[1], &p->polar_v[2], &p->polar_w[2]);
	if (n != 6)
		memset(p->polar_v, 0, sizeof(p->polar_v));
	p->crew_mass = CREW_DEFAULT;
	if (prf != NULL)
		get_float(prf, "CrewWeightTemplate", &p->crew_mass);
	// as XCSoar: empty mass + crew; without empty mass the reference mass
	// of the polar (it includes a pilot)
	p->mass = p->empty_mass > 0.0f ? p->empty_mass + p->crew_mass : p->polar_ref_mass;
	if (p->ballast_max < 0.0f || p->ballast_max > 500.0f)
		p->ballast_max = 0.0f;
	p->valid = p->mass > 100.0f && p->mass < 1500.0f && p->wing_area > 5.0f && p->wing_area < 40.0f;
	return p->valid;
}

/* PlanePath of the profile: "%LOCAL_PATH%\planes\x.xcp" or absolute */
static bool plane_path(const char *prf, const char *dir, char *out, size_t size)
{
	static const char code[] = "%LOCAL_PATH%";
	char v[256], *r, *c;
	const char *sub[] = { "planes", "Planes" };
	const char *base;
	size_t i;

	if (!get_value(prf, "PlanePath", v, sizeof(v)) || v[0] == '\0')
		return false;
	for (c = v; *c; c++)
		if (*c == '\\')
			*c = '/';
	if (strncmp(v, code, sizeof(code) - 1) == 0) {
		r = v + sizeof(code) - 1;
		while (*r == '/')
			r++;
		snprintf(out, size, "%s/%s", dir, r);
	} else {
		snprintf(out, size, "%s", v);
	}
	if (mtime(out) != 0)
		return true;
	// folder written with another case (copied from a stick)
	base = strrchr(out, '/') ? strrchr(out, '/') + 1 : out;
	for (i = 0; i < sizeof(sub) / sizeof(sub[0]); i++) {
		char alt[1700];
		snprintf(alt, sizeof(alt), "%s/%s/%s", dir, sub[i], base);
		if (mtime(alt) != 0 && strlen(alt) < size) {
			memcpy(out, alt, strlen(alt) + 1);
			return true;
		}
	}
	return false;
}

bool plane_load(t_plane *p, const char *const *data_dirs)
{
	char best[512] = "", best_dir[512] = "", xcp[1100];
	time_t best_t = 0;
	t_plane n;
	int d;

	// the most recently changed profile of XCSoar or OpenSoar: in the
	// folder "profiles" (XCSoar 7.46) or in the data directory itself
	// (OpenSoar 7.44, XCSoar before 7.46)
	for (d = 0; data_dirs[d] != NULL; d++) {
		static const char *const where[] = { "/profiles", "" };
		size_t w;

		for (w = 0; w < sizeof(where) / sizeof(where[0]); w++) {
			char pat[600];
			glob_t gl;
			size_t i;

			snprintf(pat, sizeof(pat), "%s%s/*.prf", data_dirs[d], where[w]);
			if (glob(pat, 0, NULL, &gl) != 0)
				continue;
			for (i = 0; i < gl.gl_pathc; i++) {
				time_t t = mtime(gl.gl_pathv[i]);
				if (t > best_t) {
					best_t = t;
					snprintf(best, sizeof(best), "%s", gl.gl_pathv[i]);
					snprintf(best_dir, sizeof(best_dir), "%s", data_dirs[d]);
				}
			}
			globfree(&gl);
		}
	}
	if (best[0] == '\0' || !plane_path(best, best_dir, xcp, sizeof(xcp))) {
		bool changed = p->valid || strcmp(p->profile, best) != 0;
		memset(p, 0, sizeof(*p));
		snprintf(p->profile, sizeof(p->profile), "%s", best);
		return changed;
	}
	if (strcmp(best, p->profile) == 0 && strcmp(xcp, p->file) == 0 &&
	    best_t == p->profile_mtime && mtime(xcp) == p->file_mtime)
		return false;
	plane_read(&n, xcp, best);
	*p = n;
	return true;
}

float plane_aoa_coeff(const t_plane *p)
{
	return p->valid ? p->mass / (p->wing_area * DCL_DALPHA) : 0.0f;
}

void plane_describe(const t_plane *p, char *s, int size)
{
	if (!p->valid) {
		snprintf(s, (size_t)size, "Plane: %s", p->profile[0] == '\0' ? "no XCSoar/OpenSoar profile" :
			 p->file[0] == '\0' ? "no plane file in the profile" : "plane file incomplete");
		return;
	}
	snprintf(s, (size_t)size, "Plane: %s %s, %.0f kg without water (crew %.0f), water %.0f kg, "
		 "wing %.1f m2, AoA coeff %.2f", p->registration, p->type, p->mass,
		 p->empty_mass > 0.0f ? p->crew_mass : 0.0f, p->ballast_max, p->wing_area,
		 plane_aoa_coeff(p));
}
