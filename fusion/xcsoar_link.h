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
 * Additional TCP connections to XCSoar (client side, XCSoar listens),
 * non-blocking so the measurement loop never waits: connects in the
 * background, reconnects after XCSoar restarts, drops data it cannot send.
 */

#pragma once

#include <stdbool.h>

#define LINK_RX_SIZE 4096

typedef struct {
	const char *name;
	int port;              // 0 = not used
	int fd;
	bool connecting;
	bool connected;
	double next_try;       // monotonic time of the next connection attempt
	char rx[LINK_RX_SIZE];
	int rx_len;
	unsigned long lines;
	unsigned long dropped;
} t_xcsoar_link;

void link_init(t_xcsoar_link *link, const char *name, int port);

// call every loop: connects / reconnects (non-blocking)
void link_poll(t_xcsoar_link *link);

// send a complete sentence, returns 0 if sent
int link_send(t_xcsoar_link *link, const char *s);

// read what is there and call cb for every complete line; returns lines
int link_read_lines(t_xcsoar_link *link, void (*cb)(const char *line, void *ctx), void *ctx);

// lines from a socket that is not managed here (the main $POV connection)
int fd_read_lines(int fd, char *buf, int *len, int size,
		  void (*cb)(const char *line, void *ctx), void *ctx);
