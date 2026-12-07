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

#include "xcsoar_link.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#define RETRY_S 2.0

static double now_s(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec * 1e-9;
}

void link_init(t_xcsoar_link *link, const char *name, int port)
{
	memset(link, 0, sizeof(*link));
	link->name = name;
	link->port = port;
	link->fd = -1;
}

static void link_close(t_xcsoar_link *link, const char *why)
{
	if (link->fd >= 0)
		close(link->fd);
	if (link->connected)
		fprintf(stderr, "%s: connection to port %d closed (%s)\n", link->name, link->port, why);
	link->fd = -1;
	link->connected = false;
	link->connecting = false;
	link->rx_len = 0;
	link->next_try = now_s() + RETRY_S;
}

void link_poll(t_xcsoar_link *link)
{
	struct sockaddr_in server;
	double now;

	if (link->port <= 0 || link->connected)
		return;

	if (link->connecting) {
		struct pollfd pfd = { .fd = link->fd, .events = POLLOUT };
		int err = 0;
		socklen_t len = sizeof(err);

		if (poll(&pfd, 1, 0) <= 0)
			return;
		if (getsockopt(link->fd, SOL_SOCKET, SO_ERROR, &err, &len) < 0 || err != 0) {
			link_close(link, "connect failed");
			return;
		}
		link->connecting = false;
		link->connected = true;
		fprintf(stderr, "%s: connected to XCSoar port %d\n", link->name, link->port);
		return;
	}

	now = now_s();
	if (now < link->next_try)
		return;
	link->next_try = now + RETRY_S;

	link->fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
	if (link->fd < 0)
		return;
	memset(&server, 0, sizeof(server));
	server.sin_family = AF_INET;
	server.sin_addr.s_addr = inet_addr("127.0.0.1");
	server.sin_port = htons(link->port);
	if (connect(link->fd, (struct sockaddr *)&server, sizeof(server)) == 0) {
		link->connected = true;
		fprintf(stderr, "%s: connected to XCSoar port %d\n", link->name, link->port);
	} else if (errno == EINPROGRESS) {
		link->connecting = true;
	} else {
		close(link->fd);
		link->fd = -1;
	}
}

int link_send(t_xcsoar_link *link, const char *s)
{
	size_t len = strlen(s);
	ssize_t n;

	if (!link->connected)
		return -1;
	n = send(link->fd, s, len, MSG_NOSIGNAL | MSG_DONTWAIT);
	if (n == (ssize_t)len)
		return 0;
	if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
		// XCSoar does not read fast enough: drop, never block the loop
		link->dropped++;
		return -1;
	}
	link_close(link, n < 0 ? strerror(errno) : "short write");
	return -1;
}

int fd_read_lines(int fd, char *buf, int *len, int size,
		  void (*cb)(const char *line, void *ctx), void *ctx)
{
	int lines = 0;

	for (;;) {
		ssize_t n = recv(fd, buf + *len, size - 1 - *len, MSG_DONTWAIT);
		char *start, *nl;

		if (n == 0)
			return -1;           // closed by the other side
		if (n < 0)
			return (errno == EAGAIN || errno == EWOULDBLOCK) ? lines : -1;
		*len += n;
		buf[*len] = '\0';

		start = buf;
		while ((nl = strpbrk(start, "\r\n")) != NULL) {
			*nl = '\0';
			if (nl > start) {
				cb(start, ctx);
				lines++;
			}
			start = nl + 1;
		}
		*len -= start - buf;
		memmove(buf, start, *len);
		if (*len >= size - 1)
			*len = 0;            // garbage without line end
	}
}

int link_read_lines(t_xcsoar_link *link, void (*cb)(const char *line, void *ctx), void *ctx)
{
	int n;

	if (!link->connected)
		return 0;
	n = fd_read_lines(link->fd, link->rx, &link->rx_len, LINK_RX_SIZE, cb, ctx);
	if (n < 0) {
		link_close(link, "closed by XCSoar");
		return 0;
	}
	link->lines += n;
	return n;
}
