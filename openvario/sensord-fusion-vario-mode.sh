#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
# Select the vario XCSoar gets from sensord_fusion ($PLARV on device A, also
# used for the audio vario), to find out in flight which is closest to the
# real climb:
#   classic: vario as the classic sensord (Kalman filter, TEK pressure)
#   fusion:  IMU and pressures (sensord_fusion)
#   larus:   GNSS/INS vario of the Larus navigator (needs the own receiver)
#   toggle:  next one: classic -> fusion -> larus -> classic
#   status:  print the selected one
# A selected vario that is not ready sends Classic (the status says why).
# With "nav" first: the source of attitude, heading and wind instead
# (nav_source):
#   nav fusion|larus|toggle|status
# Larus needs the own receiver; while it is not ready, Fusion is sent.
# The fusion keeps running in all modes (LARUS output, wind, raw log), so
# switching is instant and works in flight: sensord re-reads the setting on
# SIGHUP without a restart. Only the first switch from a config without
# vario fusion restarts sensord.

# the target of the link to the data partition: sed -i must not replace
# the link by a file
CONF=$(readlink -f /opt/conf/sensord.conf)
UNIT=sensord.service

if [ "$1" = nav ]; then
	shift
	case "$1" in
		fusion|larus) mode=$1 ;;
		toggle)
			if grep -q '^[[:space:]]*nav_source[[:space:]]\+larus' "$CONF"; then
				mode=fusion
			else
				mode=larus
			fi ;;
		status|"")
			if grep -q '^[[:space:]]*nav_source[[:space:]]\+larus' "$CONF"; then
				echo larus
			else
				echo fusion
			fi
			exit 0 ;;
		*) echo "usage: $0 nav fusion|larus|toggle|status" >&2; exit 2 ;;
	esac
	if grep -q '^[[:space:]]*nav_source' "$CONF"; then
		sed -i "s/^[[:space:]]*nav_source.*/nav_source $mode/" "$CONF"
	else
		printf '\n# set by sensord-fusion-vario-mode\nnav_source %s\n' "$mode" >> "$CONF"
	fi
	sync
	if systemctl -q is-active "$UNIT" && pidof sensord_fusion >/dev/null; then
		systemctl kill -s HUP "$UNIT"
	fi
	echo "$mode"
	exit 0
fi

current() {
	m=$(sed -n 's/^[[:space:]]*vario_fusion[[:space:]]\+\([a-z]*\).*/\1/p' "$CONF" | tail -n 1)
	case "$m" in
		"") ;;
		te|fusion) echo fusion ;;
		larus) echo larus ;;
		*) echo classic ;;
	esac
}

cur=$(current)
case "$1" in
	classic|kalman) mode=classic ;;
	fusion|enhanced) mode=fusion ;;
	larus) mode=larus ;;
	toggle)
		case "$cur" in
			fusion) mode=larus ;;
			larus) mode=classic ;;
			*) mode=fusion ;;
		esac ;;
	status|"")
		echo "${cur:-classic}"
		exit 0 ;;
	*) echo "usage: $0 classic|fusion|larus|toggle|status" >&2; exit 2 ;;
esac

if [ -n "$cur" ]; then
	sed -i "s/^[[:space:]]*vario_fusion.*/vario_fusion $mode/" "$CONF"
else
	printf '\n# set by sensord-fusion-vario-mode\nvario_fusion %s\n' "$mode" >> "$CONF"
fi
sync

# only if sensord_fusion is the running sensor daemon; never start or
# select it here
if systemctl -q is-active "$UNIT" && pidof sensord_fusion >/dev/null; then
	if [ -n "$cur" ]; then
		systemctl kill -s HUP "$UNIT"
	else
		# fusion was not configured: restart with it (calibrates the
		# gyro, the glider should stand still for a few seconds)
		systemctl restart "$UNIT"
	fi
fi

echo "$mode"
