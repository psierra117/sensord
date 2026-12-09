#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
# Select the vario XCSoar gets from sensord_fusion ($PLARV on device A, also
# used for the audio vario)
#   classic:  vario as the classic sensord (Kalman filter, TEK pressure)
#   enhanced: Vario Enhanced, the best stage that is ready (GNSS/INS or IMU)
#   toggle:  switch between both
#   status:  print the current mode
# The fusion keeps running in both modes (LARUS output, wind, raw log), so
# switching is instant and works in flight: sensord re-reads the setting on
# SIGHUP without a restart. Only the first switch from a config without
# vario fusion restarts sensord.

# the target of the link to the data partition: sed -i must not replace
# the link by a file
CONF=$(readlink -f /opt/conf/sensord.conf)
UNIT=sensord.service

current() {
	sed -n 's/^[[:space:]]*vario_fusion[[:space:]]\+\([a-z]*\).*/\1/p' "$CONF" | tail -n 1
}

cur=$(current)
case "$1" in
	classic|kalman) mode=on ;;
	enhanced|fusion) mode=te ;;
	toggle) if [ "$cur" = te ]; then mode=on; else mode=te; fi ;;
	status|"")
		if [ "$cur" = te ]; then echo enhanced; else echo classic; fi
		exit 0 ;;
	*) echo "usage: $0 classic|enhanced|toggle|status" >&2; exit 2 ;;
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

if [ "$mode" = te ]; then echo enhanced; else echo classic; fi
