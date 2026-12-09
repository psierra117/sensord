#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
# Select the sensor daemon that sensord.service runs:
#   classic  the classic sensord (default)
#   fusion   sensord_fusion with the IMU
#   status   print the selected one
# The choice is the line "sensord_variant ..." in /opt/conf/sensord.conf,
# which the OpenVario keeps on the data partition, so it survives a reboot
# and a system update. If sensord is running it is restarted.
#
# XCSoar devices: sensord_fusion sends everything on device A (TCP port
# 8880, driver Larus); the classic sensord needs a device with TCP port
# 4353, driver OpenVario (device B).
#
# sensord_fusion is not made for variod: selecting it disables variod.
# Going back to classic enables variod again if OpenSoar is the selected
# application, as the OpenVario menu does.

CONF=$(readlink -f /opt/conf/sensord.conf)
UNIT=sensord.service

current() {
	sed -n 's/^[[:space:]]*sensord_variant[[:space:]]\{1,\}\([a-z]*\).*/\1/p' \
		"$CONF" 2>/dev/null | tail -n 1
}

set_variant() {
	if grep -q '^[[:space:]]*sensord_variant' "$CONF"; then
		sed -i "s/^[[:space:]]*sensord_variant.*/sensord_variant $1/" "$CONF"
	else
		printf '\n# sensor daemon: classic or fusion (set by sensord-variant)\nsensord_variant %s\n' \
			"$1" >> "$CONF"
	fi
}

# a config from before sensord_fusion has no IMU lines: add the defaults
add_fusion_defaults() {
	grep -q '^[[:space:]]*imu_sensor' "$CONF" && return 0
	cat >> "$CONF" <<-EOF

	# sensord_fusion defaults (added by sensord-variant)
	imu_sensor 0x68 1
	vario_fusion classic
	xcsoar_port 4353
	larus_output 8880
	gnss_input 8881
	EOF
}

main_app() {
	sed -n 's/^[[:space:]]*main_app=\(.*\)/\1/p' /boot/config.uEnv 2>/dev/null |
		tail -n 1 | tr -d '"'
}

restart_if_running() {
	if systemctl -q is-active "$UNIT"; then
		systemctl restart "$UNIT"
	fi
}

if [ ! -f "$CONF" ]; then
	echo "No sensord configuration at /opt/conf/sensord.conf." >&2
	exit 1
fi

case "$1" in
	fusion)
		add_fusion_defaults
		set_variant fusion
		sync
		systemctl disable --now variod.service 2>/dev/null
		restart_if_running
		echo "sensord fusion selected. Keep the device still for a few seconds (gyro)."
		echo "XCSoar: device A = TCP port 8880, driver Larus." ;;
	classic)
		set_variant classic
		sync
		restart_if_running
		if [ "$(main_app)" = OpenSoar ]; then
			systemctl enable --now variod.service 2>/dev/null
		fi
		echo "Classic sensord selected."
		echo "XCSoar: a device with TCP port 4353, driver OpenVario (device B)." ;;
	status|"")
		if [ "$(current)" = fusion ]; then echo fusion; else echo classic; fi ;;
	*)
		echo "usage: $0 classic|fusion|status" >&2
		exit 2 ;;
esac
