#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
# Text for the XCSoar quick menu entries of Fusion.xci (shown by the Lua
# scripts in /usr/share/sensord-fusion):
#   status  what sensord fusion uses and sends right now
#   toggle  select the next vario (Classic, Fusion, Larus), then the status
# With the classic sensord running, toggle changes nothing.

STATUS=/run/sensord-fusion-status

fusion_running() {
	systemctl -q is-active sensord.service && pidof sensord_fusion >/dev/null
}

classic_note() {
	echo "The classic sensord is running."
	echo "The vario selection only works with sensord fusion."
	echo "Select it on the ground: Config > Setup > System Tools >"
	echo "Sensor daemon: sensord fusion"
}

show_status() {
	if [ ! -f "$STATUS" ] || [ $(( $(date +%s) - $(stat -c %Y "$STATUS") )) -gt 5 ]; then
		echo "sensord fusion: no status yet (just started?)"
		echo "Vario selected: $(/usr/bin/sensord-fusion-vario-mode status)"
		return
	fi
	cat "$STATUS"
}

case "$1" in
	status)
		if fusion_running; then
			echo "sensord fusion"
			show_status
		else
			classic_note
		fi ;;
	toggle)
		if ! fusion_running; then
			classic_note
			exit 0
		fi
		mode=$(/usr/bin/sensord-fusion-vario-mode toggle)
		case "$mode" in
			fusion) echo "Vario FUSION selected (IMU and pressures)" ;;
			larus) echo "Vario LARUS selected (GNSS/INS, own receiver)" ;;
			*) echo "Vario CLASSIC selected (pressures only)" ;;
		esac
		# sensord_fusion writes the status right after the switch
		sleep 1
		echo
		show_status ;;
	*)
		echo "usage: $0 status|toggle" >&2
		exit 2 ;;
esac
