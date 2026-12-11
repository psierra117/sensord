#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
# Text for the XCSoar quick menu entries of Fusion.xci (shown by the Lua
# scripts in /usr/share/sensord-fusion):
#   status  what sensord fusion uses and sends right now
#   toggle  select the next vario (Classic, Fusion, Larus), then the status
#   navtoggle  attitude, heading and wind from Fusion or Larus, then the status
# With the classic sensord running, toggle changes nothing.
# For OpenSoar, which has no system tools (FusionOpenSoar.xci), also:
#   daemon     switch the sensor daemon (classic <-> sensord fusion)
#   cal status|six|mount|compass   IMU calibration (sensord-fusion-imucal)
# Both only on the ground: with sensord fusion running its status must
# say "Flight: on ground" (airspeed and GNSS ground speed low, fusion/flight.h).
# The measurements are not followed
# here (the quick menu would wait): "cal status" shows the progress.

STATUS=/run/sensord-fusion-status

fusion_running() {
	systemctl -q is-active sensord.service && pidof sensord_fusion >/dev/null
}

classic_note() {
	echo "The classic sensord is running."
	echo "The vario selection only works with sensord fusion."
	echo "Select it on the ground: XCSoar: Config > Setup > System Tools >"
	echo "Sensor daemon: sensord fusion; OpenSoar: quick menu Sensor daemon"
}

on_ground() {
	[ -f "$STATUS" ] && [ $(( $(date +%s) - $(stat -c %Y "$STATUS") )) -le 5 ] &&
		grep -q '^Flight: on ground' "$STATUS"
}

flying_note() {
	echo "Only on the ground (sensord fusion: airspeed and GNSS ground speed low for 10 s)."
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
	navtoggle)
		if ! fusion_running; then
			classic_note
			exit 0
		fi
		mode=$(/usr/bin/sensord-fusion-vario-mode nav toggle)
		case "$mode" in
			larus) echo "Attitude, heading and wind: LARUS selected (own receiver; Fusion until Larus is ready)" ;;
			*) echo "Attitude, heading and wind: FUSION selected" ;;
		esac
		sleep 1
		echo
		show_status ;;
	daemon)
		if fusion_running; then
			if ! on_ground; then
				flying_note
				exit 0
			fi
			/usr/bin/sensord-variant classic
		else
			/usr/bin/sensord-variant fusion
		fi ;;
	cal)
		if ! fusion_running; then
			echo "The classic sensord is running."
			echo "The IMU calibration needs sensord fusion (quick menu: Sensor daemon)."
			exit 0
		fi
		case "$2" in
			status) /usr/bin/sensord-fusion-imucal status ;;
			six|mount|compass)
				if ! on_ground; then
					flying_note
					exit 0
				fi
				case "$2" in
					six) /usr/bin/sensord-fusion-imucal start ;;
					*) /usr/bin/sensord-fusion-imucal "$2" ;;
				esac
				echo "Progress: quick menu IMU calibration status." ;;
			*)
				echo "usage: $0 cal status|six|mount|compass" >&2
				exit 2 ;;
		esac ;;
	*)
		echo "usage: $0 status|toggle|navtoggle|daemon|cal status|six|mount|compass" >&2
		exit 2 ;;
esac
