#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
# IMU calibration of sensord_fusion (procedures after the Larus flight sensor)
#
#   status   print the calibration state once
#   watch    show it live (any key ends)
#   start    six side accelerometer calibration: forget the sides measured
#            so far; then lay the device on each of its six sides for 5 s
#   mount    measure the mounting on the ground: aircraft wings level, tail
#            raised to flight attitude (reference line of the weighing
#            report level), nobody moving it for 10 s
#   compass  magnetometer ground calibration ("compass swing"): all
#            instruments and radios on as in flight (radio not transmitting),
#            away from hangars, cars and steel, turn the aircraft slowly
#            on its main wheel once (more than a full turn); GNSS position from the
#            FLARM or the USB receiver for the earth field model
#   reset    delete the stored calibration (file, Larus magnetometer
#            calibration and sensorboard EEPROM) and restart sensord
#   menu     dialog menu (terminal)
#
# start, mount and compass take --follow: print the progress (only lines that
# changed) until the measurement is complete. The XCSoar system tools
# (Config > Setup > System Tools) use this, as they show the output of a
# tool without taking keyboard input.
#
# The dialog menu works with the SteFly remote stick in keyboard mode (Fn
# toggles mouse / keyboard): joystick up/down, joystick press = Enter,
# X short = ESC (back).
# Do not hold the joystick pressed for more than 1 s (resets the stick).
#
# The results are used at once (on the ground) and stored in sensord.cal
# next to the sensord configuration (on the data partition). The six sides and the ground measurement
# also go to the EEPROM of the sensorboard (only when one of them is done),
# so they stay with the board; the roll offset learned in flight only goes
# to the file.

UNIT=sensord.service
STATUS=/run/sensord-fusion-imucal
CONF=$(readlink -f /opt/conf/sensord.conf)
CALFILE=${CONF%.conf}.cal
LARUSFILE=${CONF%.conf}.larus
SENSORD=/opt/bin/sensord_fusion
SELECT="Config > Setup > System Tools > Sensor daemon: sensord fusion"

# sensord.service runs sensord_fusion (sensord_variant fusion)
running() {
	systemctl -q is-active "$UNIT" && pidof sensord_fusion >/dev/null
}

show_status() {
	if ! running; then
		echo "sensord_fusion is not running."
		echo "Select it in XCSoar: $SELECT"
		return 1
	fi
	if [ ! -f "$STATUS" ] || [ $(( $(date +%s) - $(stat -c %Y "$STATUS") )) -gt 5 ]; then
		echo "No status from sensord_fusion yet (IMU missing, or just started)."
		return 1
	fi
	echo "Vario mode: $(/usr/bin/sensord-fusion-vario-mode status)"
	cat "$STATUS"
}

signal() {
	if ! running; then
		echo "sensord_fusion is not running. Select it in XCSoar: $SELECT"
		return 1
	fi
	systemctl kill -s "$1" "$UNIT"
}

do_reset() {
	local was_running=
	# stop first: sensord_fusion would write the file again
	if running; then
		was_running=1
		systemctl stop "$UNIT"
	fi
	rm -f "$CALFILE" "$CALFILE.tmp" "$LARUSFILE" "$LARUSFILE.tmp"
	sync
	# the block after the data of the classic sensord (0x80..0xbf)
	if ! "$SENSORD" -E >/dev/null 2>&1; then
		echo "Sensorboard EEPROM not erased (not found?)."
	fi
	if [ -n "$was_running" ]; then
		systemctl start "$UNIT"
	fi
	echo "Calibration deleted. Keep the device still for a few seconds (gyro)."
}

# follow sides|mount START_TIME: print progress until done
follow() {
	local what=$1 t0=$2 limit pattern sel key last="" i=0
	case "$what" in
		sides) limit=600; pattern='^(Six sides:|  now:|Last message:)' ;;
		compass) limit=420; pattern='^(Magnetometer:|Last message:)' ;;
		*)     limit=90;  pattern='^(Mounting:|  ground measurement:|Last message:)' ;;
	esac
	while [ "$i" -lt "$limit" ]; do
		sleep 1
		i=$((i + 1))
		if ! running; then
			echo "sensord_fusion stopped."
			return 1
		fi
		# skip states written before the command was given
		[ -f "$STATUS" ] && [ "$(stat -c %Y "$STATUS")" -gt "$t0" ] || continue
		sel=$(grep -E "$pattern" "$STATUS")
		# the seconds counters alone are no news
		key=$(printf '%s\n' "$sel" | sed -E 's/,? \(?[0-9]+ of [0-9]+ s\)?//')
		if [ "$key" != "$last" ]; then
			printf '%s\n\n' "$sel"
			last=$key
		fi
		case "$what" in
			sides)
				if grep -q '^Six sides: complete' "$STATUS"; then
					grep -A1 '^Accelerometer:' "$STATUS"
					return 0
				fi ;;
			compass)
				if grep -q '^Last message: magnetometer ground calibration: done' "$STATUS"; then
					return 0
				fi
				if grep -Eq '^Last message: magnetometer ground calibration: (failed|not started)' "$STATUS"; then
					return 1
				fi ;;
			*)
				if grep -q '^  ground measurement: done' "$STATUS"; then
					return 0
				fi
				if grep -q '^  ground measurement: FAILED' "$STATUS"; then
					return 1
				fi ;;
		esac
	done
	echo "No result after $limit s."
	return 1
}

watch_status() {
	while true; do
		if [ -n "$DIALOG" ]; then
			dialog --backtitle "OpenVario" --title "[ IMU calibration - Enter or X: back ]" \
				--infobox "$(show_status 2>&1)" 0 0
		else
			clear
			show_status
			echo
			echo "(Enter or X: back)"
		fi
		if read -r -s -n 1 -t 1 _; then
			# arrow keys send several bytes: drop the rest
			while read -r -s -n 1 -t 0.1 _; do :; done
			break
		fi
	done
}

menu() {
	local choice tmp
	DIALOG=1
	# dialog draws on stdout and writes the choice to stderr; stderr may
	# go to the journal, so the choice goes to a file
	tmp=$(mktemp) || return 1
	trap 'rm -f "$tmp"' RETURN
	while true; do
		dialog --backtitle "OpenVario" --title "[ IMU calibration (sensord fusion) ]" \
			--menu "Accelerometer: once per device, six sides on a table.\nMounting: in the aircraft, wings level, tail up to flight attitude.\nMagnetometer: turn the aircraft once on its main wheel.\nStick: up/down, press = select, X = back" 0 0 6 \
			Status "Show the calibration live" \
			Sides  "Start six side calibration (device on each side 5 s)" \
			Mount  "Measure the mounting on the ground (10 s at rest)" \
			Compass "Magnetometer: turn the aircraft on its main wheel" \
			Reset  "Delete the calibration, start over" \
			Back   "Back" 2>"$tmp" || return 0
		choice=$(cat "$tmp")
		case "$choice" in
			Status) watch_status ;;
			Sides)  signal USR1; watch_status ;;
			Mount)  signal USR2; watch_status ;;
			Compass) signal RTMIN+1; watch_status ;;
			Reset)
				dialog --backtitle "OpenVario" --defaultno --yesno "Delete the IMU calibration (accelerometer, mounting, magnetometer)?" 0 0 &&
					dialog --backtitle "OpenVario" --infobox "$(do_reset 2>&1)" 0 0 && sleep 3 ;;
			*) return 0 ;;
		esac
	done
}

case "$1" in
	status|"") show_status ;;
	watch) watch_status ;;
	start|sides)
		t0=$(date +%s)
		signal USR1 || exit 1
		echo "Six side calibration started: lay the device on each side for 5 s"
		if [ "$2" = "--follow" ]; then follow sides "$t0"; fi ;;
	mount)
		t0=$(date +%s)
		signal USR2 || exit 1
		echo "Mounting measurement started: keep the aircraft at rest for 10 s"
		if [ "$2" = "--follow" ]; then follow mount "$t0"; fi ;;
	compass)
		t0=$(date +%s)
		signal RTMIN+1 || exit 1
		echo "Magnetometer ground calibration started: turn the aircraft slowly once on its main wheel"
		if [ "$2" = "--follow" ]; then follow compass "$t0"; fi ;;
	reset) do_reset ;;
	menu) menu ;;
	*) echo "usage: $0 status|watch|start [--follow]|mount [--follow]|compass [--follow]|reset|menu" >&2; exit 2 ;;
esac
