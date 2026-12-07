#!/bin/sh
# Select the vario XCSoar gets from sensord_fusion ($POV,E, used for the audio vario)
#   classic:  vario as the original sensord (Kalman filter, TEK pressure)
#   enhanced: inertial vario fusion (IMU + pressures)
#   toggle:  switch between both
#   status:  print the current mode
# The fusion keeps running in both modes (LARUS output, wind, raw log), so
# switching is instant and works in flight: sensord re-reads the setting on
# SIGHUP without a restart. Only the first switch from a config without
# vario fusion restarts sensord.

CONF=/opt/conf/sensord_fusion.conf
UNIT=sensord-fusion.service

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

# only if sensord_fusion is the running sensor daemon; never start it here
# (that would stop the classic sensord)
if systemctl -q is-active "$UNIT"; then
	if [ -n "$cur" ]; then
		systemctl kill -s HUP "$UNIT"
	else
		# fusion was not configured: restart with it (calibrates the
		# gyro, the glider should stand still for a few seconds)
		systemctl restart "$UNIT"
	fi
fi

if [ "$mode" = te ]; then echo enhanced; else echo classic; fi
