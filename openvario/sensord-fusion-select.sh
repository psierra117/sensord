#!/bin/sh
# Select the sensor daemon: the classic sensord or sensord_fusion.
#   classic  enable and start sensord, disable sensord_fusion
#   fusion   enable and start sensord_fusion, disable sensord
#   status   print the running one
# Only one of both may run (both read the same sensors). The choice is kept
# over a reboot because the other unit is disabled, not only stopped.

case "$1" in
	classic)
		systemctl disable --now sensord-fusion.service
		systemctl enable --now sensord.service
		echo "Classic sensord selected." ;;
	fusion)
		systemctl disable --now sensord.service
		systemctl enable --now sensord-fusion.service
		echo "sensord fusion selected. Keep the device still for a few seconds (gyro)." ;;
	status|"")
		if systemctl -q is-active sensord-fusion.service; then
			echo fusion
		elif systemctl -q is-active sensord.service; then
			echo classic
		else
			echo none
		fi ;;
	*) echo "usage: $0 classic|fusion|status" >&2; exit 2 ;;
esac
