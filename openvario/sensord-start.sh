#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
# Installed as /opt/bin/sensord: starts the sensor daemon that the config
# file selects with "sensord_variant classic|fusion" (default: classic).
#   classic  the classic sensord (/opt/bin/sensord_classic)
#   fusion   sensord_fusion with the IMU (/opt/bin/sensord_fusion)
# All arguments are passed on unchanged, so sensord.service and
# sensord@.service run either one. Switch with sensord-variant.

conf=/opt/conf/sensord.conf
prev=
for arg in "$@"; do
	[ "$prev" = "-c" ] && conf=$arg
	prev=$arg
done

variant=$(sed -n 's/^[[:space:]]*sensord_variant[[:space:]]\{1,\}\([a-z]*\).*/\1/p' \
	"$conf" 2>/dev/null | tail -n 1)

# OpenSoar has no system tools: its quick menu overlay (sensor daemon,
# IMU calibration, vario and nav source) goes into its data directory,
# for both variants, once OpenSoar has created that directory
osd=/home/root/data/OpenSoarData
xci=/usr/share/sensord-fusion/FusionOpenSoar.xci
if [ -d "$osd" ] && [ -f "$xci" ] && ! cmp -s "$xci" "$osd/FusionOpenSoar.xci"; then
	cp "$xci" "$osd/FusionOpenSoar.xci" 2>/dev/null && sync
fi

if [ "$variant" = fusion ] && [ -x /opt/bin/sensord_fusion ]; then
	exec /opt/bin/sensord_fusion "$@"
fi
exec /opt/bin/sensord_classic "$@"
