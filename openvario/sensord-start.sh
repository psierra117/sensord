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

if [ "$variant" = fusion ] && [ -x /opt/bin/sensord_fusion ]; then
	exec /opt/bin/sensord_fusion "$@"
fi
exec /opt/bin/sensord_classic "$@"
