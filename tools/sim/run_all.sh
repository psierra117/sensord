#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
# Simulate all scenarios, replay them and print the metrics.
# usage: tools/sim/run_all.sh OUTDIR [fusion_replay options]
set -e
out=$1; shift
here=$(dirname "$0")
mkdir -p "$out"
first=1
for s in glide pullup thermal turbulence mixed; do
	[ -f "$out/$s.csv" ] || python3 -I "$here/simulate.py" "$s" "$out/$s"
	./fusion_replay "$@" "$out/$s.csv" > "$out/$s.replay.csv"
	if [ $first = 1 ]; then q=""; first=0; else q="--quiet"; fi
	python3 -I "$here/evaluate.py" "$out/$s.truth.csv" "$out/$s.replay.csv" --plot "$out/$s.png" $q
done
