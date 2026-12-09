#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
# Standard setup in the simulator: own receiver at 10 Hz (Single-GNSS,
# --dgnss for Dual-GNSS), six sides in the workshop, mounting measured on
# the ground, magnetometer turned on the main wheel with a GNSS position.
# Then flights, each replayed with our fusion and Larus, evaluated per
# quantity (evaluate_all.py).
#
# usage: [OPTS="replay options"] tools/sim/run_standard.sh OUTDIR [scenario:seed ...]
#   e.g. OPTS="-F 32" tools/sim/run_standard.sh /tmp/std
#        tools/sim/run_standard.sh /tmp/std xc:1 turbulence:2 winch:3
# Run from the sensord folder after "make fusion_replay". Logs and results
# stay in OUTDIR (about 15 MB per flight); existing logs are reused.
# Device: DEVICE (default: device 7 with 1 m/s^2 accelerometer offsets),
# panel tilt TILT (default 10 deg), DGNSS=1 for two antennas.
set -e
out=${1:?usage: [OPTS=...] $0 OUTDIR [scenario:seed ...]}
shift
opts=${OPTS:-}
runs=("$@")
[ ${#runs[@]} -eq 0 ] && runs=(xc:1 xc:2 mixed:1 mixed:2 turbulence:1 turbulence:2 winch:1 winch:2 winch:3)
dev=${DEVICE:---device 7 --acc-bias 1.0}
sim="$dev --tilt ${TILT:-10}"
pos=50,8.5
here=$(dirname "$0")
mkdir -p "$out"

# workshop and ground session (once)
if [ ! -f "$out/cal" ]; then
	# shellcheck disable=SC2086
	python3 "$here/sixpos.py" "$out/ws" $dev > /dev/null
	./fusion_replay -C "$out/cal" "$out/ws.csv" > /dev/null 2>&1
	# shellcheck disable=SC2086
	python3 "$here/simulate.py" groundcal "$out/gc" --seed 1 $sim > /dev/null
	./fusion_replay -c "$out/cal" -C "$out/cal" -W 2 -m -P $pos "$out/gc.csv" 2>&1 > /dev/null |
		grep -E 'mounting trim|magnetometer ground' || true
fi
grep -v '^#' "$out/cal"

first=1
for r in "${runs[@]}"; do
	sc=${r%:*}
	seed=${r#*:}
	skip=60
	[ "$sc" = winch ] && skip=53
	p=$out/$sc$seed
	# shellcheck disable=SC2086
	[ -f "$p.csv" ] || python3 "$here/simulate.py" "$sc" "$p" --seed "$seed" $sim --gnss10 ${DGNSS:+--dgnss} > /dev/null
	# shellcheck disable=SC2086
	./fusion_replay -L -c "$out/cal" -P $pos -G "$p.gnss.csv" $opts "$p.csv" > "$p.r.csv" 2> "$p.r.log"
	python3 "$here/evaluate_all.py" "$p.truth.csv" "$p.r.csv" --skip $skip ${first:+--header}
	first=""
done
