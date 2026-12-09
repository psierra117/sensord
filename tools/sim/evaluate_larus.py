#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
"""Compare the Larus navigator (Single-/Dual-GNSS) with our 1 Hz fusion on one run.

Usage: evaluate_larus.py TRUTH.csv REPLAY.csv [--skip 60] [--quiet]

REPLAY.csv comes from fusion_replay -G OUT_PREFIX.gnss.csv (simulate.py
--gnss10 [--dgnss]). Prints per method: roll/pitch/heading RMS error (deg),
TE vario RMS against the true TE vario smoothed over 1 s and against the
air mass (as evaluate.py "air1s"), wind vector RMS error (m/s); all after
SKIP seconds while Larus is in use (released). "ours" is our fusion (with
-G aided by the receiver as in sensord_fusion, -F 0: as with FLARM-GNSS);
"sent" is what XCSoar gets while Larus is in use with vario Fusion
selected (attitude, heading, wind and vario from ours; vario Larus is the
"larus" row). Also: "use" = share of the airborne time after
SKIP in which Larus is in use, "rmax"/"pmax" = largest roll/pitch error
while in use (what XCSoar would show), "first" = first time in use (s).
"""
import argparse
import os

import numpy as np

from evaluate import load, smooth


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def rms(x):
    x = x[np.isfinite(x)]
    return float(np.sqrt(np.mean(x * x))) if len(x) else float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("truth")
    ap.add_argument("replay")
    ap.add_argument("--skip", type=float, default=60.0)
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()

    tr = load(a.truth)
    rp = load(a.replay)
    idx = np.clip(np.searchsorted(tr["t"], rp["t"]), 0, len(tr) - 1)
    tr = tr[idx]
    t = rp["t"]
    dt = np.median(np.diff(t))
    in_use = rp["l_ok"] > 0
    k = (t > a.skip) & in_use

    te1 = smooth(tr["te_vario"], int(1.0 / dt))
    air1 = smooth(tr["w_air_up"] - (tr["netto_free"] - tr["te_vario"]), int(1.0 / dt))
    airborne = tr["tas"] > 15.0
    use = np.sum(k & airborne) / max(1, np.sum((t > a.skip) & airborne))
    first = t[in_use][0] if np.any(in_use) else float("nan")
    k &= airborne

    rows = []
    for name, roll, pitch, hdg, vario, wn, we in (
            ("ours", "roll_deg", "pitch_deg", "heading_deg", "te_new", "wind_n", "wind_e"),
            ("larus", "l_roll_deg", "l_pitch_deg", "l_heading_deg", "l_vario", "l_wind_n", "l_wind_e"),
            ("larus_avg", None, None, None, "l_vario_avg", "l_wind_avg_n", "l_wind_avg_e"),
            ("sent", "roll_deg", "pitch_deg", "heading_deg", "te_new", "wind_n", "wind_e")):
        r = dict(name=name)
        r["roll"] = rms(rp[roll][k] - tr["roll_deg"][k]) if roll else float("nan")
        r["pitch"] = rms(rp[pitch][k] - tr["pitch_deg"][k]) if pitch else float("nan")
        r["hdg"] = rms(wrap(rp[hdg][k] - tr["heading_deg"][k])) if hdg else float("nan")
        if name == "larus_avg":
            r["te1"] = r["air1"] = float("nan")
        else:
            r["te1"] = rms(rp[vario][k] - te1[k])
            r["air1"] = rms(rp[vario][k] - air1[k])
        r["wind"] = rms(np.hypot(rp[wn][k] - tr["wind_n"][k], rp[we][k] - tr["wind_e"][k]))
        r["rmax"] = float(np.max(np.abs(rp[roll][k] - tr["roll_deg"][k]))) if roll and np.any(k) else float("nan")
        r["pmax"] = float(np.max(np.abs(rp[pitch][k] - tr["pitch_deg"][k]))) if pitch and np.any(k) else float("nan")
        rows.append(r)

    run = os.path.basename(a.truth).replace(".truth.csv", "")
    if not a.quiet:
        print("%-14s %-9s %6s %6s %6s %6s %6s %6s %6s %6s %5s %6s" % (
            "run", "method", "roll", "pitch", "hdg", "te1s", "air1s", "wind", "rmax", "pmax", "use", "first"))
    for r in rows:
        print("%-14s %-9s %6.2f %6.2f %6.2f %6.3f %6.3f %6.2f %6.1f %6.1f %5.2f %6.0f" % (
            run, r["name"], r["roll"], r["pitch"], r["hdg"], r["te1"], r["air1"], r["wind"],
            r["rmax"], r["pmax"], use, first))


if __name__ == "__main__":
    main()
