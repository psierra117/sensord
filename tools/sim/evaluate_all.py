#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
"""Our fusion against Larus over the whole airborne time, per quantity.

Usage: evaluate_all.py TRUTH.csv REPLAY.csv [--skip 60] [--name RUN] [--header]

REPLAY.csv from fusion_replay (with -G for the Larus columns). Unlike
evaluate_larus.py this counts the whole airborne time after SKIP, not only
while Larus is in use. RMS errors: roll, pitch, heading (deg), wind (m/s),
vario air1s (m/s, against air mass climb minus glider sink, 1 s), w3d (m/s,
vertical air mass motion from the 3D wind triangle, column w_air) and the
mean of both varios ("mix"). Larus only while it runs. Winch launch: use
--skip 53 (release at 48 s, the vario on the winch does not count).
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
    ap.add_argument("--name")
    ap.add_argument("--header", action="store_true")
    a = ap.parse_args()

    tr = load(a.truth)
    rp = load(a.replay)
    idx = np.clip(np.searchsorted(tr["t"], rp["t"]), 0, len(tr) - 1)
    tr = tr[idx]
    t = rp["t"]
    n1 = int(1.0 / np.median(np.diff(t)))
    k = (t > a.skip) & (tr["tas"] > 15.0)
    air1 = smooth(tr["w_air_up"] - (tr["netto_free"] - tr["te_vario"]), n1)
    wair1 = smooth(tr["w_air_up"], n1)

    def row(roll, pitch, hdg, wn, we, vario, kk):
        return (rms(rp[roll][kk] - tr["roll_deg"][kk]), rms(rp[pitch][kk] - tr["pitch_deg"][kk]),
                rms(wrap(rp[hdg][kk] - tr["heading_deg"][kk])),
                rms(np.hypot(rp[wn][kk] - tr["wind_n"][kk], rp[we][kk] - tr["wind_e"][kk])),
                rms(rp[vario][kk] - air1[kk]))

    run = a.name or os.path.basename(a.truth).replace(".truth.csv", "")
    if a.header:
        print("%-14s %-6s %6s %6s %6s %6s %6s %6s %6s" % (
            "run", "method", "roll", "pitch", "hdg", "wind", "air1s", "w3d", "mix"))
    o = row("roll_deg", "pitch_deg", "heading_deg", "wind_n", "wind_e", "te_new", k)
    w3d = rms(rp["w_air"][k] - wair1[k]) if "w_air" in rp.dtype.names else float("nan")
    mix = float("nan")
    lines = [("ours", o, w3d)]
    if "l_vario" in rp.dtype.names:
        kl = k & (rp["l_run"] > 0)
        lines.append(("larus", row("l_roll_deg", "l_pitch_deg", "l_heading_deg", "l_wind_avg_n",
                                   "l_wind_avg_e", "l_vario", kl), float("nan")))
        mix = rms(0.5 * (rp["te_new"][kl] + rp["l_vario"][kl]) - air1[kl])
    for name, r, w in lines:
        print("%-14s %-6s %6.2f %6.2f %6.2f %6.2f %6.3f %6.2f %6.3f" % (
            run, name, *r, w, mix if name == "larus" else float("nan")))


if __name__ == "__main__":
    main()
