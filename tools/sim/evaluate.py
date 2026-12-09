#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
"""Compare vario outputs of fusion_replay against the simulator truth.

usage: evaluate.py TRUTH.csv REPLAY.csv [--plot out.png] [--skip 15]

Metrics (after the first --skip seconds, used for filter settling):
  rms      RMS error against the true TE vario
  rms1s    RMS error against the true TE vario smoothed with a centred 1 s
           window (what a pilot can perceive; removes the gust spikes)
  lag      delay (s) with the best match to the air mass reference (air1s)
  maxerr   largest error against the smoothed truth
  air1s    RMS error against "air mass climb minus glider sink" (smoothed
           1 s): the lift the pilot is looking for, without the energy
           exchanged with horizontal gusts
  noise    standard deviation of (output - smoothed truth) after removing
           a 2 s moving average, i.e. the high frequency jitter
"""

import argparse
import os

import numpy as np


def load(path):
    return np.genfromtxt(path, delimiter=",", names=True)


def smooth(x, n):
    if n < 2:
        return x.copy()
    k = np.ones(n) / n
    pad = n // 2
    xp = np.concatenate([np.full(pad, x[0]), x, np.full(n - 1 - pad, x[-1])])
    return np.convolve(xp, k, mode="valid")


def best_lag(out, ref, dt, max_lag=3.0):
    best = (1e9, 0.0)
    for s in range(0, int(max_lag / dt)):
        e = out[s:] - ref[:len(ref) - s]
        r = np.sqrt(np.mean(e * e))
        if r < best[0]:
            best = (r, s * dt)
    return best[1]


def metrics(t, out, te, te1, air1, dt):
    e = out - te
    e1 = out - te1
    ea = out - air1
    hf = e1 - smooth(e1, int(2.0 / dt))
    return dict(rms=np.sqrt(np.mean(e * e)), rms1s=np.sqrt(np.mean(e1 * e1)), air1s=np.sqrt(np.mean(ea * ea)),
                lag=best_lag(out, air1, dt), maxerr=np.max(np.abs(e1)), noise=np.std(hf))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("truth")
    ap.add_argument("replay")
    ap.add_argument("--plot")
    ap.add_argument("--skip", type=float, default=15.0)
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()

    tr = load(a.truth)
    rp = load(a.replay)
    n = min(len(tr), len(rp))
    tr, rp = tr[:n], rp[:n]
    t = rp["t"]
    dt = np.median(np.diff(t))
    te = tr["te_vario"]
    te1 = smooth(te, int(1.0 / dt))
    # air mass vertical speed minus the sink of the glider at its speed/load
    air1 = smooth(tr["w_air_up"] - (tr["netto_free"] - te), int(1.0 / dt))
    k = t > a.skip

    res = {}
    for col in ("te_old", "te_new"):
        res[col] = metrics(t[k], rp[col][k], te[k], te1[k], air1[k], dt)

    name = os.path.basename(a.truth).replace(".truth.csv", "")
    if not a.quiet:
        print("%-12s %-7s %7s %7s %7s %6s %7s %7s" % ("scenario", "filter", "rms", "rms1s", "air1s", "lag", "maxerr", "noise"))
    for col, m in res.items():
        print("%-12s %-7s %7.3f %7.3f %7.3f %6.2f %7.3f %7.3f" % (
            name, col.replace("te_", ""), m["rms"], m["rms1s"], m["air1s"], m["lag"], m["maxerr"], m["noise"]))

    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
        ax[0].plot(t, te, color="0.8", lw=0.6, label="true TE")
        ax[0].plot(t, te1, color="k", lw=1.2, label="true TE (1 s)")
        ax[0].plot(t, air1, color="tab:green", lw=1, ls=":", label="air mass - sink (1 s)")
        ax[0].plot(t, rp["te_old"], color="tab:red", lw=1, label="sensord today ($POV,E)")
        ax[0].plot(t, rp["te_new"], color="tab:blue", lw=1, label="new fusion")
        ax[0].set_ylabel("TE vario m/s")
        lo, hi = np.percentile(te1, [1, 99])
        ax[0].set_ylim(lo - 2, hi + 2)
        ax[0].legend(loc="upper right", fontsize=8)
        ax[0].grid(alpha=0.3)
        ax[1].plot(t, tr["tas"] * 3.6, color="k", lw=1, label="true TAS")
        ax[1].plot(t, rp["tas"] * 3.6, color="tab:blue", lw=0.8, ls="--", label="fusion TAS")
        ax[1].set_ylabel("km/h")
        ax[1].legend(loc="upper right", fontsize=8)
        ax[1].grid(alpha=0.3)
        ax[2].plot(t, tr["roll_deg"], color="k", lw=1, label="true roll")
        ax[2].plot(t, rp["roll_deg"], color="tab:blue", lw=0.8, ls="--", label="fusion roll")
        ax[2].plot(t, tr["pitch_deg"], color="0.5", lw=1, label="true pitch")
        ax[2].plot(t, rp["pitch_deg"], color="tab:orange", lw=0.8, ls="--", label="fusion pitch")
        ax[2].set_ylabel("deg")
        ax[2].set_xlabel("t s")
        ax[2].legend(loc="upper right", fontsize=8)
        ax[2].grid(alpha=0.3)
        fig.suptitle(name)
        fig.tight_layout()
        fig.savefig(a.plot, dpi=110)


if __name__ == "__main__":
    main()
