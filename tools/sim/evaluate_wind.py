#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
"""Compare heading and wind of fusion_replay with the simulator truth.

Usage: evaluate_wind.py TRUTH.csv REPLAY.csv [--plot OUT.png] [--quiet]
Prints: heading RMS/max error (deg, while valid), wind vector RMS/max error
(m/s, while valid), split into straight flight and turns (|roll| > 15 deg),
time until heading/wind are valid, time the magnetometer was on.
"""
import argparse
import numpy as np


def load(path):
    return np.genfromtxt(path, delimiter=",", names=True)


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def stats(x):
    if len(x) == 0:
        return float("nan"), float("nan")
    return float(np.sqrt(np.mean(x * x))), float(np.max(np.abs(x)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("truth")
    ap.add_argument("replay")
    ap.add_argument("--plot")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--skip", type=float, default=0.0, help="ignore the first SKIP seconds")
    a = ap.parse_args()
    tr = load(a.truth)
    rp = load(a.replay)
    # match rows by time
    idx = np.clip(np.searchsorted(tr["t"], rp["t"]), 0, len(tr) - 1)
    tr = tr[idx]
    t = rp["t"]
    hv = (rp["heading_valid"] > 0) & (t >= a.skip)
    wv = (rp["wind_valid"] > 0) & (t >= a.skip)
    turn = np.abs(tr["roll_deg"]) > 15
    eh = wrap(rp["heading_deg"] - tr["heading_deg"])
    ew = np.hypot(rp["wind_n"] - tr["wind_n"], rp["wind_e"] - tr["wind_e"])
    res = {}
    for name, sel in (("all", np.ones_like(turn)), ("straight", ~turn), ("turn", turn)):
        res["hdg_" + name] = stats(eh[hv & sel])
        res["wind_" + name] = stats(ew[wv & sel])
    first = lambda m: float(t[np.argmax(m)]) if m.any() else float("nan")
    res["t_heading"] = first(rp["heading_valid"] > 0)
    res["t_wind"] = first(rp["wind_valid"] > 0)
    dt = np.median(np.diff(t))
    res["mag_on_s"] = float(np.sum(rp["mag_state"] == 2) * dt)
    res["mag_off_s"] = float(np.sum(rp["mag_state"] == 3) * dt)
    res["valid_frac"] = float(np.mean(wv[t >= max(a.skip, res["t_wind"])])) if res["t_wind"] == res["t_wind"] else 0.0

    if a.quiet:
        print("hdg_rms %.2f hdg_max %.1f hdg_str %.2f wind_rms %.2f wind_max %.2f wind_str %.2f wind_turn %.2f "
              "t_wind %.0f mag_on %.0f mag_off %.0f" % (
                  res["hdg_all"][0], res["hdg_all"][1], res["hdg_straight"][0], res["wind_all"][0],
                  res["wind_all"][1], res["wind_straight"][0], res["wind_turn"][0], res["t_wind"],
                  res["mag_on_s"], res["mag_off_s"]))
    else:
        for k, v in res.items():
            print("%-14s %s" % (k, ("%.2f / %.2f" % v) if isinstance(v, tuple) else "%.2f" % v))

    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(4, 1, figsize=(12, 11), sharex=True)
        ax[0].plot(t, tr["heading_deg"], "k", lw=1, label="true")
        ax[0].plot(t, np.where(rp["heading_valid"] > 0, rp["heading_deg"], np.nan), "tab:red", lw=1, label="estimate")
        ax[0].set_ylabel("heading (deg)")
        ax[0].legend(loc="upper right")
        ax[1].plot(t, eh, "tab:red", lw=1)
        ax[1].set_ylabel("heading error (deg)")
        ax[1].set_ylim(-20, 20)
        ax[1].grid(alpha=0.3)
        for k, c in (("wind_n", "tab:blue"), ("wind_e", "tab:green")):
            ax[2].plot(t, tr[k], color=c, ls="--", lw=1, label=k + " true")
            ax[2].plot(t, np.where(wv, rp[k], np.nan), color=c, lw=1, label=k + " est.")
        ax[2].set_ylabel("wind (m/s)")
        ax[2].legend(loc="upper left", ncol=4, fontsize=8)
        ax[2].grid(alpha=0.3)
        ax[3].plot(t, rp["mag_state"], "k", lw=1)
        ax[3].set_yticks([0, 1, 2, 3], ["none", "learn", "on", "off"])
        ax[3].plot(t, np.abs(tr["roll_deg"]) / 45 * 3, "tab:gray", lw=0.8, alpha=0.6, label="|roll| (scaled)")
        ax[3].set_ylabel("magnetometer")
        ax[3].set_xlabel("t (s)")
        ax[3].legend(loc="upper right", fontsize=8)
        fig.tight_layout()
        fig.savefig(a.plot, dpi=110)


if __name__ == "__main__":
    main()
