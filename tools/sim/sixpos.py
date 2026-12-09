#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
"""
Workshop log: the device rests on each of its six sides (accelerometer
calibration after Larus, see imu_cal.h), written as a sensord raw log.

usage: sixpos.py prefix [--device N] [--acc-bias SIGMA] [--hold S]

The accelerometer offset of --device N is the same as in
simulate.py --device N, so a calibration learned here can be applied to
simulated flights of the same device:

  sixpos.py /tmp/ws --device 7 --acc-bias 1.0
  fusion_replay -C /tmp/cal /tmp/ws.csv > /dev/null
  simulate.py xc /tmp/f --device 7 --acc-bias 1.0
  fusion_replay -c /tmp/cal /tmp/f.csv > f.r.csv
"""
import argparse
import math
import random

G = 9.80665
LOOP = 0.0125
IMU_DT = 0.01
SIG_ACC = 0.02     # resting, no vibration
SIG_GYRO = 0.06
P0 = 101325.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("prefix")
    ap.add_argument("--device", type=int, default=7)
    ap.add_argument("--acc-bias", type=float, default=0.15)
    ap.add_argument("--hold", type=float, default=6.0, help="seconds per position")
    ap.add_argument("--gain-err", type=float, default=0.0, help="accelerometer gain error sigma")
    ap.add_argument("--tilt-err", type=float, default=0.0, help="max. tilt of each position (deg), housing not square")
    a = ap.parse_args()

    drng = random.Random(1000 + a.device)
    acc_bias = [drng.gauss(0, a.acc_bias) for _ in range(3)]
    rng = random.Random(a.device)
    gain = [1.0 + rng.gauss(0, a.gain_err) for _ in range(3)]
    gyro_bias = [rng.gauss(0, 1.5) for _ in range(3)]
    # specific force (points up) along +X, -X, +Y, -Y, +Z, -Z, then lying
    # still at a slant (must be ignored) and moved by hand (ignored)
    positions = [(G, 0, 0), (-G, 0, 0), (0, G, 0), (0, -G, 0), (0, 0, G), (0, 0, -G)]
    raw = open(a.prefix + ".csv", "w")
    raw.write("# sensord raw log, version sixpos.py device=%d\n" % a.device)
    raw.write("# imu: MPU9150, gyro bias [deg/s] %.4f %.4f %.4f, orientation +x +y +z\n" % tuple(gyro_bias))
    raw.write("t_mono_s,static_updated,reject,p_tek_pa,p_static_pa,p_dyn_pa,kf_p_hpa,kf_dp_hpa_s,"
              "imu_n,ax_ms2,ay_ms2,az_ms2,gx_dps,gy_dps,gz_dps,mx_ut,my_ut,mz_ut,gnss_vn,gnss_ve\n")
    t = 0.0
    next_imu = 0.0
    loop = 0
    segments = [(p, a.hold) for p in positions]
    segments.insert(3, ((0.0, 0.3 * G, 0.95 * G), a.hold))   # slanted: rejected later
    segments += [(p, a.hold) for p in positions]               # second round: repeats what is missing
    for f, hold in segments:
        if a.tilt_err > 0:
            # tilt the specific force by up to tilt_err about a random axis
            th = math.radians(rng.uniform(0.3, 1.0) * a.tilt_err)
            ph = rng.uniform(0, 2 * math.pi)
            n = [x / G for x in f]
            # unit vector perpendicular to n
            u = [0.0, 0.0, 0.0]
            i = min(range(3), key=lambda j: abs(n[j]))
            u[i] = 1.0
            d = sum(u[j] * n[j] for j in range(3))
            u = [u[j] - d * n[j] for j in range(3)]
            un = math.sqrt(sum(x * x for x in u))
            u = [x / un for x in u]
            w = [n[1] * u[2] - n[2] * u[1], n[2] * u[0] - n[0] * u[2], n[0] * u[1] - n[1] * u[0]]
            dirn = [math.cos(ph) * u[j] + math.sin(ph) * w[j] for j in range(3)]
            f = tuple(G * (math.cos(th) * n[j] + math.sin(th) * dirn[j]) for j in range(3))
        t_end = t + hold
        while t < t_end:
            n = 0
            s = [0.0] * 6
            while next_imu <= t + 1e-9:
                for k in range(3):
                    s[k] += f[k] * gain[k] + acc_bias[k] + rng.gauss(0, SIG_ACC)
                    s[3 + k] += gyro_bias[k] + rng.gauss(0, SIG_GYRO)
                n += 1
                next_imu += IMU_DT
            line = "%.6f,%d,0,%.2f,%.2f,%.3f,0,0" % (t, loop % 2, P0 + rng.gauss(0, 2), P0 + rng.gauss(0, 2),
                                                    rng.gauss(0, 0.4))
            if n:
                line += ",%d,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f" % (n, *[x / n for x in s])
            else:
                line += ",0,,,,,,"
            raw.write(line + ",,,,,\n")
            t += LOOP
            loop += 1
    raw.close()
    print("device %d accelerometer offset %.3f %.3f %.3f m/s^2, gain %.4f %.4f %.4f"
          % (a.device, *acc_bias, *gain))


if __name__ == "__main__":
    main()
