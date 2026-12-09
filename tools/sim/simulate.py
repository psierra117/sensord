#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The openvario project
"""Glider flight simulator for sensord.

Writes sensor data in the exact format of sensord's raw_log (CSV, one line per
12.5 ms measurement loop) plus a truth file with the true total energy vario,
so vario algorithms can be developed and compared without hardware.

Model:
- Point mass glider (LS4-like, 350 kg, polar from CD0 + k*CL^2) in an air mass
  with thermals and turbulence. Integrated in the inertial frame (NED), forces
  from the air-relative velocity, so gusts act physically.
- Pilot: bank angle and target speed per scenario; a speed controller sets the
  load factor (with lag), body attitude follows from angle of attack.
- Sensors as on the OpenVario sensorboard: two MS5611 read alternately every
  12.5 ms (static, TEK), AMS5915 differential pressure, MPU-9150 at 100 Hz with
  42 Hz low-pass, noise and biases. TEK probe with imperfect compensation factor
  and tube lag.

Usage: simulate.py SCENARIO OUT_PREFIX [--seed N]
  Scenarios: glide, thermal, pullup, turbulence, mixed, xc
  Creates OUT_PREFIX.csv (raw_log format) and OUT_PREFIX.truth.csv
"""

import argparse
import math
import random

G = 9.80665

# glider
MASS = 350.0          # kg
WING_AREA = 10.5      # m^2
CD0 = 0.012
K_IND = 0.013         # CD = CD0 + K*CL^2 -> L/D max about 40
CL_ALPHA = 5.5        # 1/rad
ALPHA0 = -0.035       # rad, zero lift angle relative to body x

# timing
DT = 0.0025           # physics step
LOOP = 0.0125         # sensord measurement loop
IMU_DT = 0.01         # MPU-9150 sample period

# sensor noise
SIG_MS5611 = 1.3      # Pa, OSR 4096
SIG_AMS = 0.4         # Pa
SIG_ACC = 0.06        # m/s^2 per sample (incl. vibration)
SIG_GYRO = 0.06       # deg/s per sample
TEK_FACTOR = 0.95     # TEK probe compensation (1.0 = ideal)
TEK_TAU = 0.12        # s, tube lag of the TEK line
MOUNT = ("+x", "+y", "+z")  # sensor axis along body X, Y, Z (standard OpenVario)

# magnetometer (AK8975, values in the accelerometer frame like sensord)
MAG_EARTH = 49.0      # uT, Germany
MAG_INCL = 66.0       # deg
MAG_DECL = 3.5        # deg east
MAG_HARD = (6.0, -9.0, 14.0)   # uT, cockpit field in the body frame
MAG_SOFT = ((1.03, 0.02, 0.0), (0.02, 0.97, 0.01), (0.0, 0.01, 1.0))
SIG_MAG = 0.4         # uT
MAG_LSB = 0.3         # uT
MAG_DT = 0.1          # s

# GNSS (FLARM through XCSoar)
GNSS_DT = 1.0         # s
GNSS_LATENCY = 0.3    # s
SIG_GNSS = 0.1        # m/s per component

# own receiver (u-blox, USB, Single-/Dual-GNSS): NAV-PVT with position,
# height and 3D velocity; D-GNSS heading with two antennas (F9P)
GNSS10_DT = 0.1       # s
GNSS10_LATENCY = 0.05 # s
SIG_GNSS10_V = 0.05   # m/s per horizontal component
SIG_GNSS10_VD = 0.08  # m/s down
SIG_GNSS10_H = 1.5    # m horizontal position, slowly varying
SIG_GNSS10_Z = 3.0    # m height, slowly varying
TAU_GNSS10_POS = 60.0 # s
SIG_DGNSS_HDG = 0.3   # deg
LAT0, LON0 = 50.0, 8.5


def isa_pressure(h):
    return 101325.0 * (1.0 - 2.25577e-5 * h) ** 5.25588


def isa_density(h):
    t = 288.15 - 0.0065 * h
    return isa_pressure(h) / (287.05 * t)


def norm(v):
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    return (v[0] / n, v[1] / n, v[2] / n)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def matT_vec(cols, v):
    """cols = (x_b, y_b, z_b) body axes in NED -> body components of v"""
    return (dot(cols[0], v), dot(cols[1], v), dot(cols[2], v))


class Air:
    """Air mass: thermals (Gaussian updraft with sink ring) and turbulence."""

    def __init__(self, rng, thermals, turb_w=0.0, turb_u=0.0, tau=1.5, wind=(0.0, 0.0)):
        self.rng = rng
        self.thermals = thermals  # (north, east, radius, w_max)
        self.turb_w = turb_w
        self.turb_u = turb_u
        self.tau = tau
        # second order (two cascaded first order) filtered noise, so the
        # gusts are smooth and the true TE vario stays physical
        self.s1 = [0.0, 0.0, 0.0]
        self.s2 = [0.0, 0.0, 0.0]
        self.gw = 0.0
        self.gu = (0.0, 0.0)
        self.wind_fn = wind if callable(wind) else (lambda t, w=wind: w)
        self.t = 0.0
        self.wind = self.wind_fn(0.0)

    def step(self, dt):
        self.t += dt
        self.wind = self.wind_fn(self.t)
        a = math.exp(-dt / self.tau)
        s = math.sqrt(1 - a * a)
        sig = (self.turb_u, self.turb_u, self.turb_w)
        for i in range(3):
            self.s1[i] = a * self.s1[i] + s * sig[i] * self.rng.gauss(0, 1)
            self.s2[i] = a * self.s2[i] + (1 - a) * self.s1[i]
        # cascaded filter reduces the variance, scale back (approximately)
        k = math.sqrt(2.0)
        self.gu = (k * self.s2[0], k * self.s2[1])
        self.gw = k * self.s2[2]

    def velocity(self, pos):
        w_up = self.gw
        for (tn, te, r, wmax) in self.thermals:
            d2 = ((pos[0] - tn) ** 2 + (pos[1] - te) ** 2) / (r * r)
            w_up += wmax * math.exp(-d2) * (1 - 0.6 * d2) if d2 < 9 else 0.0
        return (self.wind[0] + self.gu[0], self.wind[1] + self.gu[1], -w_up)


def scenario(name):
    """Returns (duration, air setup, pilot function t -> (bank_deg, v_kmh))"""
    if name == "glide":
        return 120.0, dict(thermals=[], turb_w=0.0, turb_u=0.0), lambda t: (0.0, 100.0)
    if name == "thermal":
        # straight glide into a 3 m/s thermal, then circling at 40 deg bank
        def pilot(t):
            return (0.0 if t < 25 else 40.0, 100.0 if t < 20 else 85.0)
        th = [(700.0, 68.0, 150.0, 3.0)]
        return 150.0, dict(thermals=th, turb_w=0.15, turb_u=0.2), pilot
    if name == "pullup":
        # speed changes in calm air: 160 -> 90 -> 160 -> 90 km/h (stick thermals)
        def pilot(t):
            v = 160.0 if (t % 40) < 20 else 90.0
            return (0.0, v if t > 10 else 120.0)
        return 130.0, dict(thermals=[], turb_w=0.0, turb_u=0.0), pilot
    if name == "turbulence":
        return 120.0, dict(thermals=[], turb_w=0.7, turb_u=1.0, tau=1.0), lambda t: (0.0, 110.0)
    if name == "mixed":
        def pilot(t):
            if t < 60:
                return (0.0, 150.0 if (t % 30) < 15 else 110.0)
            if t < 75:
                return (0.0, 90.0)
            if t < 200:
                return (45.0 if int(t / 50) % 2 == 0 else -45.0, 85.0)
            return (0.0, 130.0)
        th = [(2300.0, 0.0, 150.0, 2.5), (2600.0, 300.0, 100.0, 1.5)]
        return 300.0, dict(thermals=th, turb_w=0.35, turb_u=0.5, tau=1.2, wind=(-3.0, 4.0)), pilot
    if name == "xc":
        # cross country: straight legs with turns, two climbs (right and left),
        # wind that veers and increases between 400 and 500 s
        def pilot(t):
            if t < 60:
                return (0.0, 110.0)
            if t < 69:
                return (30.0, 110.0)
            if t < 150:
                return (0.0, 130.0)
            if t < 300:
                return (45.0, 85.0)
            if t < 480:
                return (0.0, 140.0)
            if t < 492:
                return (-30.0, 120.0)
            if t < 650:
                return (0.0, 120.0)
            if t < 700:
                return (-40.0, 85.0)
            return (0.0, 120.0)

        def wind(t):
            k = min(1.0, max(0.0, (t - 400.0) / 100.0))
            spd = 4.7 + 1.5 * k
            to = math.radians(58.0 + 40.0 * k)      # blowing towards (from 238 -> 278 deg)
            return (spd * math.cos(to), spd * math.sin(to))
        return 800.0, dict(thermals=[], turb_w=0.3, turb_u=0.4, tau=1.2, wind=wind), pilot
    if name == "winch":
        # winch launch from the ground (kinematic, see winch_state), then a
        # short flight: straight, a turn, a climb in a thermal, straight
        def pilot(t):
            if t < 85:
                return (0.0, 100.0)
            if t < 100:
                return (30.0, 100.0)
            if t < 140:
                return (0.0, 95.0)
            if t < 250:
                return (40.0, 85.0)
            return (0.0, 110.0)
        th = [(-600.0, 900.0, 160.0, 2.5)]
        return 300.0, dict(thermals=th, turb_w=0.25, turb_u=0.3, tau=1.2), pilot
    if name == "swing":
        # magnetometer ground calibration: standing, then the aircraft is
        # pushed around slowly on the ground (see swing_state)
        return SWING_T, dict(thermals=[], turb_w=0.0, turb_u=0.0, tau=1.2), lambda t: (0.0, 100.0)
    if name == "groundcal":
        # ground session: mounting measured in flight attitude, then the
        # aircraft turned once on the main wheel (see groundcal_state)
        return GROUNDCAL_T, dict(thermals=[], turb_w=0.0, turb_u=0.0, tau=1.2), lambda t: (0.0, 100.0)
    raise SystemExit("unknown scenario " + name)


WINCH_T = 52.0       # s, end of the kinematic launch
SWING_T = 160.0      # s, ground calibration of the magnetometer
GROUNDCAL_T = 110.0  # s, mounting and magnetometer on the ground
WINCH_H0 = 300.0     # m, airfield elevation


def _ss(x):
    """smooth step 0..1"""
    x = max(0.0, min(1.0, x))
    return x * x * (3 - 2 * x)


def winch_state(t):
    """Winch launch: speed (m/s), flight path, pitch and roll angle (rad).
    0-20 s standing (tail and one wing down), 20-23.5 s ground roll with
    about 0.8 g, rotation into a 42 deg climb, climb flattening to 12 deg,
    release and push over at 48 s."""
    d = math.radians
    v = 27.0 * _ss((t - 20.0) / 4.5) + 3.0 * _ss((t - 23.5) / 3.0) - 2.5 * _ss((t - 48.0) / 3.0)
    gam = d(42.0) * _ss((t - 23.5) / 3.0) - d(30.0) * _ss((t - 27.0) / 21.0) - d(14.5) * _ss((t - 48.0) / 3.0)
    # ground attitude 7 deg (tail down), tail up while rolling, then angle of
    # attack 7 deg in the climb and the glide value at the end
    aoa = d(7.0) - d(5.0) * _ss((t - 20.5) / 1.5) + d(5.0) * _ss((t - 23.5) / 2.0) - d(1.2) * _ss((t - 48.0) / 3.0)
    roll = d(-4.0) * (1.0 - _ss((t - 20.0) / 1.5))
    return v, gam, gam + aoa, roll



def swing_state(t):
    """Magnetometer ground calibration: heading (rad), pitch and roll (rad).
    10 s standing, then pushed around twice in about 140 s, not evenly
    (the pushing pauses), tail down 7 deg, one wing down 4 deg."""
    d = math.radians
    u = max(0.0, min(1.0, (t - 10.0) / 140.0))
    psi = d(40.0) + 2.0 * 2.0 * math.pi * (u + 0.03 * math.sin(6.0 * math.pi * u))
    return psi, d(7.0), d(-4.0)


def groundcal_state(t):
    """Ground session: heading (rad), pitch and roll (rad).
    0-15 s flight attitude after the weighing report (reference line level,
    wings level) for the mounting measurement; 15-20 s tail lowered to the
    skid (7 deg), a helper holds the wing nearly level; 25-95 s turned once
    on the main wheel (400 deg, not evenly); then at rest."""
    d = math.radians
    lower = _ss((t - 15.0) / 5.0)
    u = max(0.0, min(1.0, (t - 25.0) / 70.0))
    psi = d(40.0) + d(400.0) * (u + 0.03 * math.sin(6.0 * math.pi * u))
    return psi, d(7.0) * lower, d(-1.5) * lower


def tilt_pitch(v, deg):
    """sensor board pitched up by deg relative to the body axes"""
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    # body vector in the coordinates of the tilted board frame
    return (c * v[0] - s * v[2], v[1], s * v[0] + c * v[2])


def mount_matrix(spec):
    """Rows: body axis i = sign * sensor axis idx. Returns sensor_from_body(v)."""
    idx = ["xyz".index(s[1]) for s in spec]
    sgn = [1.0 if s[0] == "+" else -1.0 for s in spec]

    def sensor_from_body(v):
        out = [0.0, 0.0, 0.0]
        for i in range(3):
            out[idx[i]] = sgn[i] * v[i]
        return out
    return sensor_from_body


def run(name, prefix, seed, tilt=0.0, aoa0=ALPHA0, tek_factor=TEK_FACTOR, acc_noise=SIG_ACC, cla=CL_ALPHA,
        vib_freq=0.0, vib_acc=0.0, vib_rot=0.0, flex=0.0,
        mag_disturb=None, gnss_dt=GNSS_DT, gnss_latency=GNSS_LATENCY, no_mag=False, acc_bias_sig=0.15, device=None,
        gnss10=False, dgnss=False, dgnss_offset=None, soft_iron=1.0):
    # soft iron scaled: deviation of MAG_SOFT from the identity times soft_iron
    soft = [[(1.0 if i == j else 0.0) + soft_iron * (MAG_SOFT[i][j] - (1.0 if i == j else 0.0))
             for j in range(3)] for i in range(3)]
    rng = random.Random(seed)
    duration, air_cfg, pilot = scenario(name)
    air = Air(rng, **air_cfg)
    sensor_from_body = mount_matrix(MOUNT)

    # sensor biases
    acc_bias = [rng.gauss(0, acc_bias_sig) for _ in range(3)]
    if device is not None:
        # the same device in several flights: its own accelerometer offset
        drng = random.Random(1000 + device)
        acc_bias = [drng.gauss(0, acc_bias_sig) for _ in range(3)]
    gyro_bias = [rng.gauss(0, 1.5) for _ in range(3)]        # deg/s, raw chip
    gyro_cal = [b + rng.gauss(0, 0.05) for b in gyro_bias]   # startup estimate
    ams_offset = rng.gauss(0, 1.0)

    # initial state: 1500 m, heading north, trimmed glide
    h0 = 1500.0
    v0 = pilot(0)[1] / 3.6
    pos = [0.0, 0.0, -h0]
    gam = -0.03
    vel = [v0 * math.cos(gam), 0.0, -v0 * math.sin(gam)]
    if name in ("winch", "swing", "groundcal"):
        pos = [0.0, 0.0, -WINCH_H0]
        vel = [0.0, 0.0, 0.0]
    n_load = 1.0
    bank = 0.0

    t = 0.0
    next_imu = 0.0
    next_loop = LOOP
    loop_counter = 1
    imu_acc_sum = [0.0, 0.0, 0.0]
    imu_gyr_sum = [0.0, 0.0, 0.0]
    imu_n = 0
    lp_acc = [0.0, 0.0, -G]
    lp_gyr = [0.0, 0.0, 0.0]
    p_tek_lag = None
    p_static_meas = isa_pressure(h0)
    p_tek_meas = isa_pressure(h0)
    prev_cols = None
    prev_va = None
    energy_prev = None
    gyro_body = (0.0, 0.0, 0.0)

    incl, decl = math.radians(MAG_INCL), math.radians(MAG_DECL)
    m_ned = (MAG_EARTH * math.cos(incl) * math.cos(decl), MAG_EARTH * math.cos(incl) * math.sin(decl),
             MAG_EARTH * math.sin(incl))
    next_mag = 0.05
    mag_new = None
    next_gnss = 2.0
    gnss_new = None
    vel_hist = []
    gnss10_file = None
    if gnss10:
        gnss10_file = open(prefix + ".gnss.csv", "w")
        gnss10_file.write("t_mono_s,lat,lon,h_msl,h_ell,vn,ve,vd,sacc,hacc,num_sv,fix,dgnss_heading\n")
    next_gnss10 = 1.0
    pos_err = [0.0, 0.0, 0.0]
    hist10 = []

    raw = open(prefix + ".csv", "w")
    truth = open(prefix + ".truth.csv", "w")
    raw.write("# sensord raw log, version simulate.py scenario=%s seed=%d\n" % (name, seed))
    raw.write("# imu: MPU9150, gyro bias [deg/s] %.4f %.4f %.4f, orientation %s %s %s\n"
              % (gyro_cal[0], gyro_cal[1], gyro_cal[2], *MOUNT))
    raw.write("t_mono_s,static_updated,reject,p_tek_pa,p_static_pa,p_dyn_pa,kf_p_hpa,kf_dp_hpa_s,"
              "imu_n,ax_ms2,ay_ms2,az_ms2,gx_dps,gy_dps,gz_dps,mx_ut,my_ut,mz_ut,gnss_vn,gnss_ve\n")
    truth.write("t,h,vz_up,tas,te_vario,w_air_up,roll_deg,pitch_deg,load,netto_free,north,east,"
                "heading_deg,wind_n,wind_e\n")

    te_true = 0.0
    while t < duration:
        bank_cmd, v_cmd_kmh = pilot(t)
        v_cmd = v_cmd_kmh / 3.6
        # roll rate limited bank
        db = max(-30 * DT, min(30 * DT, bank_cmd - bank))
        bank += db
        phi = math.radians(bank)

        kin = name == "winch" and t < WINCH_T
        if name in ("swing", "groundcal"):
            psi, thk, rok = swing_state(t) if name == "swing" else groundcal_state(t)
            vel = [0.0, 0.0, 0.0]
            acc = [0.0, 0.0, 0.0]
            w = (0.0, 0.0, 0.0)
            v = 0.0
            h = -pos[2]
            rho = isa_density(h)
            qdyn = 0.0
            cp, sp = math.cos(psi), math.sin(psi)
            ct, st, cr, sr = math.cos(thk), math.sin(thk), math.cos(rok), math.sin(rok)
            # body axes in NED: Rz(psi) Ry(theta) Rx(phi)
            xb = (cp * ct, sp * ct, -st)
            yb = (cp * st * sr - sp * cr, sp * st * sr + cp * cr, ct * sr)
            zb = (cp * st * cr + sp * sr, sp * st * cr - cp * sr, ct * cr)
            cols = (xb, yb, zb)
            n_load = 1.0
            drag = 0.0
            bank = 0.0
        elif kin:
            # prescribed motion, calm air
            vk, gk, thk, rok = winch_state(t)
            v1, g1, _, _ = winch_state(t + DT)
            vel = [vk * math.cos(gk), 0.0, -vk * math.sin(gk)]
            acc = [(v1 * math.cos(g1) - vel[0]) / DT, 0.0, (-v1 * math.sin(g1) - vel[2]) / DT]
            w = (0.0, 0.0, 0.0)
            v = vk
            h = -pos[2]
            rho = isa_density(h)
            qdyn = 0.5 * rho * v * v
            ct, st, cr, sr = math.cos(thk), math.sin(thk), math.cos(rok), math.sin(rok)
            xb = (ct, 0.0, -st)
            yb = (sr * st, cr, sr * ct)
            zb = (cr * st, -sr, cr * ct)
            cols = (xb, yb, zb)
            f_n = math.sqrt(acc[0] ** 2 + (acc[2] - G) ** 2) / G
            n_load = 1.0 if t > WINCH_T - 1.0 else f_n
            drag = 0.0
            bank = 0.0
        else:
            air.step(DT)
            w = air.velocity(pos)
            va = [vel[i] - w[i] for i in range(3)]
            v = math.sqrt(dot(va, va))
            ev = (va[0] / v, va[1] / v, va[2] / v)
            gamma = math.asin(-ev[2])
            h = -pos[2]
            rho = isa_density(h)
            qdyn = 0.5 * rho * v * v

            # pilot: speed -> flight path, flight path -> load factor (with lag)
            gamma_cmd = -0.035 + 0.025 * (v - v_cmd)
            gamma_cmd = max(-0.6, min(0.5, gamma_cmd))
            n_cmd = math.cos(gamma) / math.cos(phi) + 1.2 * (gamma_cmd - gamma) * v / G
            n_cmd = max(-0.5, min(3.5, n_cmd))
            n_load += (n_cmd - n_load) * DT / 0.25

            lift = n_load * MASS * G
            cl = lift / (qdyn * WING_AREA)
            drag = qdyn * WING_AREA * (CD0 + K_IND * cl * cl)
            alpha = cl / cla + aoa0

            er = norm(cross(ev, (0.0, 0.0, -1.0)))
            l0 = cross(er, ev)
            lv = tuple(math.cos(phi) * l0[i] + math.sin(phi) * er[i] for i in range(3))
            acc = [(lift * lv[i] - drag * ev[i]) / MASS for i in range(3)]
            acc[2] += G

            # body axes (no sideslip): nose above velocity by alpha
            xb = tuple(math.cos(alpha) * ev[i] + math.sin(alpha) * lv[i] for i in range(3))
            zb = tuple(math.sin(alpha) * ev[i] - math.cos(alpha) * lv[i] for i in range(3))
            yb = cross(zb, xb)
            cols = (xb, yb, zb)

        if prev_cols is not None:
            # body rates from the change of the body axes: dR = R_prev^T R
            m = [[dot(prev_cols[i], cols[j]) for j in range(3)] for i in range(3)]
            gyro_body = ((m[2][1] - m[1][2]) / (2 * DT),
                         (m[0][2] - m[2][0]) / (2 * DT),
                         (m[1][0] - m[0][1]) / (2 * DT))
        prev_cols = cols

        f_ned = (acc[0], acc[1], acc[2] - G)
        f_body = matT_vec(cols, f_ned)

        # true TE vario: d/dt (h + v^2 / 2g), air relative speed
        energy = h + v * v / (2 * G)
        if energy_prev is not None:
            te_true = (energy - energy_prev) / DT
        energy_prev = energy

        # DLPF ~42 Hz on the IMU signals
        a_lp = DT / (DT + 1.0 / (2 * math.pi * 42.0))
        for i in range(3):
            lp_acc[i] += a_lp * (f_body[i] - lp_acc[i])
            lp_gyr[i] += a_lp * (math.degrees(gyro_body[i]) - lp_gyr[i])

        # pressures
        p_static = isa_pressure(h)
        p_tek_true = p_static - tek_factor * qdyn
        if p_tek_lag is None:
            p_tek_lag = p_tek_true
        p_tek_lag += (p_tek_true - p_tek_lag) * DT / TEK_TAU

        t += DT

        if t >= next_imu:
            next_imu += IMU_DT
            # panel not rigid: rocking +-vib_rot deg about the body Y axis and
            # +-vib_rot/2 about the X axis (different frequency), translational
            # vibration, and static flex (panel pitches down by flex deg per g
            # of extra load). Gyro and accelerometer see the same rotation.
            om = 2 * math.pi * vib_freq
            rp = math.radians(vib_rot) * math.sin(om * t)
            rr = 0.5 * math.radians(vib_rot) * math.sin(1.31 * om * t + 1.0)
            rp_rate = math.radians(vib_rot) * om * math.cos(om * t)
            rr_rate = 0.5 * math.radians(vib_rot) * 1.31 * om * math.cos(1.31 * om * t + 1.0)
            tilt_now = tilt + math.degrees(rp) - flex * (n_load - 1.0)
            a_v = list(lp_acc)
            g_v = list(lp_gyr)
            a_v[2] += vib_acc * math.sin(om * t + 0.7)
            a_v[0] += 0.5 * vib_acc * math.sin(1.37 * om * t)
            g_v[1] += math.degrees(rp_rate)
            g_v[0] += math.degrees(rr_rate)
            # roll rocking: rotate about X by rr
            c, s_ = math.cos(rr), math.sin(rr)
            a_v = [a_v[0], c * a_v[1] + s_ * a_v[2], -s_ * a_v[1] + c * a_v[2]]
            g_v = [g_v[0], c * g_v[1] + s_ * g_v[2], -s_ * g_v[1] + c * g_v[2]]
            a_s = sensor_from_body(tilt_pitch(a_v, tilt_now))
            g_s = sensor_from_body(tilt_pitch(g_v, tilt_now))
            for i in range(3):
                imu_acc_sum[i] += a_s[i] + acc_bias[i] + rng.gauss(0, acc_noise)
                imu_gyr_sum[i] += g_s[i] + gyro_bias[i] + rng.gauss(0, SIG_GYRO)
            imu_n += 1

        # GNSS: ground velocity, delivered with latency
        vel_hist.append((t, vel[0], vel[1]))
        while vel_hist and vel_hist[0][0] < t - 3.0:
            vel_hist.pop(0)
        if t >= next_gnss:
            next_gnss += gnss_dt
            tv = t - gnss_latency
            old = min(vel_hist, key=lambda e: abs(e[0] - tv))
            vn = old[1] + rng.gauss(0, SIG_GNSS)
            ve = old[2] + rng.gauss(0, SIG_GNSS)
            # NMEA RMC resolution: 0.1 kn, 0.1 deg
            spd = round(math.hypot(vn, ve) / 0.514444, 1) * 0.514444
            trk = math.radians(round(math.degrees(math.atan2(ve, vn)), 1))
            gnss_new = (spd * math.cos(trk), spd * math.sin(trk))

        # own receiver at 10 Hz (truth delayed by its latency)
        if gnss10_file is not None:
            hist10.append((t, pos[0], pos[1], -pos[2], vel[0], vel[1], vel[2],
                           math.degrees(math.atan2(cols[0][1], cols[0][0]))))
            while hist10 and hist10[0][0] < t - 1.0:
                hist10.pop(0)
            if t >= next_gnss10:
                next_gnss10 += GNSS10_DT
                old = min(hist10, key=lambda e: abs(e[0] - (t - GNSS10_LATENCY)))
                a_ = math.exp(-GNSS10_DT / TAU_GNSS10_POS)
                sig = (SIG_GNSS10_H, SIG_GNSS10_H, SIG_GNSS10_Z)
                for i in range(3):
                    pos_err[i] = a_ * pos_err[i] + math.sqrt(1 - a_ * a_) * sig[i] * rng.gauss(0, 1)
                north = old[1] + pos_err[0]
                east = old[2] + pos_err[1]
                lat = LAT0 + north / 111195.0
                lon = LON0 + east / (111195.0 * math.cos(math.radians(LAT0)))
                hmsl = old[3] + pos_err[2]
                hdg = ""
                if dgnss:
                    off = dgnss_offset[1] if dgnss_offset is not None and t >= dgnss_offset[0] else 0.0
                    hdg = "%.2f" % ((old[7] + off + rng.gauss(0, SIG_DGNSS_HDG)) % 360.0)
                gnss10_file.write("%.6f,%.8f,%.8f,%.2f,%.2f,%.3f,%.3f,%.3f,0.15,1.2,18,3,%s\n" % (
                    t, lat, lon, hmsl, hmsl + 47.5, old[4] + rng.gauss(0, SIG_GNSS10_V),
                    old[5] + rng.gauss(0, SIG_GNSS10_V), old[6] + rng.gauss(0, SIG_GNSS10_VD), hdg))

        # magnetometer
        if t >= next_mag and not no_mag:
            next_mag += MAG_DT
            mb = matT_vec(cols, m_ned)
            mb = [sum(soft[i][j] * mb[j] for j in range(3)) + MAG_HARD[i] for i in range(3)]
            if mag_disturb is not None and t >= mag_disturb[0] and t < mag_disturb[1]:
                mb = [mb[0] + 15.0, mb[1] + 20.0, mb[2] - 5.0]
            # the magnetometer sits on the same chip: tilted with the board
            ms = sensor_from_body(tilt_pitch(mb, tilt))
            mag_new = [round((x + rng.gauss(0, SIG_MAG)) / MAG_LSB) * MAG_LSB for x in ms]

        if t >= next_loop:
            next_loop += LOOP
            static_updated = loop_counter & 1
            if static_updated:
                p_static_meas = p_static + rng.gauss(0, SIG_MS5611)
            else:
                p_tek_meas = p_tek_lag + rng.gauss(0, SIG_MS5611)
            p_dyn_meas = qdyn + ams_offset + rng.gauss(0, SIG_AMS)
            line = "%.6f,%d,0,%.2f,%.2f,%.3f,0,0" % (t, static_updated, p_tek_meas, p_static_meas, p_dyn_meas)
            if imu_n:
                line += ",%d,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f\n" % (
                    imu_n, *(x / imu_n for x in imu_acc_sum), *(x / imu_n for x in imu_gyr_sum))
            else:
                line += ",0,,,,,,\n"
            line = line[:-1]
            line += (",%.2f,%.2f,%.2f" % tuple(mag_new)) if mag_new else ",,,"
            line += (",%.2f,%.2f\n" % gnss_new) if gnss_new else ",,\n"
            mag_new = None
            gnss_new = None
            raw.write(line)
            imu_acc_sum = [0.0, 0.0, 0.0]
            imu_gyr_sum = [0.0, 0.0, 0.0]
            imu_n = 0
            loop_counter += 1

            pitch = math.degrees(math.asin(-xb[2]))
            roll = math.degrees(math.atan2(yb[2], zb[2]))
            # sink of the glider itself in still air at this speed and load (for reference)
            sink = drag * v / (MASS * G)
            hdg = math.degrees(math.atan2(xb[1], xb[0])) % 360.0
            truth.write("%.6f,%.3f,%.4f,%.3f,%.4f,%.4f,%.2f,%.2f,%.3f,%.4f,%.1f,%.1f,%.2f,%.3f,%.3f\n" % (
                t, h, -vel[2], v, te_true, -w[2], roll, pitch, n_load, te_true + sink, pos[0], pos[1],
                hdg, air.wind[0], air.wind[1]))

        # integrate (semi-implicit Euler)
        for i in range(3):
            vel[i] += acc[i] * DT
            pos[i] += vel[i] * DT

    raw.close()
    truth.close()
    if gnss10_file is not None:
        gnss10_file.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario")
    ap.add_argument("prefix")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--tilt", type=float, default=0.0, help="board pitch mounting angle (deg)")
    ap.add_argument("--aoa0", type=float, default=math.degrees(ALPHA0), help="zero lift angle of attack (deg)")
    ap.add_argument("--tek-factor", type=float, default=TEK_FACTOR)
    ap.add_argument("--acc-noise", type=float, default=SIG_ACC, help="accelerometer noise incl. vibration (m/s^2)")
    ap.add_argument("--cla", type=float, default=CL_ALPHA, help="lift slope dCL/dalpha (1/rad)")
    ap.add_argument("--vib-freq", type=float, default=0.0, help="panel vibration frequency (Hz)")
    ap.add_argument("--vib-acc", type=float, default=0.0, help="panel vibration acceleration amplitude (m/s^2)")
    ap.add_argument("--vib-rot", type=float, default=0.0, help="panel rocking amplitude (deg)")
    ap.add_argument("--flex", type=float, default=0.0, help="panel pitch deflection per g extra load (deg)")
    ap.add_argument("--mag-disturb", type=float, nargs=2, metavar=("T0", "T1"),
                    help="extra cockpit field (15, 20, -5 uT) between T0 and T1 (s)")
    ap.add_argument("--gnss-dt", type=float, default=GNSS_DT, help="GNSS period (s)")
    ap.add_argument("--gnss-latency", type=float, default=GNSS_LATENCY, help="GNSS latency (s)")
    ap.add_argument("--no-mag", action="store_true", help="no magnetometer data")
    ap.add_argument("--acc-bias", type=float, default=0.15, help="accelerometer offset sigma per axis (m/s^2)")
    ap.add_argument("--device", type=int, default=None, help="device number: accelerometer offset independent of the seed")
    ap.add_argument("--gnss10", action="store_true", help="own receiver at 10 Hz: also write OUT_PREFIX.gnss.csv")
    ap.add_argument("--dgnss", action="store_true", help="with --gnss10: heading from two antennas")
    ap.add_argument("--dgnss-offset", type=float, nargs=2, metavar=("T0", "DEG"),
                    help="fault: heading of two antennas off by DEG from T0 (s) on")
    ap.add_argument("--soft-iron", type=float, default=1.0,
                    help="soft iron of the cockpit: deviation of MAG_SOFT from the identity times this")
    a = ap.parse_args()
    run(a.scenario, a.prefix, a.seed, a.tilt, math.radians(a.aoa0), a.tek_factor, a.acc_noise, a.cla,
        a.vib_freq, a.vib_acc, a.vib_rot, a.flex, a.mag_disturb, a.gnss_dt, a.gnss_latency, a.no_mag, a.acc_bias, a.device,
        a.gnss10 or a.dgnss, a.dgnss, a.dgnss_offset, a.soft_iron)


if __name__ == "__main__":
    main()
