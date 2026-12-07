# Vario fusion: simulator, replay and evaluation

Tools to develop and check the inertial vario fusion (`fusion/vario_fusion.c`)
without hardware, and later with real flight logs.

| File | Purpose |
|---|---|
| `simulate.py` | Glider flight simulator. Writes sensor data in the format of sensord's `raw_log` plus a truth file. |
| `../fusion_replay.c` | Runs the current sensord vario (Kalman on the TEK pressure) and the new fusion on a raw log. Build with `make fusion_replay`. |
| `evaluate.py` | Compares both against the simulator truth, writes metrics and a plot. |
| `evaluate_wind.py` | Heading and wind (`fusion/heading_wind.c`) against the truth: RMS/max straight vs. turning, time to first valid wind, magnetometer on/off time, `--plot`. |
| `run_all.sh` | All scenarios in one go. |

```
make fusion_replay
tools/sim/run_all.sh /tmp/sim                 # simulate, replay, evaluate, plots in /tmp/sim/*.png
./fusion_replay -p sig_bx=0.03 /tmp/sim/mixed.csv > r.csv   # try a parameter
./fusion_replay sensord-raw-20270412-101500.csv > r.csv     # a real flight log
```

## The algorithm

1. **Attitude** (roll/pitch) from the gyro, slowly corrected towards the
   gravity direction from the accelerometer (gain 0.15/s). The inertial
   acceleration of a coordinated flight (dv/dt along the flight path,
   angular rate x airspeed) is removed first, so the attitude stays correct
   while circling and pulling up.
2. **Kalman filter**, 6 states: altitude, vertical speed, vertical
   acceleration bias, true airspeed, longitudinal acceleration bias and an
   angle of attack offset.
   - Prediction with the vertical acceleration (earth frame) and the
     acceleration along the flight path. The flight path is body X turned
     by the angle of attack; that angle is estimated from load factor and
     dynamic pressure (`fusion_aoa_coeff`) plus the learned offset (zero
     lift angle, pitch mounting angle of the board).
   - Corrections: static pressure (altitude), dynamic pressure (airspeed),
     TEK pressure (energy altitude h + k v²/2g, low weight).
3. **TE vario** = vz + v · dv/dt / g, smoothed with 0.5 s.

The bias of the longitudinal acceleration is tracked slowly, so the energy
exchange of the pilot (pull-up, push-over) is compensated from the IMU,
while airspeed changes caused by horizontal gusts are not turned into vario
signals. That is the main difference to a pneumatic TEK probe.

## Simulator

Point mass glider (350 kg, 10.5 m², L/D about 40) in an air mass with
thermals and smooth turbulence; the forces act on the air-relative
velocity, so gusts change airspeed physically. Body attitude follows from the
angle of attack. Sensors as on the OpenVario sensorboard: MS5611 static and
TEK read alternately every 12.5 ms (1.3 Pa noise), AMS5915 (0.4 Pa),
MPU-9150 at 100 Hz with 42 Hz low pass, noise, accelerometer and gyro bias.
The TEK probe has a factor of 0.95 and 0.12 s tube lag.

Scenarios: `glide` (calm), `pullup` (160 ↔ 90 km/h), `thermal` (3 m/s,
40° bank), `turbulence` (strong), `mixed` (5 min with wind, two thermals,
speed changes, left and right circles).

Options for robustness checks: `--seed`, `--tilt` (board pitch mounting
angle), `--aoa0`, `--cla`, `--tek-factor`, `--acc-noise`.

## Metrics

- `air1s`: RMS error against "air mass climb minus glider sink", 1 s
  smoothed: the lift the pilot is looking for.
- `lag`: delay of the vario against that reference.
- `maxerr`: largest error against the true TE vario (1 s), e.g. a stick
  thermal in a pull-up.
- `rms`, `rms1s`: against the true total energy rate including the energy
  exchanged with horizontal gusts.

## Results (2026-12-06, defaults, mean of seeds 2–6)

| Scenario | Filter | air1s m/s | lag s | maxerr m/s |
|---|---|---|---|---|
| pullup | today | 0.190 | 0.58 | 0.80 |
| | fusion | **0.128** | **0.38** | **0.50** |
| thermal | today | 0.324 | 1.51 | 1.26 |
| | fusion | **0.183** | **0.41** | **1.07** |
| turbulence | today | 1.431 | 1.98 | 7.36 |
| | fusion | **1.028** | **0.06** | 7.40 |
| mixed | today | 0.727 | 1.75 | 3.95 |
| | fusion | **0.518** | **0.34** | **3.61** |

Robustness (seed 1): board pitched −8° … +5°, angle of attack coefficient
off by −20 … +25 %, zero lift angle −5°, accelerometer noise ×5 and TEK
probe factor 0.85 / 1.05 change the fusion results only slightly. The
current sensord vario depends on the TEK probe: with factor 0.85 or 1.05 its
pull-up error doubles (max 1.5 m/s).

Known limits:
- The longitudinal bias converges in the first ~30 s of flight (on the
  ground it is not observable); during that time the TE error can be up to
  about 0.3 m/s in speed changes.
- After a flap change the angle of attack offset has to be learned again
  (needs a few load changes).
- Simulation only. Real logs are needed to confirm the noise levels and
  tune the parameters.

## Instrument panel vibration (2026-12-06)

`simulate.py` options: `--vib-freq` (Hz), `--vib-rot` (rocking amplitude, deg,
about the pitch axis plus half of it about roll), `--vib-acc` (translational
vibration, m/s²), `--flex` (panel pitch deflection, deg per g of extra load).

Fusion changes for a non-rigid panel:
- the attitude correction (centripetal term v·ω) uses IMU signals low-passed at
  `att_fc` = 3 Hz, the angle of attack uses `aoa_fc` = 10 Hz
- the Kalman inputs are computed at full rate in the earth/path frame (where
  vibration is zero mean) and filtered at `input_fc` = 30 Hz
- the initial attitude is averaged over 0.5 s, followed by a 5 s alignment phase
  with a higher gain; the AoA offset is limited to ±15°
- the output low-pass has two stages (same delay, stronger damping)
- the IMU dt is the time covered by the FIFO samples, not the loop time

Mean over seeds 2–4, new air1s/maxerr (old air1s):

| case | pullup | thermal | mixed |
|---|---|---|---|
| rigid (seeds 2–6) | 0.15/0.79 (0.19) | 0.17/0.92 (0.32) | 0.52/3.67 (0.73) |
| 3 Hz ±2°, 0.3 g | 0.17/0.93 (0.19) | 0.32/1.23 (0.31) | 0.78/4.36 (0.76) |
| 6 Hz ±1°, 0.5 g | 0.19/0.90 (0.19) | 0.42/1.29 (0.31) | 0.77/4.55 (0.76) |
| 12 Hz ±0.5°, 1 g | 0.22/1.05 (0.19) | 0.17/0.95 (0.31) | 0.54/3.88 (0.76) |
| 25 Hz ±0.2°, 1.5 g | 0.29/1.02 (0.19) | 0.18/1.02 (0.31) | 0.58/4.01 (0.76) |
| flex 2°/g | 0.41/3.00 (0.19) | 0.18/0.94 (0.31) | 0.61/4.03 (0.76) |

Before these changes 3–6 Hz rocking made the fusion diverge (errors of 5–20 m/s).
Slow rocking (≤ 6 Hz) is in the frequency range of real aircraft motion and
cannot be filtered out; there the fusion is only as good as the old vario.
Panel flex that grows with the load factor is not observable and hurts pull-ups.

## Heading and wind (2026-12-06)

`fusion/heading_wind.c` is an EKF with 12 states: heading, heading-rate bias,
wind N/E, earth field N/E/D, magnetometer bias X/Y/Z, magnetometer heading
offset, GNSS latency. Its output is Larus-compatible ($PLARA/$PLARW for the
XCSoar Larus driver); the algorithm is our own. The heading is driven by
the gyro (from the fusion attitude) and corrected by the GNSS ground velocity
= heading-rotated air velocity (TAS, AoA, attitude) + wind. In straight flight
heading and wind are not separable from one GNSS fix, only over changes of
heading; the magnetometer bridges straight legs.

Magnetometer: learned while turning (field model and offset), used as a
heading measurement afterwards; switched on after one full circle when it
agrees with the GNSS heading within 5 deg, off above 15 deg or 25 % field
change, back on after 30 s agreement, relearned after 120 s off.

```
python3 tools/sim/simulate.py xc /tmp/hw/xc --seed 1     # 800 s cross country
./fusion_replay /tmp/hw/xc.csv > /tmp/hw/xc.r.csv
python3 tools/sim/evaluate_wind.py /tmp/hw/xc.truth.csv /tmp/hw/xc.r.csv --skip 70 --plot /tmp/hw/xc.png
```

Results xc (after the 65 s start until first circling):

| Case | heading RMS | wind RMS | wind max |
|---|---|---|---|
| seed 1 / 2 / 3 | 1.1 / 1.5 / 0.7 deg | 0.52 / 0.63 / 0.43 m/s | 1.6 / 1.8 / 1.0 m/s |
| without magnetometer, seed 1 | 1.2 deg | 0.73 m/s | 2.9 m/s |
| GNSS latency 0.8 s (learned 0.87) | 1.1 deg | 0.50 m/s | 1.6 m/s |
| same without latency learning | 7.5 deg | 1.76 m/s | 3.7 m/s |
| magnetic disturbance 350–450 s | mag switched off at the disturbance, relearned and on again | | |

The fix of the gyro bias learning (only below 3 deg/s rotation) removed an
attitude error of up to 11 deg after circling, which made the magnetometer
heading wrong (vertical field 44 uT) and also improved the vario.

## IMU self calibration after Larus (2026-12-06)

`fusion/imu_cal.c` ports two procedures of the Larus flight sensor (see the file
header): the six position accelerometer calibration and the mounting trim.
The simulator models one device over several flights with `--device N`
(accelerometer offset independent of the seed, sigma `--acc-bias`);
`sixpos.py` writes the workshop log (device on six sides, one slanted
position that has to be rejected, `--tilt-err` for an inexact housing).

Device 7, `--acc-bias 1.0` (offsets 1.1, -1.4, -1.7 m/s^2, the limit of
the MPU-9150 data sheet), panel tilted 10 deg, flights seeds 2–4:

| calibration file | heading rms | wind rms | vario (mixed) |
|---|---|---|---|
| none | 6.7–9.4 deg | 2.9–4.3 m/s | not aligned (classic vario sent) |
| six positions | 3.7–4.7 deg | 0.54–0.63 m/s | 0.52 |
| plus trim learned in flight 1 | 1.1–1.6 deg | 0.49–0.88 m/s | 0.52 |

The six position result matches the simulated offsets within 3 mm/s^2 with
up to 9 deg tilt per side (the tilt is computed from the horizontal axes
and corrected; Larus requires 2.3 deg).

Findings that changed the procedures:

- **Offset or tilt:** in straight flight an accelerometer offset looks like
  a panel tilt. A trim learned with uncalibrated offsets (7 deg roll from a
  1.4 m/s^2 Y offset) acts differently in a turn and let the heading run
  away by up to 80 deg. The trim is therefore only learned with a
  calibrated accelerometer, and attitude and wind go to XCSoar only then
  (`imu_require_cal`). The GNSS velocity residual does not reveal this case:
  the filter turns the attitude error into a wrong but consistent wind.
- **Alignment:** the 1 g check of the alignment (4 %) never passed with a
  0.18 g offset; the fusion now learns |f| at rest on the ground (`g_ref`,
  also stored for a start in flight).
- **Pitch convention:** as in Larus the aircraft is level in straight
  flight. Against the simulated fuselage (about 2 deg nose up at cruise)
  this costs about 0.2 deg heading rms in circles; the horizon in XCSoar
  shows 0 deg in straight flight.

Tested and **not** taken over:

- **3D magnetometer calibration** (`compass_calibrator_3D`, 40 heading
  sectors per circling direction, least squares, IIR blending): the fit
  needs heading and attitude as reference. With the 1 Hz FLARM GNSS this
  reference has systematic errors while circling; the fitted matrix was off
  (Y gain 0.957 instead of 1.031, offsets 2–4 uT), and heading and wind got
  worse (mean of 6 flights: wind 0.56 -> 0.66 m/s, straight heading
  1.06 -> 1.26 deg). The fast one-direction mode is badly conditioned with
  steady circles (all samples on a cone). Larus has 10 Hz GNSS or a dual
  antenna heading.
- **Earth field model** and an inclination check: without the 3D
  calibration the measured inclination scatters 4–8 deg (soft iron,
  attitude), too much to detect a disturbance; the existing checks switch
  the magnetometer off at a disturbance also without GNSS (gyro heading).

## Flight safety review (2026-12-07)

New scenario `winch`: 20 s standing (tail and one wing down), ground roll
with 0.8 g, rotation into a 42 deg climb (20 m/s), release at 330 m, then
straight flight, a turn and circling. Until now every scenario started in
flight at 1500 m.

Winch launch, 3 seeds: no restart of the fusion; the vario follows the
launch (22 m/s) better than the classic one (rms 0.6 against 1.2 m/s in
the climb). The ground roll below 25 km/h has no airspeed: the
acceleration is taken as gravity for about 1 s and leaves a pitch error of
3 to 5 deg, gone before the release. The divergence limit was 25 m/s, too
close to a strong launch: now 40 m/s.

Findings and what was added:

| case | before | now |
|---|---|---|
| started in flight in strong turbulence (`turbulence --seed 3`) | aligned with 12 deg pitch error, vario wrong by 7 to 8 m/s for 10 s | classic vario until both agree (27 s) |
| IMU values frozen (acc, gyro or both, from t = 120 s in `mixed`) | wrong by more than 3 m/s for 13 to 58 s, never detected | classic vario after 0.25 s |
| accelerometer reads zero | restart after 70 s | classic vario after 0.25 s |
| no IMU samples at all (bus error, chip reset) | vario stays at its last value | classic vario after 0.5 s (main.c, not in the replay) |
| gyro offset jumps by 5 deg/s | never detected | restart after 95 s (slow supervision) |
| accelerometer gain +30 % on Z, offset +2 m/s^2 on X | tolerated (rms 1.4 to 1.5 against 1.3 m/s) | same |

Supervision (`vf_supervise`): the difference to the classic vario, low
passed with 3 s, has to stay below 1 m/s for 5 s before the fusion vario,
attitude and wind are sent; with 30 s it must stay below 3 m/s afterwards
(largest value in 37 runs without a fault: 0.94). No false trip in these
runs, including panel vibration, flex, a TEK factor of 0.8 and 1.2 and an
uncalibrated accelerometer. Release after 5.5 s on the ground, 8 to 32 s
after a start in flight.

Tried and dropped: the attitude residual between gyro and accelerometer as
a fault signal (0.17 with 8 Hz panel vibration, 0.20 with the gyro fault)
and the rms of the vario difference (4 during a winch launch, 6 to 8 with
the gyro fault, not earlier than the slow supervision).
