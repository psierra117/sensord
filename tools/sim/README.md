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
- **Mounting (changed 2026-12-08):** only the ground measurement sets
  roll and pitch; in flight only a roll offset of at most 2 deg is learned
  on top of it (120 s straight flight, used from the next start). The
  table above ("trim learned in flight 1") shows the old in-flight roll
  and pitch trim; the ground measurement gives 1.3–1.7 deg heading rms in
  the same flights.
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

## Larus navigator with Single- or Dual-GNSS (2026-12-07)

With an own receiver (u-blox on USB, 10 Hz) sensord_fusion runs the
navigator of the Larus flight sensor (`larus/`, unchanged sources of
sw_algorithms_lib ff3db42; adapter `fusion/larus_nav.cpp`). The simulator
writes the receiver with `--gnss10` (NAV-PVT: position with a slowly
varying error of 1.5 m horizontal and 3 m vertical, velocity noise 0.05 m/s
horizontal and 0.08 m/s down, 50 ms latency); `--dgnss` adds the heading
of two antennas (0.3 deg noise, second antenna on the longitudinal axis).

```
python3 tools/sim/simulate.py xc /tmp/l/xc --seed 1 --gnss10 --dgnss
./fusion_replay -L -G /tmp/l/xc.gnss.csv /tmp/l/xc.csv > /tmp/l/xc.r.csv
python3 tools/sim/evaluate_larus.py /tmp/l/xc.truth.csv /tmp/l/xc.r.csv
```

`evaluate_larus.py` compares after 60 s while airborne: rms of roll,
pitch, heading (deg), TE vario against the true TE vario over 1 s and
against the air mass over 1 s (m/s, as `evaluate.py`), wind vector (m/s).
"ours" is the fusion as it runs with the FLARM GPS (1 Hz) in the same run.

Seed 1, `-L`, two antennas:

| run | method | roll | pitch | heading | te1s | air1s | wind |
|---|---|---|---|---|---|---|---|
| xc | ours | 1.22 | 1.06 | 1.16 | 1.025 | 0.423 | 0.49 |
| xc | Larus | 1.24 | 1.15 | 1.64 | 0.960 | 0.354 | 0.63 |
| mixed | ours | 1.09 | 0.96 | 2.16 | 1.045 | 0.438 | 1.04 |
| mixed | Larus | 1.51 | 1.02 | 2.45 | 1.138 | 0.618 | 1.13 |
| turbulence | ours | 1.58 | 1.25 | 12.07 | 2.599 | 0.719 | 6.42 |
| turbulence | Larus | 1.19 | 1.33 | 0.13 | 2.338 | 0.337 | 1.00 |
| winch | ours | 0.99 | 1.04 | 1.82 | 0.553 | 0.254 | 0.84 |
| winch | Larus | 1.12 | 1.39 | 1.71 | 0.596 | 0.354 | 0.61 |

One antenna: the heading comes from the magnetometer with the Larus 3D
calibration, which is learned while circling. Without a stored
calibration Larus starts with the identity; the cockpit field of the
simulator (17 uT, a third of the earth field) then gives 15 to 30 deg
heading error and, at the first circle, up to 30 deg roll error. The
first calibration after one steady circle was useless (heading off by 120
deg): in a perfectly steady circle the field in the body frame lies on a
circle in a plane, and the least squares fit of the 3D calibration is
nearly singular. Real circles vary more, but this can also happen in
flight. Therefore the adapter starts the Larus calibration from our
magnetometer model as soon as that is on (`larus_nav_seed_mag`); Larus
then treats it as an old calibration, needs circles in both directions and
averages (lethargy 0.75), as in the firmware.

One antenna, first flight (seed 1, no stored calibration, start from our
model):

| run | method | roll | pitch | heading | te1s | air1s | wind |
|---|---|---|---|---|---|---|---|
| xc | ours | 1.27 | 1.04 | 0.94 | 0.961 | 0.404 | 0.45 |
| xc | Larus | 5.48 | 4.04 | 8.50 | 1.176 | 0.827 | 4.03 |
| winch | ours | 1.03 | 1.01 | 1.46 | 0.655 | 0.276 | 0.72 |
| winch | Larus | 4.35 | 4.87 | 12.56 | 1.380 | 1.217 | 4.73 |

One antenna, second flight (seed 2) with the calibration stored by the
first (`-M file`, `-S`):

| run | method | roll | pitch | heading | te1s | air1s | wind |
|---|---|---|---|---|---|---|---|
| xc | ours | 0.89 | 1.76 | 0.92 | 0.994 | 0.399 | 0.58 |
| xc | Larus | 0.91 | 1.88 | 2.66 | 0.951 | 0.379 | 1.00 |
| mixed | ours | 1.06 | 2.16 | 4.64 | 1.106 | 0.606 | 2.16 |
| mixed | Larus | 2.10 | 1.85 | 3.17 | 1.071 | 0.678 | 1.13 |
| turbulence | ours | 1.36 | 2.07 | 9.44 | 2.182 | 0.919 | 4.48 |
| turbulence | Larus | 0.67 | 2.14 | 5.33 | 2.144 | 0.407 | 3.47 |
| winch | ours | 1.00 | 1.52 | 1.79 | 0.593 | 0.304 | 0.48 |
| winch | Larus | 1.16 | 1.57 | 4.02 | 0.716 | 0.489 | 1.47 |

Summary: with two antennas Larus is as good as ours and much better in
turbulence (heading and wind). With one antenna and a stored calibration
it is similar (better in turbulence and mixed, worse in the winch
scenario); in the first flight with one antenna it is clearly worse until
its magnetometer is calibrated. In sensord_fusion Larus results are sent
only after its vario agreed with the classic vario for 5 s (as ours), and
our filters keep running as the fallback. Only the simulator: the
simulator has no magnetic disturbances in turns and circles very
steadily.

### Start in flight, release and supervision (2026-12-07)

`fusion/larus_guard.c`, used by sensord_fusion and fusion_replay alike.
The firmware start (attitude from acceleration and magnetometer, or roll
and pitch 0 with the D-GNSS heading) is right on the ground only. When the
receiver is plugged in during the flight, Larus now starts from the
attitude of our fusion once that is released (heading from D-GNSS or our
filter), else in steady straight flight as the firmware, else it waits.
Release needs 5 s of agreement of the vario (classic) and of roll and
pitch (our fusion, 3 s mean below 5 deg); with one antenna also a
magnetometer calibration. Released, a 3 s attitude difference above
8 deg holds Larus back at once.

Why the attitude checks: with one antenna and the uncalibrated
magnetometer, Larus was released (vario fine) and then showed roll errors
of 36 deg (xc), 25 deg (mixed) and 22 deg (winch) at the first circle; the
30 s supervision was too slow. With the checks the largest errors while
Larus is in use are 6.3 deg roll and 5.3 deg pitch in all runs (ours: up
to 3.5 deg); with one antenna Larus is used from the start of its
magnetometer calibration (xc: from 204 s) and not at all in `turbulence`.
Two antennas: unchanged, in use from 6 to 25 s.

Plugged in during the flight (`-g t`, also while circling): xc, mixed,
winch with two antennas at 70, 100, 150, 200 s and xc with one antenna
and a stored calibration at 70, 100, 200, 400 s: always started from our
fusion, in use 11 to 23 s later, largest error while in use 5.1 deg roll,
3.6 deg pitch; no restart, no hold back. `turbulence --seed 3` (our fusion
released only after 27 s), plugged in at 2 s: Larus waits, starts at 21 s
in straight flight, in use from 34 s. Unplugged while circling (`-u 250`):
our values take over. The 1 Hz path is unchanged (replay output
identical).

## Magnetometer ground calibration (2026-12-08)

`fusion/mag_ground.c`: the aircraft is pushed around once on the ground
(380 deg). Turning about the vertical puts the field on a circle in the
horizontal plane; a conic least squares fit gives its centre (cockpit
field, horizontal part) and radius R. With the inclination of the Larus
earth field model at the GNSS position the vertical part is
`mean vertical - R tan(incl)` and the earth field `R / cos(incl)`.
Rejected: ratio of the axes above 1.25, rms above 2 uT, R below 5 uT,
more than 400 s, aircraft not on the ground.

Scenario `swing`: 160 s on the ground, two turns pushed irregularly, tail
7 deg down, wing 4 deg down, then a winch launch.

```
python3 tools/sim/simulate.py swing /tmp/m/sw --seed 1 --device 7 --acc-bias 1.0 --tilt 10
./fusion_replay -m -P 50,8.5 -c /tmp/m/cal -C /tmp/m/cal /tmp/m/sw.csv > /dev/null
```

Result: cockpit field 5.7 / -8.6 / 14.3 uT (simulated 6 / -9 / 14),
earth field 48.6 uT (49).

**Simulator error (fixed 2026-12-08):** the magnetometer was not tilted
with the panel (`--tilt`), accelerometer and gyro were. Results with
`--tilt` and the magnetometer before this date are off (the ground
calibration with tilt 10 gave 15.8 instead of 6 uT in X); with tilt 0
nothing changes (regression identical).

Our heading filter starts from it (earth field from the model, magnetic
deviation 0 with 4 deg sigma, magnetometer on at once; the 15 deg GNSS
check stays the safety net). FLARM-GNSS, device 7, panel 10 deg, ground
mounting, several flights:

| | magnetometer on | heading 10–40 s | heading 40–160 s | whole flight |
|---|---|---|---|---|
| without | after about 160 s | 13–20 deg | 7–8 deg | 0.68–0.92 deg |
| with ground calibration | at 1 s | 3.4–4.3 deg | 1.9–2.1 deg | 0.81–1.01 deg |

The gain is the first minutes; over the whole flight it is neutral (the
in-flight learning reaches the same state after the first circle).

## Larus with one antenna: heading check (2026-12-08)

Larus computes its GNSS/INS vario with its own wind; with one antenna its
heading comes from the magnetometer. In first flights (no stored 3D
calibration) the Larus heading was 4–5 deg off and its vario worse than
ours (air1s 0.74 against 0.37 m/s, released by the vario and attitude
checks alone). `larus_guard.c` now uses Larus with one antenna only while
its heading agrees with ours (3 s mean below 3 deg for 5 s; above 6 deg
it is held back at once). Two antennas: no change.

Single-GNSS after the check (several scenarios and seeds):

| | Larus in use | vario air1s sent | heading | wind |
|---|---|---|---|---|
| Larus (when sent) | 12–100 % | 0.34–0.40 | 1.3–3.1 deg | 0.7–1.65 m/s |
| ours with FLARM-GNSS | – | – | 0.7–1.2 deg | 0.37–0.73 m/s |

`evaluate_larus.py` row "sent": what XCSoar gets (Larus where it is in
use, ours elsewhere).

**Stage order not confirmed everywhere.** Dual-GNSS, vario air1s Larus /
ours: xc 0.354 / 0.423, turbulence 0.336 / 0.719, but mixed seed 2
0.638 / 0.399 and the free flight after the winch launch (from 5 s after
the release at 48 s, `evaluate_larus.py --skip 53`; the vario on the
winch does not matter), seeds 1–4: 0.357 / 0.254, 0.392 / 0.289,
0.291 / 0.255, 0.331 / 0.228. Stage 1 before stage 2 is an assumption
until real flights are evaluated.

Regression (unchanged, bit for bit): mixed air1s 0.708 / 0.594 (`-L`);
xc1 heading 1.04 deg wind 0.51 m/s; xc2 1.41 deg 0.64 m/s.

## Best algorithm per quantity with an own receiver (2026-12-08, experiment)

Question: with Single- or Dual-GNSS, are our filters with the receiver
better than the Larus navigator? `fusion_replay -G … -F mask[,…]` lets our
filters use the receiver (not yet in sensord_fusion): 1 = 10 Hz ground
velocity for heading and wind, 2 = GNSS climb for the vario
(`vf_update_gnss_vz`), 4 = heading of two antennas (`hw_update_heading`),
8 = airspeed from GNSS velocity minus the mean wind
(`vf_update_gnss_airspeed`), 16 = only above 1/tau, pitot below.
New column `w_air`: vertical air mass motion from the 3D wind triangle.
Evaluation over the whole airborne time after 60 s (winch: after 53 s).

Heading and wind (Dual-GNSS, `-F 7`):

| scenario | ours FLARM-GNSS | ours + two antennas | Larus |
|---|---|---|---|
| winch 1–2 | 1.6–1.9 deg, 0.64–0.89 m/s | 0.09–0.10 deg, 0.26–0.31 m/s | 1.7–3.4 deg, 0.65–0.67 m/s |
| xc 1–2 | 1.2–2.3 deg, 0.49–1.03 m/s | 0.10–0.11 deg, 0.43–0.45 m/s | 1.7–2.4 deg, 0.55 m/s |
| mixed 1–2 | 2.1–2.2 deg, 0.95–1.04 m/s | 0.13–0.14 deg, 0.47–0.49 m/s | 2.4–2.8 deg, 0.64–0.65 m/s |
| turbulence 1–2 | 11–12 deg, 6.0–6.4 m/s | 0.11–0.14 deg, 0.90–0.96 m/s | 0.13–0.14 deg, 0.64–0.69 m/s |

With the D-GNSS heading our filter gives the best heading everywhere and
the best wind except in strong turbulence. The 10 Hz velocity alone
(Single-GNSS, `-F 1`) brings no consistent gain over 1 Hz. In
`turbulence` (no turns, no magnetometer calibration) our heading without
two antennas is lost (11–12 deg).

Vario (air1s, m/s):

| | turbulence 1–2 | xc 1–2 | mixed 1–2 | winch 1–4 |
|---|---|---|---|---|
| ours | 0.72–0.74 | 0.41–0.42 | 0.40–0.44 | 0.23–0.29 |
| + GNSS climb (`-F 2`) | unchanged | unchanged | unchanged | unchanged |
| + GNSS airspeed, complementary 5 s (`-F 31,1,0.15,1,0.1,20,5 -p sig_v_min=3`, xc1/mixed1/winch1) | 0.50 | 0.45 | 0.45 | 0.25 |
| Larus | 0.33 | 0.35–0.38 | 0.62–0.64 | 0.29–0.39 |
| mean of ours and Larus | 0.45 | 0.32 | 0.42–0.43 | 0.21–0.29 |

- The GNSS climb does not help: the pressure and IMU climb is already as
  good. The vario error is in the energy term.
- Larus wins in turbulence because its energy term uses the inertial
  velocity minus the mean wind; the pitot follows horizontal gusts. Our
  filter with the GNSS airspeed gets half way; above about 5 s the pitot is
  better, because a wind error of 0.45 m/s swings the inertial airspeed
  while circling.
- The errors of both varios are only weakly correlated (0.2–0.4): their
  mean is better than the better one in xc and winch.

Vertical air mass motion from the 3D wind triangle (`w_air`, 1 s): 1.1–2.9
m/s RMS in calm scenarios (winch: mean -1.18, std 0.84), against 0.25–0.44
for TE vario plus the true polar sink (what XCSoar shows as netto). The
triangle needs the flight path angle (pitch minus angle of attack) to
about 0.2 deg (1 deg = 0.5 m/s at 100 km/h); ours is off by about 2.4 deg
(angle of attack offset only weakly observable, pitch reference). Without
a much better absolute angle of attack it is no alternative.

## Standard setup: Single-GNSS, all ground calibrations (2026-12-08)

Assumed in every aircraft: own receiver at 10 Hz (one antenna), the
accelerometer calibrated on six sides in the workshop, the mounting
measured on the ground in the attitude of the weighing report, the
magnetometer calibrated by turning the aircraft on its main wheel with a
GNSS position. Dual-GNSS is optional.

```
python3 tools/sim/sixpos.py /tmp/s/ws --device 7 --acc-bias 1.0
./fusion_replay -C /tmp/s/cal /tmp/s/ws.csv > /dev/null
python3 tools/sim/simulate.py groundcal /tmp/s/gc --seed 1 --device 7 --acc-bias 1.0 --tilt 10
./fusion_replay -c /tmp/s/cal -C /tmp/s/cal -W 2 -m -P 50,8.5 /tmp/s/gc.csv > /dev/null
python3 tools/sim/simulate.py xc /tmp/s/xc1 --seed 1 --device 7 --acc-bias 1.0 --tilt 10 --gnss10
./fusion_replay -L -c /tmp/s/cal -P 50,8.5 -G /tmp/s/xc1.gnss.csv -F 32 /tmp/s/xc1.csv > /tmp/s/r.csv
```

All in one: `OPTS="-F 32" tools/sim/run_standard.sh /tmp/std` (workshop,
ground session, nine flights, table per quantity with
`tools/sim/evaluate_all.py`; `DGNSS=1` for two antennas).

Scenario `groundcal`: 15 s in flight attitude (mounting, `-W 2`), tail
lowered, turned 400 deg on the main wheel. Result: mounting pitch 10.0
deg (true 10), cockpit field 5.7 / -8.9 / 14.1 uT (6 / -9 / 14), earth
field 48.8 uT (49).

**GNSS aided attitude (`-F 32`, `vf_update_gnss_velocity`):** gravity from
the receiver velocity change minus the integral of the specific force over
0.5 s, instead of the airspeed model of the centripetal acceleration (as
the Larus AHRS). The receiver velocity is turned into the azimuth of our
attitude with the heading of the heading filter: while circling at 40 deg
bank the horizontal acceleration is 8 m/s^2, and 3 deg heading error
became 2.5 deg roll error before.

Whole airborne time after 60 s (winch after 53 s), first flight (Larus
magnetometer from the ground calibration):

| run | roll ours / Larus | pitch ours / Larus | heading ours / Larus | wind ours / Larus | vario air1s ours / Larus / mean |
|---|---|---|---|---|---|
| xc 1–2 | 0.20–0.30 / 0.85–0.90 | 0.05–0.13 / 0.55–0.57 | 0.7–1.1 / 2.9–3.5 | 0.42–0.72 / 1.7–2.1 | 0.32–0.34 / 0.35–0.36 / 0.27 |
| mixed 1–2 | 0.26–0.32 / 1.1–1.2 | 0.11–0.26 / 0.34–0.37 | 1.1–1.4 / 2.3–2.4 | 0.54–0.70 / 0.85–0.87 | 0.34–0.36 / 0.67 / 0.42 |
| turbulence 1–2 | 0.18–0.40 / 0.13–0.14 | 0.04–0.33 / 0.17–0.23 | 0.9–2.2 / 1.9–2.7 | 0.76–1.20 / 0.86–1.38 | 0.68–0.82 / 0.31–0.38 / 0.39–0.47 |
| winch 1–3 | 0.21–0.35 / 0.71–0.80 | 0.06–0.15 / 0.52–0.63 | 0.5–1.3 / 1.8–1.8 | 0.29–0.57 / 0.57–0.63 | 0.21–0.24 / 0.30–0.32 / 0.21–0.23 |

Without `-F 32` (our fusion as with FLARM-GNSS): roll 0.29–0.94, pitch
0.33–0.72, heading 0.5–5.1, wind 0.30–2.4, vario 0.26–0.45 (turbulence
0.77–0.91). With a stored Larus magnetometer calibration (second flight)
the Larus heading in turbulence is 0.1–0.5 deg, in calm air still 2–3 deg.

- Attitude, heading and wind: ours with the GNSS aided attitude is the best
  in all scenarios except roll in `turbulence2` (Larus 0.13).
- Vario: ours is best in calm air and after the winch launch; in strong
  turbulence Larus (inertial energy term, see above). The mean of both is
  best in xc and close to the best in turbulence; in mixed Larus is poor.
- 10 Hz ground velocity in the heading filter (`-F 1`) makes heading and
  wind worse in most runs: not used.
- Vertical air mass motion from the 3D triangle (`w_air`): still 0.8–2.0
  m/s in calm air with the better attitude (pitch 0.05–0.25 deg); the angle
  of attack is off by 1–2 deg mean and 2–3 deg std. Without a measured
  angle of attack it stays behind TE vario plus polar.

## Best algorithm per quantity on the device (2026-12-09)

sensord_fusion now aids our filters with the own receiver as `-F 32`
(attitude from the GNSS acceleration) and `-F 4` (heading of two antennas),
and sends attitude, heading and wind from our filters also while Larus is
in use. `fusion_replay -G` does the same by default (`-F 36`; `-F 0` for
our filters without the receiver). Standard setup (`run_standard.sh`, nine
flights each, whole airborne time after 60 s, winch after 53 s):

| | roll | pitch | heading | wind | vario air1s |
|---|---|---|---|---|---|
| Single-GNSS, ours | 0.19–0.41 | 0.04–0.33 | 0.55–2.91 | 0.31–1.47 | 0.21–0.82 |
| Single-GNSS, Larus | 0.13–1.16 | 0.17–0.63 | 1.78–3.45 | 0.57–2.10 | 0.30–0.67 |
| Dual-GNSS, ours | 0.07–0.19 | 0.03–0.09 | 0.05–0.10 | 0.24–0.59 | 0.22–0.69 |
| Dual-GNSS, Larus | 0.13–1.05 | 0.18–0.39 | 0.13–1.84 | 0.52–0.70 | 0.33–0.61 |

(Corrected 2026-12-09: the replay now feeds the heading filter the
receiver velocity once per second as the device does; before it used the
FLARM column of the log.) Ours is better for pitch in every run, for
heading and wind except Single-GNSS `turbulence` (heading turbulence1 2.91
against 2.67, wind 1.47 / 0.90 against 1.38 / 0.86), and for roll except
`turbulence` (Single-GNSS 0.19–0.41, Dual-GNSS turbulence2 0.19, against
Larus 0.13–0.14). Dual-GNSS: ours better in every run for heading and
wind. Same nine flights with FLARM-GNSS (`-L` without `-G`): heading
0.54–5.07, wind 0.30–2.41; in xc and winch within 0.08 deg / 0.07 m/s of
Single-GNSS either way (xc1 heading 1.06 against 0.73), clearly worse in
turbulence.

The vario has no method that is best everywhere (air1s, Single-GNSS):

| | xc 1–2 | mixed 1–2 | turbulence 1–2 | winch 1–3 |
|---|---|---|---|---|
| ours | 0.32–0.34 | 0.34–0.36 | 0.68–0.82 | 0.21–0.24 |
| Larus | 0.35–0.36 | 0.67 | 0.31–0.38 | 0.30–0.32 |
| mean of both | 0.27 | 0.42 | 0.39–0.47 | 0.21–0.23 |

Tried and rejected for an adaptive vario (all causal, `scratchpad`
prototypes, not in the repository):

- Three-cornered hat (error variances from the pairwise differences of
  ours, Larus and the classic vario): gives Larus almost no weight in
  turbulence, because the classic TEK vario and our pitot energy term both
  follow the horizontal gusts; their errors are correlated, which the
  method excludes. RMS over the nine runs 0.43 (ours 0.44, mean 0.34).
- Complementary split (low pass of one, high pass of the other, 2–20 s):
  better in turbulence, worse after the winch launch (0.25–0.30) and in
  mixed.
- Horizontal gust indicator (pitot TAS minus GNSS velocity minus wind, high
  passed): mixed (wind 5 m/s, circling) shows a larger value than the calm
  runs and cannot be told from turbulence; the wind error while circling
  dominates it.

Larus is worse in `mixed` while circling and in straight flight alike
(0.65–0.69); ours is worse only with strong horizontal gusts.

## Vario order and heading check (2026-12-09)

**Vario order.** Decision: the vario closest to the true climb is the
default. From the table above ours is better after the winch launch, in
mixed and in xc, Larus only in strong horizontal gusts. sensord_fusion now
sends our vario as stage 1 and the Larus navigator as stage 2 (fallback
while ours is not released); `evaluate_larus.py` "sent" uses `te_new`.

**Heading check** (`fusion/heading_check.c`, in `heading_wind.c`): wind
triangle fit with forgetting (tau 30 s) of a tested heading against the
GNSS velocity (1 Hz): v = R(-e) k R(psi) a + w, linear in (k cos e,
k sin e, wn, we). Tested: the heading of two antennas (bad > 5 deg: not
used by the filter nor by Larus) and the filter heading (bad > 8 deg: no
heading or wind sent); both also > 3 sigma for 10 s. Only observable while
circling. `fusion_replay` columns `hc_out,hc_out_deg,hc_dual,hc_dual_deg`
(state 0 unknown, 1 ok, 2 bad; negative -state-1 while not observable),
parameters `-p hc_tau=…` etc.

Standard setup (nine flights each, Single and Dual): largest offset while
observable 1.6 deg (Single winch3), 1.0 deg Dual; no false alarm; heading,
wind and vario results identical to before. The simulator has no
sideslip; in flight a sideslip while circling adds to the offset.

Faults (`simulate.py --dgnss-offset T0 DEG`, `--mag-disturb T0 T1`):

| run | fault | antennas bad after | heading / wind ours | heading / wind Larus |
|---|---|---|---|---|
| winch1 Dual | +10 deg from 120 s | 39 s | 0.51 deg / 0.28 m/s (no fault 0.08 / 0.27) | 4.35 / 1.63 (1.59 / 0.64) |
| xc1 Dual | +10 deg from 300 s | 380 s (next thermal) | 0.47 / 0.47 (0.07 / 0.35) | 8.69 / 4.92 (1.40 / 0.54) |
| mixed1 Dual | +10 deg from 200 s | not decided (run ends 20 s later at 5.7 deg) | 0.17 / 0.35 (0.10 / 0.35) | 6.59 / 3.52 (1.84 / 0.63) |
| mixed1 Single | magnetometer 200–900 s | – | filter check ok, max 0.8 deg | – |
| winch1 Single | magnetometer 120–2000 s | – | filter check ok, max 0.4 deg | – |

Our filter was protected before the check decided: its chi^2 gate (16,
sigma 1 deg) rejects antenna headings more than about 4 deg off one by
one. Offsets of about 1–4 deg pass the gate and are below the check's
limit. Larus takes the wrong antenna heading until the check decides.

**Vario selection (2026-12-09, replaces the order above).** No vario is
best everywhere, so the pilot selects it for flight tests: `vario_fusion
classic|fusion|larus`, quick menu "Vario source" (cycles). A selected vario
that is not ready sends classic, never the other one. With `raw_log` the
own receiver is logged next to it (`sensord-raw-*.gnss.csv`, the format of
`simulate.py --gnss10`), so `fusion_replay -G` replays Fusion and Larus on
real flights.

## Magnetometer: 3D calibration, earth field model, stored model (2026-12-09)

Our heading filter now (`fusion/mag3d.c`, `heading_wind.c`):
- holds the direction of the learned earth field to the earth field model
  at the position (declination, inclination, every 10 s, 2 deg);
- learns a 3D calibration (offset, gain, cross coupling: hard and soft
  iron) while circling both ways, with a second instance of the Larus
  calibrator against the earth field the filter expects (`-3 0` switches
  it off, config `mag_3d`);
- keeps cockpit field, field strength, heading offset and the 3D
  calibration in the `.cal` file (`magflight`, `mag3d`; every 5 min and
  after a new 3D calibration) and starts from them in the next flight.

`simulate.py --soft-iron F` scales the soft iron of the cockpit (default 1:
gains 1.03 / 0.97, cross coupling up to 0.02).

Standard setup (Single-GNSS, six sides, ground mounting, magnetometer
ground calibration, `run_standard.sh`, 9 flights), heading / wind RMS:

| run | mean heading deg | mean wind m/s |
|---|---|---|
| 3D off, no earth model (`-3 0 -p sig_earth_dir=1000`) | 1.211 | 0.663 |
| 3D off, earth model | 1.170 | 0.644 |
| 3D on, earth model (default) | 1.171 | 0.644 |
| exact 3D calibration from the start (truth) | 1.146 | 0.638 |
| start from what mixed1 stored (instead of the ground calibration) | 1.273 | 0.754 |
| no ground calibration | 1.856 | 0.960 |
| no ground calibration, start from what mixed1 stored | 1.142 | 0.656 |

The turbulence runs vary by a factor 3 with small changes of the start
(0.4 to 3.7 deg); without them the stored start against the ground
calibration is 1.05 against 0.98 deg. Learned 3D gains 0.97-0.98 / 1.03 /
1.00 (truth: inverse of the soft iron). At 3 % soft iron the magnetometer
heading is limited by the attitude (at 66 deg inclination 1 deg of pitch
error turns it by up to 2.2 deg), not by the soft iron.

Soft iron 12 % (`--soft-iron 4`): the ground calibration fails (field too
uneven), the filter learns in flight. Heading / wind RMS:

| run | 3D off | 3D on |
|---|---|---|
| Single-GNSS xc1, xc2, mixed1, mixed2, winch1, winch2 | 0.990 deg / 0.49 m/s | 0.888 deg / 0.45 m/s |
| of them mixed1, mixed2 (circles both ways early) | 1.07, 1.03 deg | 0.84, 0.70 deg |
| FLARM-GNSS, same flights | 1.130 deg / 0.547 m/s | 1.065 deg / 0.527 m/s |

The winch flights circle one way only: no 3D calibration. Regression
without position (`fusion_replay` without `-P`, no `.cal`): xc1 heading
0.89 deg wind 0.44 m/s (with `-3 0` as before: 1.04 / 0.51), xc2 1.45 /
0.66 (1.41 / 0.64); mixed air1s unchanged 0.708 / 0.594.
