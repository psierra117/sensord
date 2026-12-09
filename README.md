[![Codacy Badge](https://app.codacy.com/project/badge/Grade/287d1bdc451443e08c8f28a054050d46)](https://www.codacy.com/gh/Openvario/sensord?utm_source=github.com&amp;utm_medium=referral&amp;utm_content=Openvario/sensord&amp;utm_campaign=Badge_Grade)

# sensord
Daemon to poll air data from Openvario sensorboard

## sensord_fusion

`sensord_fusion` is an upgrade for the OpenVario on hardware that is already
there in the OpenVario sensorboard and in common setups (e.g. SteFly
OpenVario with FLARM): it uses the MPU-9150 IMU of the sensorboard and the
FLARM GPS for an inertial vario, attitude, heading and wind (Larus
compatible NMEA output for XCSoar); an own GNSS receiver on USB is optional,
see [docs/sensord_fusion.md](docs/sensord_fusion.md) (German). Data paths,
algorithms and the origin of each method:
[docs/sensord_fusion_technik.md](docs/sensord_fusion_technik.md) (German).

`make` builds the classic `sensord` and `sensord_fusion` side by side. The C
sources in the top directory are the classic sensord, unchanged by
sensord_fusion; its own sources are in `fusion/`, the OpenVario integration
(start script, switch, calibration scripts, XCSoar system tools) in
`openvario/`. On the OpenVario (meta-openvario recipe
`sensord-fusion_0.1.0.bb`) `make install-openvario` installs both; the
line `sensord_variant classic|fusion` in `sensord.conf` selects which one
`sensord.service` runs (default: classic).

## License

GPL-3.0-or-later, see the file headers and [AUTHORS](AUTHORS).

Third party code:

- **Larus flight sensor firmware**
  ([larus-breeze/sw_algorithms_lib](https://github.com/larus-breeze/sw_algorithms_lib),
  Copyright 2021-2026 Dr. Klaus Schaefer, GPL-3.0-or-later): the six position
  accelerometer calibration and the mounting trim (`fusion/imu_cal.c`, from
  `organizer.cpp`/`organizer.h`) and the circling state of the AHRS
  (`fusion/vario_fusion.c`, from `AHRS.cpp` and `NAV_tuning_parameters.h`), ported
  to C and adapted. The folder `larus/` holds the Larus navigator for the
  Single- and Dual-GNSS (own GNSS receiver on USB), unchanged (see `larus/README.md`),
  with matrix functions of ARM CMSIS-DSP (Copyright ARM Limited,
  Apache-2.0, `larus/ARM_math/LICENSE-Apache-2.0`).
  sensord_fusion is not a Larus product and not affiliated
  with the larus-breeze project; the name is used to describe the
  compatibility of the NMEA output (`$PLARA`, `$PLARW`, see
  [doc_larus](https://github.com/larus-breeze/doc_larus), CC-BY-SA-4.0).
