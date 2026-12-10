# Larus navigator (Single- and Dual-GNSS of sensord_fusion)

The files in this folder are taken **unchanged** from the Larus flight sensor
algorithm library:

- Source: https://github.com/larus-breeze/sw_algorithms_lib
- Commit: `ff3db4280a8b8c49086288305b4c425f73321180` (2026-11-23)
- Copyright 2021-2026 Dr. Klaus Schaefer and the Larus contributors
- License: GPL-3.0-or-later (`LICENSE`)

| Folder here | In sw_algorithms_lib |
|---|---|
| `NAV_Algorithms/` | `NAV_Algorithms/` (navigator, AHRS, variometer, wind, atmosphere, 3D compass calibration, earth field model, Kalman filters) |
| `Generic_Algorithms/` | `Generic_Algorithms/` (vectors, matrices, quaternions, filters) |
| `Persistent_Data/` | `Persistent_Data/` (parameter IDs, EEPROM file system) |
| `Output_Formatter/` | `Output_Formatter/signal_flight_event.h` |
| `stubs/` | `tests/stubs/` (the library's own build environment outside the sensor firmware) |
| `ARM_math/` | `ARM_math/`: matrix functions of ARM CMSIS-DSP, Copyright 2010-2021 ARM Limited, **Apache-2.0** (`ARM_math/LICENSE-Apache-2.0`) |

Only the files needed by the navigator are here (found with the compiler's
dependency list). To update: copy the same files from a newer commit, build,
and compare with `tools/sim/evaluate_larus.py` (see `tools/sim/README.md`).

What the Larus firmware does around the library (`organizer_t`, the
magnetometer calculation task, the flash file system and the
configuration) is done by `fusion/larus_nav.cpp` of sensord. The
differences to the firmware are listed there and in
`docs/sensord_fusion_technik.md` (section 11).

sensord_fusion is not a Larus product and is not affiliated with the
larus-breeze project.
