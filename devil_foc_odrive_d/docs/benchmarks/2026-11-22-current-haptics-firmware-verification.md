# FW 1.9 current-impedance offline verification

Date: 2026-11-22. This record covers firmware/core implementation and offline verification only. No physical device enumeration, serial connection, J-Link operation, firmware download or live motor test was performed by the implementation agents. Live validation belongs to the parent task.

Original sources/tests/docs and prior transport build outputs were preserved under `FOC/.current_haptics_baseline_20261122/`, with `firmware/` and `foc_lib/` subdirectories. No commits, resets or Flash configuration saves were performed.

## Result

FW 1.9.0 advertises capability bit 12 and mode 5. Current-unit SET/GET/STATUS are 0x1F/0x20/0x92 with 41/5/60-byte payloads. Kt=0 is accepted; old Nm fields and commands retain their semantics. New and old impedance validity are mutually exclusive. Targets remain runtime-only; exact encoded Flash configuration bytes are unchanged by applying a current-impedance target.

The current law, limits, validity, clearing, state continuity and wire lifecycle match [the frozen contract](../superpowers/specs/2026-11-22-current-haptics-wire.md). An independent read-only review of the board and wire additions found no actionable issue; the parent retains final integration/hardware review.

## Test evidence

Before implementation, a literal GET 0x20 test failed because response 0x92 was absent, and the real board capability test failed because bit 12 was absent. The core missing-target test also failed against the prior implementation, which interpreted the unknown mode's scalar target as current rather than requiring a complete mode-5 target.

All following commands completed successfully:

| Command | Coverage |
|---|---|
| `../foc_lib/tests/run_host_tests.ps1` | 17 base suites, 9 legacy Nm impedance suites, 10 new current-impedance suites, observer/sensorless and complete PMSM scenario regressions |
| `tests/run_tests.ps1` | AS5047/DRV8301, actual application parser/serialization, CDC interface, real board source with both 1 and 2 axes |
| `tests/run_feedback_protocol_tests.ps1` | Canonical feedback codec/adapter and application/wire fixtures with both axis counts |
| `tests/run_store_tests.ps1` | Journal append and sector erase/program interruption boundaries, Flash address/lock/error/RNG regressions |
| `tests/run_transport_tests.ps1` | Transport ownership/fairness/reset handling, WinUSB class and CDC/WinUSB routing |
| `tests/run_pwm_feedback_tests.ps1` | Sampling/switching windows, edge guards, warmup, missing samples/writes, wrap and bus segments |
| `tests/run_tuning_tests.ps1` | Existing tuning engine regression |

Core regression log: `../foc_lib/.build/current_haptics_core_regression.log`.

The new core tests cover independent current-law terms with unknown Kt; restoring signs; damping dissipativity and zero static restoration; shortest-angle wrap; current limits; symmetric velocity envelope; each invalid/nonfinite field; no partial mutation on rejection; all 27 loop-algorithm selections; current-controller continuity; inactive outer gain loops; mode 4/5 mutual clearing; STOP/fault/calibration/alignment/configuration clearing; missing-target fault; and two ideal-actuator energy decay scenarios.

New wire tests use independent literal byte fixtures for all target/runtime fields, both axis indices, inactive/invalid snapshots, malformed lengths, nonfinite values, NAK propagation, session/motor rejection, legacy scalar mode-5 rejection and text status naming. Real board tests cover Kt=0 acceptance, revision/request conflicts, exact field-bit duplicate identity including signed zero, no rearming after STOP or mode changes, old/new snapshot separation, no implicit start, command counters, job/feedback/maintenance/identification/mailbox/gain exclusions, running freshness, immediate shared-fault clearing, active-current-gain changes and unchanged encoded Flash payload.

## ARMCC 5 builds

Both clean rebuilds used ARMCC V5.06 update 7 (build 960), with **0 errors and 0 warnings**. Both HEX load ranges remain below reserved parameter Flash beginning at 0x080C0000.

| Transport | Code | RO | RW | ZI | Last HEX load address |
|---|---:|---:|---:|---:|---|
| CDC | 96,860 | 4,184 | 632 | 111,912 | 0x08018BE7 |
| WinUSB | 96,028 | 4,176 | 768 | 107,884 | 0x08018883 |

Build commands: `tools/build_keil.ps1 -Transport CDC` and `tools/build_keil.ps1 -Transport WinUSB`. Logs: `build/keil_build.log`, `build/keil_build_winusb.log`.

| Artifact | SHA-256 |
|---|---|
| `MDK-ARM/devil_foc_odrive/devil_foc_odrive.hex` | `509EEDC7DD5DB619E19D80E2C37821BE9F2B4A120D3E6DE4DBB2868BDB37F375` |
| `MDK-ARM/devil_foc_odrive/devil_foc_odrive.axf` | `1AD12A72ABEAB270BF170D81AF7808A528672F96301B49502921C294F8BBF9D3` |
| `MDK-ARM/devil_foc_odrive_winusb/devil_foc_odrive_winusb.hex` | `EDFF37C56DB3E58D5346F2D1A3D98826E5F193B7F3AD71AE5029A6BC8F4751CB` |
| `MDK-ARM/devil_foc_odrive_winusb/devil_foc_odrive_winusb.axf` | `1327D2839065419D524EE14A833F5FAD122EE57C02DCCBE311962E44B347644D` |

## Limits of this evidence

The energy models use ideal actuation/feedback; they do not establish actual current-loop bandwidth, encoder service cadence, velocity-estimate phase delay, quantization/noise, ISR execution margin, hardware polarity, hand feel or motor stability. Existing physical current scaling, protection thresholds, ADC timing and filtering were not changed by this feature. Capture remains an explicit host-provided position; this firmware adds no device-side capture operation. Parent hardware testing must verify bounded current-hold/damping behavior and the separate speed/position concerns.
