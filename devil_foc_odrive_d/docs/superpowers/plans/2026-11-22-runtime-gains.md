# Runtime gains implementation plan

**Goal:** Apply one selected PID/LADRC/SMC loop's gain triple during supported operation without clearing controller state.

**Architecture:** A separate versioned SET/GET interface publishes a validated bounded request to one global pending slot. The ADC control boundary commits only three gain fields and publishes a receipt. Existing configuration and algorithm changes remain stopped-only.

**Tech stack:** C99, STM32F405, GCC offline fixtures, ARMCC5 CDC/WinUSB builds.

**Contract:** `Board/Inc/motor_runtime_gains.h`, SET 0x1D/28, GET 0x1E/10, STATUS 0x91/56, FW 1.8.0, capability bit 11. No device access or flashing is authorized in this implementation task.

- [x] Write failing portable tests for atomic gain mutation, state retention, active-loop gating and finite/period bounds; implement the narrow core API in foc.h/foc.c.
- [x] Write failing real-board tests for queued/apply/readback, revisions, duplicates, STOP/fault/staleness and command/configuration exclusion; implement bounded pending state in motor_board.c.
- [x] Write failing wire fixtures, implement fieldwise serialization and exact-length handlers in motor_protocol.c; retain legacy layouts.
- [x] Run portable, board one/two-axis, app, persistence, transport, feedback and tuning regressions. Rebuild CDC and WinUSB without download.
- [x] Document exact semantics, verification evidence and remaining real-hardware limitations. Return changes without commits.

Core tests must compare the complete motor object after changing only the intended fields, then check outer-loop phase and held output across the next normal step. Board tests drive the real ADC callback and mock only hardware. Wire tests use hand-derived byte fixtures. A queued write is never reported as applied, and all rejected/cancelled operations preserve gains and revision.

## Verification, 2026-11-22

GCC 13.2 and ARMCC5.06u7. Baselines are preserved in `FOC/.live_tuning_baseline_20261122`; MDK-ARM/build and the three updated user/API docs were additionally copied before modification. No commit, device enumeration/opening, flash/download or live test was performed.

- `../foc_lib/tests/run_host_tests.ps1`: exit 0. 17 core suites, including runtime gain checks for 9 algorithm/loop pairs, 57 outer-divider phases and 9 modest (2%) gain changes under an independent R-L/mechanical load fixture. Existing 27 algorithm combinations, 9 impedance suites/3 ideal mechanical load cases, observer/sensorless tests and 128 sensorless plant scenarios remain passing. Full output: `build/runtime_gains_core_tests.log`.
- `tests/run_tests.ps1`: exit 0, device/application/CDC and real-board one/two-axis suites. Runtime tests cover queued versus applied, changed/no-op revisions, duplicate/content conflict, STOP/fault/stale/revision cancellation, protected configuration/command exclusion and a RUNNING speed-loop update preserving held Iq/divider phase.
- `tests/run_store_tests.ps1`, `tests/run_transport_tests.ps1`, `tests/run_feedback_protocol_tests.ps1`, `tests/run_tuning_tests.ps1`, `tests/run_pwm_feedback_tests.ps1`: all exit 0. Includes flash power-cut boundaries, WinUSB descriptors/router, feedback codecs and protocol one/two-axis fixtures.
- `tools/build_keil.ps1 -Transport CDC`: complete rebuild 0 errors/0 warnings; Code 94976, RO 4168, RW 632, ZI 111852; last HEX address 0x080184C7.
- `tools/build_keil.ps1 -Transport WinUSB`: complete rebuild 0 errors/0 warnings; Code 94144, RO 4160, RW 764, ZI 107832; last HEX address 0x08018113.
- Both build scripts validated the application load range remains below the parameter sectors at 0x080C0000. Logs are `build/keil_build.log` and `build/keil_build_winusb.log`.

The core API makes no hardware writes when applying gains; it only changes the selected config triple. It preserves state but does not make arbitrary gain changes bumpless. Offline numerical/plant checks do not prove actual motor stability, USB throughput, interrupt execution time or PWM timing margin. Pure sensorless live tuning remains deliberately unavailable. Wire details are in `../specs/2026-11-22-runtime-gains-wire.md`.

## Subsequent explicitly authorized stopped hardware validation

After the offline implementation above, the user explicitly approved CDC 1.8.0 flashing and stopped-only handshake, telemetry and gain read/write validation. SEGGER J-Link 7.96 programmed and verified the CDC HEX on the STM32F405RG. SHA256: `8206E57C5164FECD05F9F05C21A22C21E599CFFF935E03C9BF51683D32F4E53E`. The full 256 KiB parameter area at 0x080C0000 was backed up before/after and is byte-identical; it was already entirely erased. Thus unsaved RAM alignment/current-calibration state cleared on reset; no calibration or automatic restoration was performed.

The actual existing PID algorithm on each of the three loops passed no-op, +1% Kp, and exact restoration with matched APPLIED receipts and legacy parameter readback (9 SETs, RAM revision 1 to 7). One additional no-op through the actual host tuning panel passed request/readback/draft-clearing confirmation, keeping revision 7. State remained STOPPED, faults zero, command_count zero, duties/voltage outputs/target Iq zero. No motor action/target, algorithm switch or Flash save commands were sent. Saved revision/generation stayed zero.

The real GUI received 1609 samples at 200 Hz and 8020 at 1 kHz over approximately 8 seconds per phase, with zero host/device drop deltas or CRC errors. This is short stopped CDC coverage, not a powered stability, long-duration reliability or WinUSB hardware result. Full evidence and parameter differences are in `devil_foc_tool/LIVE_DEBUG_VERIFICATION_20261122.md` and its `live_debug_20261122/` evidence folder.
