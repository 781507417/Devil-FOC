# Current haptics and live loop debugging implementation plan

**Goal:** Implement the approved current-based hold/position/damping controls and diagnose the reported noisy current feedback and weak outer-loop behavior.

**Architecture:** Add an explicitly versioned current-impedance path alongside the existing Nm path; connect it to the dockable tuning interface. Use separate audited live probes to establish physical behavior before selecting gains or sampling changes.

**Tech stack:** STM32F405 C99/ARMCC, Python/PyQt5, existing binary CDC transport and offline real-core/board fixtures.

**Spec:** `../specs/2026-11-22-current-haptics-design.md`.

Constraints: preserve dirty work and backup changed files; no commits/resets; physical port/J-Link exclusively owned by parent; agents use offline tests only; no invented Kt, changed protection thresholds, auto target replay or Flash writes. Current control algorithm choices retain existing meanings.

## Firmware task

Files: foc_lib/include/foc.h, src/foc.c, current haptics tests; Board current-haptics interface and motor_board.c; App motor_protocol.h/.c; related protocol/board fixtures.

- [x] Back up touched 1.8 sources/tests before edits.
- [x] Add failing core tests for Kt=0, restoring sign, damping dissipativity, limits, wrap, invalid targets, target clearing and controller-state continuity.
- [x] Implement mode5 and distinct current-unit fields without changing old Nm semantics.
- [x] Add failing board/wire tests for exact 41/5/60-byte layouts, version/capability, duplicates, wrong boot/revision, exclusion, STOP/fault, and old/new target mutual clearing.
- [x] Implement SET/GET and readback; keep targets runtime-only and Flash schema unchanged.
- [x] Run core/board/protocol/persistence/transport regressions; build CDC and WinUSB with 0 errors. Parent performs hardware download after review.

## Host task

Files: new current_impedance_codec.py/client.py and tests; protocol_spec.py/protocol.py/command_tracker.py/serial_link.py; live_tuning_panel.py, control_tab.py, main.py and tests.

- [x] Add failing independent binary fixtures and client lifecycle tests (version gate, exact f32 reconciliation, timeout GET only, disconnect invalidation, stale drafts and central locks).
- [x] Implement the agreed wire contract, sharing only well-defined existing behavior without changing legacy units.
- [x] Add failing panel tests for captured anchor preservation, zero restoring torque in damping mode, current-unit labels, mode/target START guard, independent drafts and no writes while editing.
- [x] Integrate explicit hold/damping and compliant-position controls beside waveform; preserve scalar velocity/current and constant-torque behavior.
- [x] Verify compact/floating layout offscreen and append new tests to explicit offline whitelist.

## Live evidence and noise task (parent)

- [x] Read board1.8 status/49 parameters; backup `live_modes_20261122/readonly_165225.json`. Actual current PI=.6/25, speed PI=.02/.2, position P=5, Kt=0, limits2A/100rad/s, calibrated/aligned, no faults.
- [x] Measure stopped raw B/C ADC and sample_count cadence; do not use stale stopped dq telemetry as fresh current evidence.
- [x] Record bounded PWM-on zero/low-current cases with fault/speed/current aborts and STOP cleanup.
- [x] Identify current noise source before changing filter/gains/hardware scale; compare actual noise and tracking metrics.
- [x] Check signed current response, bounded speed tracking and short position steps; adjust only justified RAM settings, record originals and final values.
- [x] Review/build updated firmware; validate version, params and new commands while stopped, then bounded hold/damping/position cases.
- [x] Write validation report with real before/after evidence, unsupported cases and required user hand-feel checks; finish with board stopped and serial released.

## Final evidence

Host: `devil_foc_tool/LOOP_MODES_DEBUG_20261122.md`.
The explicit offline whitelist passed 46 scripts (427 unittest cases and 30 custom PASS checks).
Physical GUI validation confirmed fresh capture, no sends from draft edits, SET without START, explicit START in mode5, and STOP with cleared target/zero output.
Final RAM profile: current PI .6/25, speed PI .4/2, position P10, current/speed filter alpha .2/.2, Iq limit1A, speed limit5rad/s, Kt0.
Config revision14, saved_revision0/generation0; no Flash save. Final state STOPPED/faults0, serial closed.
Measured noise reduction concerns filtered feedback; raw current resolution, speed ripple, hand feel and IRQ-latency limitations remain explicitly documented.
