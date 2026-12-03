# Offline LADRC/SMC debugging and tuning

**Goal:** Investigate the user-reported default LADRC current-loop runaway without hardware, use the 2026-11-22 PID evidence to constrain offline tests, and provide reproducible candidate settings for later hardware acceptance.

**Scope and authorization:** The user requests debugging/tuning of the existing algorithms and confirms the failed run used b0=100, wc=1000, wo=5000. This is a continuation of the authorized loop/algorithm work. No device enumeration, connection, motor operation, download or Flash save is allowed in this session. Preserve all dirty work and the known working PID behavior.

**Architecture:** Keep the existing control laws unless a reproducible implementation defect warrants a change. Use the production C controller/core with independent electrical/mechanical plants. Distinguish measured constraints from model assumptions. Retain unsuccessful candidates and PID-incompatible models in results. Default changes concern inactive LADRC/SMC parameters only; existing saved configurations must not be silently rewritten.

**Evidence:** `devil_foc_tool/live_modes_20261122/` and `LOOP_MODES_DEBUG_20261122.md`. Measurements support 20 kHz, about12V, 0.080586A/count, correlated B/C noise, current alpha.2 and PID .6/25, .4/2, position10. They do not uniquely identify R/L/Kt/J or the20kHz noise spectrum.

## Tasks

- [x] Audit current LADRC/SMC implementation, parameter paths and existing tests.
- [x] Reproduce old default instability in a documented low-L counterexample where the recorded PID remains stable.
- [x] Add a failing native current-loop regression, sweep bounded uncertainty/noise/delay cases, select conservative defaults/candidates, and correct misleading units/comments.
- [x] Add an independent full-FOC model using production transforms, protection and PWM; evaluate speed/position candidates and all27 algorithm combinations, separating stability from tracking performance.
- [x] Fix host b0 parameter-range mismatch and explain that switching algorithms does not convert gains; test actual parsing/UI behavior.
- [x] Generate reproducible measured-evidence summary and candidate-only profile artifacts; do not include algorithm selection, calibration, protection or automatic starts in those artifacts.
- [x] Review changes and run required core/board/host checks; compile CDC and WinUSB without hardware access.
- [x] Report measured facts, selected candidate domains, rejected models, residual SMC error and future hardware acceptance steps.
- [x] Audit the additional small-position residual report with production foc_step: 30 target/update/reset cases, same results before/after the Ki=0 saturation fix; document RAM/default-gain persistence as a hypothesis, not an established cause.
- [x] Complete the separate true-static-friction position diagnostic and document remaining physical uncertainty: 144 cases using production outer loops and an explicitly idealized current actuator; defaults can show breakaway delay/stick-slip without integral clipping, but actual hardware cause remains unconfirmed.

## Ownership

- Current algorithm agent: `foc_lib/src/foc.c` current defaults only, `src/foc_ctrl.c`/`include/foc_ctrl.h` comments, new current robustness test/runner.
- Full-model agent: new independent plant and scripts, no existing production C edits.
- Host agent: `protocol_spec.py`, existing algorithm/gain hint text and focused host tests.
- Parent: orchestration, evidence/profile/report artifacts, versioning, integration, validation and build results. No commits or resets.

## Acceptance limits

A model reproducing failure is not an identified physical motor. Reference PID compatibility and command scales are cross-checks, not proof of plant identity. An algorithm with bounded output but large residual error fails a precision-tracking criterion even if it passes a stability screen. SMC uses a static boundary-layer law and has no integral disturbance rejection. Do not claim universal stability, zero chattering, protection timing, real motor current limits or hardware commissioning from these tests.

## Completed evidence

The final host report is `devil_foc_tool/OFFLINE_ALGORITHMS_20261123.md`. It links seven gain-only profiles, the 1728-case current bank, the final v3 full-FOC bank (212 selection, 756 matrix and 144 electrical cases), build logs, source/artifact hashes and later hardware acceptance steps. Firmware 1.9.1 has been built for CDC and WinUSB, not flashed. Full host/core/board/store regressions passed; failed controller-model scenarios remain explicitly recorded and are not described as passing regression requirements.
