# Sensorless Control Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development. Steps use checkboxes for tracking.

**Goal:** Add the approved complete medium/high-speed sensorless current/speed control, matching configuration, diagnostics, host UI/CLI and persistence.

**Architecture:** Pure observer and startup modules feed the existing portable FOC. The board owns actual PWM voltage history, atomic configuration, safety and Flash migration. Explicit binary contracts connect GUI/CLI without changing legacy packet layouts.

**Tech Stack:** C99, STM32F405/ARMCC5, GCC offline models, Python/PyQt/pyqtgraph.

**Spec:** ../specs/2026-11-19-sensorless-design.md (explicitly approved by user).

## Global Constraints

- Preserve the current working tree and earlier 1.4 changes. No reset, automatic commit, serial connection or hardware programming.
- Default remains encoder control; unconfigured Rs/Ls/flux cannot enable observation or sensorless actuation.
- Scope excludes HFI, absolute sensorless position, zero-speed hold, flying start, weak-field/MTPA and automatic model identification.
- Old INFO5/STATUS88/DIAG47/CAPS20/JOB28/CONFIG24/RESULT layouts remain stable; new RX<=16, TX<=128.
- Flash record envelope remains schema1; logical payload v2 accepts/migrates v1 in RAM. Explicit SAVE only; dual-axis payload800<=960.
- Use actual clipped/quantized CCR history and valid sample timing, not requested Vd/Vq. Abort late PWM writes rather than guessing.
- Host edits occur in `.sensorless_host_stage`; destination SHA256 checks and backups precede copying to the named host directory.
- Fresh offline evidence, independent review and real Keil build are required before completion.

## Task 1: Portable observer, startup and FOC

Owned files: `../foc_lib/include/foc_observer.h`, `src/foc_observer.c`, `include/foc_sensorless.h`, `src/foc_sensorless.c`, existing `include/foc.h`, `src/foc.c`, library tests and runner.

Interfaces: nested `foc_feedback_config_t` stores source/observer plus the spec's 30 ordered values. `foc_config_t.feedback` owns it. Expose typed `foc_start_sensorless` and a feed-before-step API for corresponding applied alpha/beta voltage with fresh/valid/warmup metadata. Publish the exact header/API to root before downstream edits; keep legacy `foc_sample_t` calling conventions compatible.

- [x] Write and run failing tests for missing observer model validation and independent synthetic-angle estimation; use finite failures rather than Windows assert dialogs.
- [x] Implement both observers, signed PLL, independent current prediction residual and direction capture, with precomputed discrete constants and bounded states.
- [x] Write startup lifecycle regressions, implement calibration/ALIGN/I-f/QUALIFY/BLEND/CLOSED transitions, continuous gates, bounded currents/angles and hard/soft fault shutdown.
- [x] Integrate source selection in FOC; old START rejects sensorless, current/speed boundaries and encoder absence follow spec. Encoder shadow does not feed truth into the observer.
- [x] Add independent alpha-beta PMSM plant with smaller integration timestep. Assert nominal RMS/P95/speed metrics, both directions/loads, mismatches/noise/stall/phase errors and controller combinations; retain metrics artifact.
- [x] Run all library tests and request separate review.

Test requirements include this behavior, expressed against the final published API:

```c
/* Start needs a complete model; failed requests never enable a bridge. */
assert(!foc_start_sensorless(&motor, FOC_MODE_SPEED, 20.0f, 1, true));
assert(!motor.output_enabled);
/* Test plant alone holds true rotor angle; observer only sees v/i. */
/* At nominal lock: RMS(angle_error)<=.10, P95<=.20, speed_RMS<=5%. */
```

## Task 2: Wire contract and protocol

Owned files: new `Board/Inc/motor_feedback.h`, spec `2026-11-19-sensorless-wire.md`, existing `App/Inc/motor_protocol.h`, `App/Src/motor_protocol.c`, `tests/test_app.c`.

Produces: board API declarations for status, BEGIN/FIELD/FINISH/QUERY/READ and START; fixed receipt/config/status value structs, no ABI serialization. Root implements the functions. Publish the exact wire layout before host work starts.

- [x] Freeze numeric IDs, field types, response offsets, valid flags, failure codes and CRC canonical encoding from approved spec.
- [x] Write failing golden C tests for commands13..19 and responses8C..8E, malformed/oversized input and boot/revision/transaction failures.
- [x] Implement dispatch, fieldwise encoding and 1.5 version; add eight telemetry channels without changing old offsets.
- [x] Keep response routing separate from existing long-job enums and prove old packet lengths unchanged.
- [x] Run app/protocol tests and report exact covering command/output.

```c
/* Examples of invariants in golden fixtures. */
assert(MOTOR_PROTO_MAX_RX_PAYLOAD == 16U);
/* A BEGIN payload has boot4+txn4+revision4+axis1+schema1 == 14. */
/* All26 telemetry channels yield 11+26*4 == 115 bytes. */
```

## Task 3: Board timing, configuration and persistence

Root-owned files: `Board/Src/motor_board.c`, new `Board/Inc/motor_pwm_feedback.h` / `Src/motor_pwm_feedback.c`, board mocks/tests/runners, Keil project, stack sizes as measured, board API comments where changed.

Consumes Task1 typed config/voltage APIs and Task2 board declarations. Voltage history module uses final three CCR values, sample epoch, timer direction/count and output gate state. It rejects invalid timing; no extra UEV ISR.

- [x] Write failing pure timing tests for dual-half pulse area, two ADC ranks, clipping/rounding, late writes, first-enable history and gate-off invalidity; implement narrow helper.
- [x] Add board runtime guards at PWM write boundaries and feed aligned voltage history before the FOC step. Skip encoder polling only in pure sensorless; retain all shared ADC/driver faults.
- [x] Implement one bounded typed staging transaction with session/revision/CRC guards, expiry/STOP abort and atomic stopped apply; test failed apply leaves RAM unchanged.
- [x] Extend canonical payload to800 dual-axis, retain record schema1 and v1 normalization. Test old/new chronology, dirty semantics, save/load/defaults and interruption fallback.
- [x] Implement explicit sensorless start/diagnostic snapshot and enforce exclusivity with existing jobs/parameters/targets.
- [x] Run single+dual actual board-source tests, existing store/tuning/device suites; inspect ARMCC callgraph and stack requirements.

```c
/* Pulse-area acceptance uses independent edge integration as oracle. */
expected_duty = (ccr_old + ccr_new) / (2.0f * arr);
/* No CCR may straddle BOTTOM; late commit must request outputs off. */
/* Old record normalization must set source ENCODER and model Rs=Ls=flux=0. */
```

## Task 4: Host configuration, runtime, waveform and CLI

Owned only in new staging: protocol tables/codecs/tracker, new `sensorless_client.py` and `sensorless_tab.py`, main/control/parameter/scope integration, CLI/demo, focused offline tests/preview/docs. Existing staging for autotune remains untouched.

Consumes frozen Task2 wire and spec config field order. Prefer separate state clients, explicit response type routing, no generic high-response-code path through JobClient.

- [x] Snapshot real host source and SHA256 baseline; exclude conda/cache/backups/live artifacts from staging.
- [x] Add failing packet, transaction, loss/reboot and NaN-gap tests; implement strict codecs/CRC and staged commit client. Never resend START or COMMIT automatically.
- [x] Add capability-aware sensorless tab and status/phase/error controls; configure entire candidate, keep STOP/read available. Confirm applied revision after uncertain outcomes.
- [x] Add waveform channels/presets and missing-data statistics, shadow-reference display; extend demo without opening serial devices.
- [x] CLI shares typed codec/transaction logic and explicit startup direction/calibration flags.
- [x] Run explicit offline scripts in separate processes and inspect deterministic GUI screenshots. Return changed-file list for controlled deployment.

```python
# Lost commit acceptance must trigger QUERY, not a second COMMIT.
assert sent_commands.count(CMD_FEEDBACK_CFG_FINISH) == 1
# Old boot status cannot unlock or claim a new session is running.
# NaN in newly unavailable telemetry channels is a gap, never a zero sample.
```

## Task 5: Review, verification and delivery

- [x] Independently review portable math/models and board PWM/safety/config paths; reproduce and fix mandatory findings with scoped regression tests.
- [x] Rerun all affected existing/new firmware and host suites; real Keil rebuild, Flash range and memory/stack inspection.
- [x] Deploy only verified host changes after destination hash check and backup; verify destination hashes and installed offline suite.
- [x] Update README/current-state/interface/API comments and simulation evidence; clearly distinguish hardware-only follow-up.
- [x] Record final results below; user receives finished code, entry points and test limits.

## Execution ledger

User approval: “按推荐设计直接实现” after written spec review on 2026-11-19. No additional design permission is needed for routine implementation choices.

Ruling: Preserve and extend this dirty working directory, as explicitly stated in the approved design; a clean worktree would omit the existing uncommitted firmware on which this task depends. No commits/reset. Host changes are isolated in a fresh staging directory.

Ruling: Execute independent tasks in parallel with disjoint file ownership. Root owns board/build integration; portable and wire headers are published first to make dependencies concrete. The spec remains authoritative if tests reveal a plan detail needs correction.

Preflight interface table:

| Pair/task | Contract/check | Outcome |
|---|---|---|
| 1 ↔ 3 | feedback config, start API, voltage input, runtime status | Freeze header before board changes; root does not edit portable files concurrently |
| 2 ↔ 3 | motor_feedback.h board API | Protocol agent declares; root implements |
| 2 ↔ 4 | wire offsets/field CRC/lengths | Freeze wire before host edits |
| 3 ↔ 4 | schema2/old normalization/transaction semantics | Both consume same canonical128-byte block |
| 1 | pure estimator independent of true plant angle | Tests use independent alpha-beta plant |
| 2 | explicit encoding, unchanged legacy frames | Golden tests cover new and old |
| 3 | two-half actual CCR area plus write deadline | Pure timing oracle plus actual board-source tests |
| 4 | no actuation retry, coherent config pages | Fake transport and GUI state tests |
| 5 | claims grounded in final executed checks | No hardware claims from mocks |

### Final execution evidence — 2026-11-19

Implementation and independent reviews completed in this workspace. No serial port, hardware programming, reset, automatic commit or worktree replacement occurred.

Fresh root verification commands used absolute script paths under the firmware/library directories and `-Compiler D:/mingw-w64-gcc-13.2-stable-r40/bin/gcc.exe`:

| Runner | Result |
|---|---|
| `../foc_lib/tests/run_host_tests.ps1` | Exit 0: original 15 suites, 27 algorithm triples, focused sensorless regressions, 128 coupled independent PMSM plant cases |
| `tests/run_tests.ps1` | Exit 0: devices, app/legacy/new protocol, CDC, actual board source single/dual axis |
| `tests/run_feedback_protocol_tests.ps1` | Exit 0: canonical codec/CRC, explicit adapter and both axis-count app builds |
| `tests/run_pwm_feedback_tests.ps1` | Exit 0: independent switching-edge voltage area for both ranks, warmup, missed epochs/writes, cycle wrap, per-half bus and clipping metadata |
| `tests/run_tuning_tests.ps1` | Exit 0 |
| `tests/run_store_tests.ps1` | Exit 0: 10 append and 32778 erase/program power-cut boundaries, backend/RNG tests |
| `tools/build_keil.ps1` | Exit 0: ARMCC5.06u7, 0 errors/0 warnings; Code87252 RO4108 RW548 ZI107780; highest HEX address0x08016703 <0x080C0000 |
| Host `run_offline_tests.py` in staging, then installed directory | Both exit0, 20/20 named scripts; 159 unittest +18 protocol/spec +12 ordered loopback =189 checks |

Core evidence: `../foc_lib/SENSORLESS.md` and `SENSORLESS_RESULTS.txt`. The 48 nominal scenarios cover both observers/directions and 3 current +9 speed/current combinations. Worst nominal angle RMS0.04697 rad, P950.07840 rad, speed RMS3.197%; CLOSED2.850 s. The full128 include40 driven-phase STOP/hard-fault tests. Out-of-capture loaded cases explicitly time out; these are model-specific results, not hardware measurements.

Independent reviews by engines_review, host_jobs_review and board_jobs_review_fallback identified and closed:

- Current-mode BLEND dependence on unused speed gains; zero-gain regression now succeeds with current projection.
- Runtime electrical-angle step bounds, numeric-fault recovery and shadow diagnostic reasons.
- Actual board duty clipping previously omitted from quality gates; old/new half-cycle clipping now propagates through `applied.saturated`.
- CNT/DIR full-period alias, including computation before writer entry; sample snapshots plus DWT elapsed bound guard the entire ADC-to-CCR window, including mailbox-command iterations. Added reproducing real-board regression.
- Bad-CRC COMMIT lease renewal; invalid CRC/model requests no longer renew, verified at4999/5000 ms.
- Complete SHADOW model conflicting with temporary autotune speed/current limits; temporary encoder-only/default feedback is restored to the original complete feedback block on commit/abort. Full autotune regression checks restoration.
- STOP rejected behind queued SPEED/START; STOP now supersedes that mailbox entry and stops on the next ADC step.
- Host lost-BEGIN reconciliation, native-job unknown-state mutual exclusion, unconfirmed CLI STOP exit status, and ordinary START disabled on idle source2. No automatic START/COMMIT retry.

Final board reviewer reread both last fixes and found no remaining mandatory issue. Earlier stack-capacity finding based on stale3072-byte value was withdrawn after verifying the8192-byte command stack. ARMCC callgraph: CONFIG2264 B, START1360 B, FINISH1040 B, service3464 B plus unknown callback/cycle contribution; command/service/MSP each8192 B. Hardware high-water and interrupt timing remain unmeasured.

Host delivery: rechecked all69 original SHA256 baselines, then backed up originals under `devil_foc_tool/backups/sensorless_20261119_182320_193`. Copied exactly15 changed +11 new source/docs and4 evidence/preview files. Verified copied hashes, reran installed whitelist, then confirmed all26 reviewed source/doc hashes again. Deployment manifest/result remain in `.sensorless_host_stage`. Three offscreen previews were inspected: shadow, unlock, and scope gaps (530/600 valid estimates).

User documentation updated: firmware README, 工程现状, 接口与调用说明; portable SENSORLESS documentation; installed host README and SENSORLESS_HOST_VERIFICATION. Default remains encoder, model Rs/Ls/flux must be configured. Real ADC/inverter timing and scaling, minimum observable speed, startup capture/load range, ISR deadline and hardware stability remain for future hardware validation.
