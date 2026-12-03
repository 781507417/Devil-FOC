# Autotune and Persistence Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development. Steps use checkbox syntax for tracking.

**Goal:** Implement the approved firmware-owned commutation autotuning, Flash configuration storage and stopped algorithm profiles with matching host support.

**Architecture:** Pure C configuration/control, tuning and journal engines are tested independently. The board owns outputs, locks, sampling and atomic commits. A small binary job contract connects the Qt/CLI clients to the board.

**Tech Stack:** C99, STM32F405 HAL, ARMCC5/uVision, GCC host tests, Python/PyQt/pyqtgraph.

**Spec:** ../specs/2026-11-19-autotune-persistence-design.md

## Global Constraints

- Do not connect a serial port, flash hardware or discard existing workspace changes.
- Preserve protocol 1 and legacy INFO/STATUS/DIAG lengths; RX ≤16, TX ≤128.
- Application Flash must end below 0x080C0000; sectors 10/11 belong to configuration storage.
- All actuating/configuration jobs require stopped axes, no pending commands, valid full candidates and exclusive ownership.
- No completion claim without fresh offline tests and a real Keil build.
- Host changes are prepared in a writable staging copy; apply only changed files through managed escalation to the user-specified host directory.

## Task 1: Configuration and controller foundations

Files: `../foc_lib/include/foc.h`, `include/foc_ctrl.h`, `src/foc.c`, `src/foc_ctrl.c`, `tests/test_foc.c`.

- [x] Establish failing regressions for NULL configuration, modified invalid config at START, nonzero initial derivative/observer state, position wrap and current calibration preserving a valid electrical offset.
- [x] Expose `bool foc_config_valid(const foc_config_t *config);` and stopped atomic `bool foc_apply_config(foc_motor_t *motor, const foc_config_t *config);`. Validate a complete copy before mutation; invalidate calibration/alignment for changed dependencies.
- [x] Apply the spec's active-algorithm gain checks and LADRC dt checks. Seed first measurement, maintain continuous position state and bound huge-angle wrapping.
- [x] Exercise all 27 algorithm triples in deterministic plant tests, plus rejected transitions with unchanged state. Run `tests/run_host_tests.ps1 -Compiler D:/mingw-w64-gcc-13.2-stable-r40/bin/gcc.exe`.

## Task 2: Flash journal

Files: create `App/Inc/motor_config_store.h`, `App/Src/motor_config_store.c`, `tests/test_config_store.c`, `tests/run_store_tests.ps1`.

- [x] Write failing tests against a 256KiB memory backend that enforces 1→0 word programming and sector erase. Cover interrupted writes/erase, CRC, dirty slots, generation rollover and no-op save.
- [x] Implement 1024-byte slots in two 128KiB sectors. Header identifies schema/board/axes; CRC covers metadata/payload, commit word last. Backend callbacks use offsets relative to the reserved region, never raw application addresses.
- [x] Load scans every slot and uses a supplied payload validator so invalid newer configurations can fall back to valid older records. Save accepts an opaque canonical payload ≤960 bytes and preserves the old committed record through every failure.
- [x] Export load/save APIs and explicit outcomes (empty, corrupt/incompatible, I/O failure, success, unchanged). Run the fault-injection suite.

## Task 3: Portable tuning engine

Files: create `Board/Inc/motor_tuning.h`, `Board/Src/motor_tuning.c`, `tests/test_tuning.c`, `tests/run_tuning_tests.ps1`.

- [x] Build a pure sampled state machine with bounded input/output structures: input has time, raw encoder freshness/angle/speed, phase currents, bus and fault; output requests disabled/open-loop d-axis/closed-loop position operation and temporary offset/direction/pole pairs.
- [x] Write failing synthetic feedback tests for signed pole pairs, frozen encoder, no following, STOP each phase, center/edge best, anchor return failure and final selected-best application.
- [x] Implement the approved conservative preset and four-segment candidate runs. Keep candidate metrics in a fixed 13-entry array. Calibrate and hardware commits remain the board's responsibility.
- [x] Export start/step/cancel/status/result interfaces, preserving original values until the board's COMMIT_RAM boundary. Run deterministic simulated trajectories and fault cases.

## Task 4: Board jobs, configuration snapshots and hardware storage

Files: `Board/Inc/motor_board.h`, `Board/Src/motor_board.c`, create `Board/Inc/motor_jobs.h`, `Board/Inc/motor_flash.h`, `Board/Src/motor_flash.c`; update `Core/Inc/stm32f4xx_hal_conf.h`, uVision project, board mocks/tests and build checks.

- [x] Serialize each axis's 44 writable IDs as explicit ID/value pairs plus alignment-valid flags and one global speed filter. Reject missing/duplicate/unknown entries, nonfinite values and full-config conflicts before an atomic import.
- [x] Add board-wide exclusivity and reject pending mailbox writes; adapt legacy parameter/identify/offset paths. Track normalized dirty state and revisions.
- [x] Integrate pure tuning outputs in the ADC path with existing protection. Autocalibrate if needed, preserve STOP, lease and timeout handling, rollback before commit and truthful partial-save results after commit.
- [x] Add RNG boot nonce with bounded failure handling. New commands validate expected boot/revision. Preserve latest request identity and exact request body for bounded deduplication.
- [x] Implement task-context Flash maintenance: stop outputs, quiesce peripherals, never erase under PRIMASK, reset fresh-sample bookkeeping on every exit and never resume operation automatically.
- [x] Load a valid saved payload after default foc_init and before normal peripheral/sampling startup; keep current calibration false and restore only independently trusted electrical offset.
- [x] Add mock board tests for ownership, stale/pending input, load rollback, zero output on failures; reserve linker region and validate HEX upper address after building.

## Task 5: Protocol and host

Files: firmware `App/Inc/motor_protocol.h`, `App/Src/motor_protocol.c`, app tests; host staged `protocol_spec.py`, `protocol.py`, `command_tracker.py`, new `job_client.py`, job UI, existing GUI/CLI integration and tests.

- [x] Add command IDs 0x09..0x12 / responses 0x88..0x8B from spec and deterministic little-endian builders/parsers; verify old packet lengths unchanged.
- [x] Freeze one shared wire-layout document before parallel host implementation. Every response includes boot_id; no struct memcpy. JOB identity is boot_id/request_id, not 8-bit frame seq.
- [x] Implement a separate long-job client with query/lease, cancel, disconnect unknown state and no actuation retry. Keep STOP path independent of poll congestion.
- [x] Expose autotune status/result/save option and Flash controls; add atomic three-loop dropdown submission and disable writes during ownership. Preserve waveform tools and add deterministic offline preview.
- [x] CLI uses the same new protocol and result parser. Legacy ident becomes binary identify. Write golden packet, fake-transport and Qt behavior regressions before production changes.
- [x] Copy only verified changed host files back via managed escalation, retaining a baseline backup and checking destination hashes to avoid overwriting concurrent edits.

## Task 6: Review, integration and delivery

- [x] Independently review new engines and board timing/rollback boundaries; fix concrete findings and rerun affected tests.
- [x] Run existing firmware devices/app/CDC/single+dual board and portable control suites, plus new store/tuning tests.
- [x] Run host offline scripts in separate processes, render GUI preview and inspect it.
- [x] Build Keil without downloading; inspect warnings and HEX/map against 0x080C0000.
- [x] Update interface/current-state/README documents with commands, Flash semantics and offline evidence; report actual hardware-only limitations.

## Execution ledger

Ruling: Work on the user's current code plus a separate host staging directory, preserving all existing edits — the approved spec explicitly preserves the working state, and a clean git worktree would omit substantial uncommitted code that this task depends on. No automatic commits or resets.

Ruling: Parallel units own disjoint files; root owns motor_board/protocol/build integration. Task 1 feeds board validation, Tasks 2/3 expose narrow callback/value APIs, Task 5 consumes the frozen wire contract. Shared test runner edits are integrated by root.

Preflight: Tasks 1/4 share foc_config_valid/foc_apply_config only; Tasks 2/4 share the opaque payload/backend API; Tasks 3/4 share sampled tuning input/output; Tasks 4/5 share boot/revision/job wire snapshots. No agent may edit a file assigned to another task. Final baseline and all tool evidence will be recorded here as work proceeds.

### Completed integration (2026-11-19)

All six tasks are implemented and reviewed. No serial port was opened, no device was flashed, and no automatic commit/reset was performed. Existing unrelated working-tree changes remain intact.

- Portable control: complete candidate validation and atomic application, first-measurement seeding, continuous internal position, independent zero-offset validity, 27 PID/LADRC/SMC combinations. Fresh GCC run: 15 suites passed.
- Portable tuning: bounded identification, 13 offset candidates, fixed-anchor bidirectional segments, selected-best verification and commit handoff. Fresh tuning suite passed. A full-board regression exposed the candidate-reset pulse disappearing in the disabled interval; the CLOSED_POSITION transition now republishes it. Both raw encoder directions, successful RAM/Flash commit, and RAM success plus Flash failure pass in actual board-source fixtures.
- Storage: schema/board/axes metadata, canonical little-endian payload, two sectors with 1024-byte journal slots, CRC and commit-last semantics, semantic validation/fallback and unchanged saves. Fresh tests passed at 10 append-write and 32778 erase/program interruption boundaries, plus mocked HAL Flash/RNG address/error/lock/cache behavior.
- Board: full-axis ownership, pending mailbox rejection, boot/revision checks, task-context commit/maintenance, precommit rollback, truthful partial outcomes, fault rechecks at atomic LOAD commit and immediately before SAVE maintenance. Snapshot encoding stays outside the interrupt mask. Ordinary ALIGN/fault invalidation updates persisted validity revision; no-op LOAD/DEFAULTS does not invent a change. Fresh devices/application/protocol/CDC/actual board single+dual-axis suites passed.
- Independent reviews covered portable engines, control foundation, board publication/rollback/maintenance and host session/state handling. Concrete mandatory findings were fixed and affected tests rerun; the final focused board review found no further mandatory issue. Static/mocked review does not prove ISR timing or motor stability.
- Host: independent eighth tab “整定与 Flash”; shared GUI/CLI job identity and codecs; 5 Hz exact-ID query without write retries; 1 Hz configuration refresh; stale/reboot/history handling; cancel/STOP; RAM/Flash results and JSON export; algorithm axis mask support; serialized two-axis parameter refresh. Existing waveform/ROI/statistics/capture tools are preserved.
- Host deployment: 23 explicitly listed files (20 source/test/document files, one verification log, two preview PNGs) were copied to `C:/Users/78150/Desktop/Pyhton/devil_foc_tool` after baseline SHA256 conflict checks and verified backup. Original 10 changed files are at `devil_foc_tool/backups/autotune_20261119_170634`. Reviewed manifest and copy receipt are retained in `.autotune_host_stage` and that backup directory. Post-copy source/document/test/preview hashes match staging.
- Fresh installed-host verification: `devil_foc_tool/.conda/python.exe devil_foc_tool/run_offline_tests.py` completed all 16 isolated scripts, 168 tests/checks, zero failures. The explicit runner excludes live scripts. Actual output is in the host `offline_verification_jobs.json`; preview PNGs were visually inspected.
- Fresh Keil ARMCC 5.06 update 7 rebuild: zero errors/warnings; Code=73100, RO=3876, RW=544, ZI=106800. The generated scatter file reserves sectors 10/11 and actual HEX load data ends at `0x08012DBB`, below `0x080C0000`. Evidence: firmware `build/keil_build.log`. Only compilation was performed.
- README, 工程现状, 接口与调用说明 and board API comments now describe 1.4 behavior and separate historical hardware records. Source-only whitespace verification passes with CRLF recognized; compiler-generated listing/log files retain tool formatting.

Final verification commands used absolute script paths with `-Compiler D:/mingw-w64-gcc-13.2-stable-r40/bin/gcc.exe`: firmware `tests/run_tests.ps1`, `tests/run_tuning_tests.ps1`, `tests/run_store_tests.ps1`, sibling `foc_lib/tests/run_host_tests.ps1`, and firmware `tools/build_keil.ps1`.

Hardware-only follow-up remains explicitly outside this offline acceptance: physical ADC scale/polarity and electrical direction, real Flash interruption/recovery and USB pause, power-stage protections, ISR/DWT deadline/stack margin, and motor-dependent closed-loop stability. Autotune calibrates commutation parameters; automatic controller-gain, R/L, Kt and inertia identification are not implemented in this version, as approved.
