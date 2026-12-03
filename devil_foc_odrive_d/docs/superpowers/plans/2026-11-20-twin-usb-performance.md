# Twin and USB Performance Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development; independent domains use superpowers:dispatching-parallel-agents with disjoint file ownership. Steps use checkboxes for tracking.

**Goal:** Deliver the approved 2D motor view/replay, compatible CDC improvements, optional WinUSB, and measurable host pipeline improvements.

**Architecture:** Firmware owns bounded priority batching behind a CDC/WinUSB transport seam. Host retains session-safe commands and raw acquisition while adding a read-only view, shared telemetry subscriptions, a native Windows transport, and optimized batch processing.

**Tech Stack:** STM32F405/C99/ARMCC5, Python/PyQt5/QPainter/NumPy/pyqtgraph, native Windows ctypes WinUSB/SetupAPI.

**Spec:** ../specs/2026-11-20-twin-usb-performance-design.md (approved by user 2026-11-20).

## Global Constraints

- Firmware root (FW): FOC/Devil FOC/devil_foc_odrive_d. Library is sibling foc_lib; do not alter motor algorithms for this task.
- Host root (HOST): C:/Users/78150/Desktop/Pyhton/devil_foc_tool.
- Offline only: no physical device enumeration, connection, driver install, flashing, live scripts, test discovery, automatic commits, reset or deletion of user changes.
- Prior dirty work preserved. Branch codex/twin-usb-performance; scoped baseline FOC/.twin_usb_baseline_20261120 contains174 files with SHA256. Back up any additional pre-existing file before modifying it.
- Compiler D:/mingw-w64-gcc-13.2-stable-r40/bin/gcc.exe; Python HOST/.conda/python.exe; use absolute PowerShell test-runner paths.
- Default CDC and all old command/response layouts remain compatible. New firmware1.7.0, capabilitybit10, request0x1C/4bytes, response0x90/40bytes exactly as approved spec. Flash schema2/envelope1 unchanged.
- WinUSB engineering VID0x0483/PID0x5741, configurable; interface GUID {B616B6D5-13B6-4BC5-BF26-72AF647C3A17}; MS OS vendor request0x20. CDC stays0x0483/0x5740. These are engineering IDs, not newly assigned production identifiers.
- Production files have a single writer. Workers do not spawn agents. Root owns integration, final docs, offline whitelist and final builds. Tests before changes for meaningful behavioral regressions.

## Task 1: Firmware transport, batching, diagnostics and WinUSB

**Ownership/files:** FW App/Inc/motor_app.h, App/Src/motor_app.c, App/Inc/motor_protocol.h, App/Src/motor_protocol.c, new App/Inc/motor_transport.h, App/Src/motor_transport.c; USB_DEVICE/App and Target backend integration/new vendor class; Core/Src/freertos.c; Board/Inc/motor_jobs.h and capability expression only in Board/Src/motor_board.c; MDK-ARM/devil_foc_odrive.uvprojx; tools/build_keil.ps1; firmware USB/protocol test sources/runners/mocks. No HOST or LIB changes.

**Interfaces:** platform transport configured/submit/completion/reset seam chosen within this owned domain and documented in motor_transport.h; queues bounded with512byte immutable inflight batch. HOST consumes spec40byte diagnostic snapshot and unchanged existing frames. GUID/PID/vendor request above are frozen.

- [x] Add failing actual-app tests: two control frames share one completed batch; telemetry cannot consume control reply reservation; a mixed backlog makes bounded progress; 64/128/512-byte completion, busy, reset/late-completion, overflow recovery; repeated task wakeups at same HAL tick do not create additional telemetry.
- [x] Implement transport abstraction and separate queues, reserve response before dispatch, service completions in task context, wake command task from RX/completion; elapsed-time telemetry without catch-up bursts. Keep TX source immutable until completion or cancellation.
- [x] Add failing protocol fixture for0x1C/0x90: boot, flags/backend/reserved,40byte little-endian encoding, counters and revision neutrality. Implement capability/version/handler without changing old sizes.
- [x] Add production vendor-class mocked USB tests for standard descriptors, MS OS string/compatible-ID/interface GUID, invalid vendor indices/directions/lengths, bulk receive/rearm and exact-MPS/ZLP/abort lifecycle; implement optional class and backend selector.
- [x] Add separate Keil targets/output directories and parameterized build script default CDC; retain shared Flash reservation verification. Run focused GCC tests using unique executables. Root alone runs final Keil builds.
- [x] Write report with files, APIs, RED/GREEN evidence, limitations and test commands; no auto commit.

## Task 2: Host decoding, capture and scope efficiency

**Ownership/files:** HOST protocol.py (root requests transport-stat additions via messages), serial_link.py, capture.py, scope_tab.py, scope_analysis.py, scope_view.py, related existing focused tests, new test_pipeline_performance.py and benchmark_pipeline.py. No main.py, protocol_spec.py, comm_tab.py, run_offline_tests.py or firmware edits.

**Interfaces:** keep existing SerialLink constructor/signals and dictionaries, current set_telemetry_sink(enqueue) and per-sample sink compatibility. Optional `set_telemetry_batch_sink(callback)`/`CaptureRecorder.enqueue_batch(samples)` may be introduced; notify root. ScopeTab.set_render_active(bool) gates rendering/analysis only, acquisition continues. Capture fields append mode/state/faults/generation while preserving old columns.

- [x] Establish identical before/after pipeline benchmark workloads in the baseline and production folders. Test exact decoded values, NaN gaps, session isolation, queue/drop accounting and frozen ROI before optimizing.
- [x] Cache bounded decoder layouts, use cursor/periodic compaction, batch telemetry ring/metric updates. Example invariant: `decode(all_mask_frame) == old_decode(all_mask_frame)` and fragmented CRC recovery still produces only valid frames.
- [x] Implement bounded batch recording and writerows with precise failure accounting. For capacity2 and3samples, accepted+dropped must equal3; disk exceptions cannot block acquisition or silently count unwritten rows as written.
- [x] Implement vectorized chronological ring block writes, hidden render/analysis gating, raw-data-preserving pixel peak envelope with NaN gaps, shared ROI mask. For an impulse amongst10000points, rendered envelope must retain its peak; raw stats/export count remains10000.
- [x] Run focused existing/new offline tests, report5run before/after throughput and CPU/hidden-work results. No claimed hardware bandwidth; no optimization that regresses correctness.
- [x] Write report including final interfaces and test commands; no auto commit.

## Task 3: 2D twin model, widget, replay and previews

**Ownership/files:** create HOST motor_view_model.py, motor_view_tab.py, motor_replay.py, test_motor_view.py, preview_motor_view.py. No existing production files changed; root integrates main.py and subscriptions.

**Interfaces:** `MotorViewTab(motor_count=2,parent=None)`; `telem_config_requested(int motor,int mask,int divider)` signal where mask0 cancels this viewer subscription; `set_connected(bool)`, `apply_motor_count(int)`, `on_telemetry_batch(list)`, `on_status(dict)`, `on_feedback(dict)`, `on_impedance(dict)`, `on_parameter(motor,pid,value)`, `set_render_active(bool)`, `telem_config_result(motor,mask,divider,ok,reason='')`, `shutdown()` for bounded replay worker teardown. No hardware/network imports. Report deviations before integration.

- [x] Test model before implementation: mode0..4 target validity, shortest signed angle, signed speed direction, per-field1.5s freshness, mask/NaN missing values, encoder versus sensorless relative angle, unknownKt, clear target on STOP/fault/source/session changes.
- [x] Implement pure state model + QPainter rotor/stator/target/error arc/direction; meaningful labels for estimated and commanded torque. Latest valid value only, no physics prediction. Visible30Hz, hidden no drawing. Explicit view subscription never requests motor START/STOP.
- [x] Implement cancellable background bounded CSV load (max1000000rows and128MiB accounted data budget), old-file missing metadata unknown; read-only replay play/pause/seek/axis/rate, distinct live/replay badge, no device writes. Time regressions/session transitions must not animate a fabricated continuous trajectory.
- [x] Test old/new CSV, invalid/truncated values, empty/large/cancelled load, source switch, playback end, seek, zero hardware dependencies. Show chosen view masks explicitly to root.
- [x] Render and inspect normal/compact single-/dual-axis, stale, sensorless and replay previews using synthetic data. Write report and no auto commit.

## Task 4: Native WinUSB, shared subscriptions and integration (root)

**Ownership/files:** HOST new winusb_transport.py, telemetry_subscriptions.py, transport_stats.py; main.py, devil_cli.py, protocol_spec.py, command_tracker.py, comm_tab.py, run_offline_tests.py; new test_winusb_transport.py, test_telemetry_subscriptions.py, test_twin_transport_integration.py, docs and README.

**Interfaces:** lazy `enumerate_winusb(api=None)` returns device path/display metadata; `WinUSBTransport(path,api=None)` supports read(count), in_waiting, write(bytes), is_open, close() with injected fake native API. `open_transport(name)` accepts defaultCOM names or `winusb://` prefix. Native handles pointer-width correct and all API calls bound explicitly. Subscriptions merge per axis maskOR/min divider, serialize and confirm existing tracked0x05 commands, signal each consumer only after wire state meets its request.

- [x] Test cancellation, short write, disconnect, no device API on import, injected mock enumeration, pending read buffer lifetime/late completion, restart guards; then implement ctypes SetupAPI/WinUSB with overlapped reads/cancel-drain/close and synchronous caller-visible writes with timeout/no action retries.
- [x] Test two subscriptions union and independent removal; configuration NAK/timeout and change during inflight must not report unconfirmed demand as applied. Implement coordinator and bind Scope/Twin signals to it, preserving legacy scope behavior.
- [x] Add transport diagnostic schema/boot matcher and codec, command tracker read-only request handling, lazy GUI/CLI transport selection, read-only stats polling only with capabilitybit10. Wire schema golden assertions: `len(snapshot)==40`, `backend in (0,1)`, `reserved==0`.
- [x] Integrate all view feeds and render gates; raw capture batch sink if available; cooperative bounded GUI drain. Disconnect invalidates live values, replay stays visibly offline, no action emitted. Update old UI tab count tests to assert semantic content plus new tab.
- [x] Explicitly extend offline whitelist; independent review of firmware/backend/session queues, host model/replay, batching/NaN/failure accounting. Fix important findings with regressions.
- [x] Run final24+ explicit host scripts, GCC firmware/library suites, separate CDC+WinUSB Keil rebuilds,5run benchmarks, visual previews and SHA delivery verification. Record final evidence/spec limitations, no hardware claims.

## Progress / integration rulings

- Approved design2026-11-20. Baseline174files saved; no code changed yet.
- Ruling: continue in current source locations on a new branch with scoped backups, because approved work includes installed HOST outside repository and uncommitted prior firmware features that are absent fromHEAD; a cleanHEAD worktree would omit the intended baseline. No reset or automatic commits.
- Ruling: firmware, host-pipeline and new twin modules have disjoint writers and can execute under dispatching-parallel-agents. Root alone writes shared integration files and runs final builds, so parallel workers do not race on those resources.
- Interface checks: Tasks1/4 share only wire/GUID contract (frozen above); Tasks2/4 share unchanged public samples plus additive batch/render hooks; Tasks3/4 share explicit signals/methods; Tasks2/3 share CSV column names and dictionaries. Each has focused tests plus root cross-layer tests.
