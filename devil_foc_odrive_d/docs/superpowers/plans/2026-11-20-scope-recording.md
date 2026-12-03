# Scope Recording Implementation Plan

> Use superpowers:subagent-driven-development, disjoint domains via dispatching-parallel-agents. No automatic commits or hardware operations.

**Goal:** Improve waveform manipulation and independent recording approved by user.
**Architecture:** Scope owns acquisition draft/visibility and immutable display exports. RecordingSession owns fixed recording demand and raw sink. Main owns third broker consumer and shared UI integration.
**Tech Stack:** Existing Python/PyQt5/PyQtGraph/NumPy.
**Spec:** ../specs/2026-11-20-scope-recording-design.md

## Global constraints
- HOST C:/Users/78150/Desktop/Pyhton/devil_foc_tool; Python HOST/.conda/python.exe.
- Offline only; no enumeration, connection, firmware edits, driver installation, live scripts or discovery.
- Preserve prior dirty authorized features and current codex branch; full top-level Python/docs baseline saved under HOST/backups/scope_recording_* before writes.
- No code copying from SerialPlot; reference interaction only.
- Workers own disjoint files, do not spawn agents or run full whitelist. Root integrates/tests/documents.

## Task 1: Waveform UX (scope worker)
Own scope_tab.py, scope_view.py, optional new scope_interaction.py, new test_scope_workflow.py and preview_scope_workflow.py. Existing focused scope tests may be adapted only for intentional user behavior.

Interfaces produced: `ScopeTab.recording_config() -> {motor:(mask,divider)}` (snapshot acquisition draft); `ScopeTab.recording_layout` QVBoxLayout for root recording panel insertion. Keep existing public telem_config_result and set_connected APIs. channel_boxes stays acquisition draft. New visibility_boxes controls display only.

- [x] Add failing tests: hiding displayed channel produces zero telem requests; acquisition draft changes do not send until Apply; starting uses draft; exports all/window/selection preserve raw points and NaNs; seconds uses timestamps; cursor uses raw closest sample.
- [x] Implement acquisition/visibility UI, explicit Apply; all/show-only/hide helpers; seconds/points window; throttled hover cursor; preserve freeze/hidden gates.
- [x] Implement export snapshot helper callable without dialogs, three scopes and motor metadata; copy before dialogs. E.g. `snapshot = scope.export_snapshot('selection')`, assert every timestamp lies within ROI intersection and nan samples remain.
- [x] Run explicit focused tests and synthetic previews. Report interfaces and commands; freeze files for review.

## Task 2: Recording model and shared panel (record worker)
Own new recording_session.py, recording_panel.py, test_recording_session.py; capture_tab.py and capture.py only if needed for additive interfaces. No scope/main/broker changes.

Interfaces: `RecordingSession(recorder=None,parent=None)` QObject; signals `changed(dict)`, `telem_config_requested(int,int,int)`; `set_connected(bool,generation=None)`; `start(path,configs:dict[int,tuple[int,int]]) -> bool`; `stop(timeout=0) -> bool`; `on_subscription_result(motor,mask,divider,ok,reason='')`; `enqueue_batch(samples)` and `enqueue(sample)` thread-safe sinks; `snapshot()` status incl recorder fields; `recorder` public. Worker polling timer monitors async writer errors and closes subscription.

`RecordingPanel(session,config_provider=None,parent=None)` shared state UI; config_provider returns fixed draft configs at start. Main supplies scope provider for waveform panel, CaptureTab supplies detailed axis/channel controls. `CaptureTab(parent=None,recorder=None,session=None)` optional shared session; legacy standalone behavior retained where practical; recorder property and close_recording/set_connected APIs retained. `apply_motor_count(count)` for detailed selection.

- [x] Failing tests for ACK gate, fixed mask/axes, generation filter, duplicate replies, stop while waiting, multi-axis failure, disk failure, no replacements while writer alive.
- [x] Implement session with short lock around active profile/acceptance; never Qt/file operations from sink. Use current CaptureRecorder exclusive file creation and bounded batch writer; filtered samples get separate count.
- [x] Implement shared panel path/time/counters, safe suggested filenames; detail tab uses same session state; record configuration locked while active. All device operations are telem_config_requested only.
- [x] Explicit tests and report; no test discovery, commits or hardware. Confirm frozen API before root integration.

## Task 3: Integration and verification (root)
Own main.py, telemetry_subscriptions.py if required, run_offline_tests.py, new test_recording_integration.py, docs, shared preview. No edits to workers' files before freeze.

- [x] Route broker owner `recording` to session; connect raw sink to session; attach RecordingPanel to scope recording_layout; CaptureTab shares session; generation passed at handshake/disconnect, motor count updated.
- [x] Failing actual main/tracker tests: record starts with no scope stream, ACK activates; stop scope keeps recording demand; hiding/freezing/axis change keep profile; delayed ACK after cancellation never restarts; disconnect invalidates old raw samples; no motor actions.
- [x] Extend explicit whitelist; full offline runner; inspect stderr, synthetic normal/compact/recording previews. Independent scope and recording/integration reviews and covering fixes.
- [x] Document workflows, provenance, test evidence; preserve source SHA and backup; no hardware or firmware claims.

## Interface self-review
Task1/3 share only recording_config and layout; Task2/3 share explicit QObject API; Task1/2 no shared writes. All tasks use same sample dictionaries and mask constants. Root owns old main sink replacement, so raw data cannot be double-recorded. Existing shared broker handles 3 consumers without firmware changes.
