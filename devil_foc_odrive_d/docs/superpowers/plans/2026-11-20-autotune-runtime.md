# Autotune progress repair and live control

User request (2026-11-20): investigate one-click tuning apparently stuck at10%, without hardware, and improve live torque/speed/position control. Preserve yesterday's hardware adjustments and all existing sensorless/Flash functionality. No serial access, programming, reset or automatic commit.

Evidence before edits: existing tuning and actual board tests pass. Independent sampling-cadence probe using the production engine succeeds at1ms but fails SAMPLES at4.25s for2/4/10ms, and STALE at11ms. The board reports fixed10% for IDENTIFY/HOLD, including failed jobs. The92Hz note in board source is historical evidence, not a measurement in this session.

- [x] Engine: retain configured encoder-age protection, replace implicit1kHz sample requirements with duration/coverage/distinct-sample checks; align travel endpoints and elapsed-time decimation; report actual phase progress.
- [x] Board: use elapsed hardware time for tuning instead of accepted ADC count, bound waiting for first fresh encoder, publish engine progress and exercise live command routing.
- [x] Portable FOC: test running torque/speed/position requests and preserve the active speed controller across speed/position transitions.
- [x] Host: explicit live mode/target application, separate requested/actual status, source/config/staleness guards, informative tuning stage/failure/query freshness.
- [x] Review, offline regressions, Qt previews, actual Keil rebuild and updated user/API/evidence docs.

Wire layouts and Flash schema remain unchanged. Position keeps the existing wrapped angle/shortest-path semantics. Pure sensorless retains its current/speed-only scope. No hardware-fix claim is justified by these offline results.

## Execution evidence

User clarification: the device displayed FAILED at10%, not an indefinitely running job. The actual reason code was not supplied. The cadence failure is reproduced from current code, but is not asserted to be the only cause of that hardware run.

Final root verification used absolute script paths and GCC `D:/mingw-w64-gcc-13.2-stable-r40/bin/gcc.exe`:

| Runner | Fresh result |
|---|---|
| `../foc_lib/tests/run_host_tests.ps1` | Exit0:16 suites including27 algorithm triples, focused sensorless checks and128 independent PMSM plant cases |
| `tests/run_tuning_tests.ps1` | Exit0:1/2/4/10ms, both directions, irregular cadence/noise, strict stale limits, duplicate timestamps, wrap, travel, progress and original cancellation/fault cases |
| `tests/run_tests.ps1` | Exit0: device/app/CDC and real board source single/dual-axis mocks; full tune1/4ms, both directions, save failure, shadow restore, DWT time/gap/wrap and live torque/speed/position commands |
| `tests/run_feedback_protocol_tests.ps1` | Exit0:canonical codec/adapter plus both axis-count protocol builds, old/new packet layouts intact; INFO1.5.1 |
| `tools/build_keil.ps1` | Exit0:ARMCC5.06u7,0 errors/0 warnings; Code88044 RO4108 RW568 ZI107796; HEX highest0x0801691F below0x080C0000 |
| Installed host `run_offline_tests.py` | Exit0:21/21 scripts,168 unittest+18 protocol/spec+12 loopback=198 checks |

Independent reviewer reproduced the initial live SPEED↔POSITION scheduling defect: resetting speed_count advanced a PID derivative update early while retaining the controller state. The final implementation preserves both state and schedule. Added76 off-boundary cases (19 divider phases,2 directions,PID derivative/LADRC) fail before the fix and pass afterward. The previous reference-phase-reset test masking was removed. Reviewer also inspected final engine/board/host changes and reported no remaining mandatory finding.

Board DWT-vs-accepted-count regression failed before implementation and passed afterward: a6ms feedback gap cannot masquerade as one50us step. First fresh feedback waiting is bounded; wrap and fractional-cycle accumulation are covered. Effective encoder stale protection remains min(configuration,10ms), and the actual board default remains5ms. The code does not silently make92Hz feedback acceptable for default closed-loop operation.

Host original backups/SHA manifest: `devil_foc_tool/backups/runtime_tuning_20261120_093810_953`. Eight original files changed plus three new source/docs; root verified all11 delivery hashes before the installed whitelist run. Preview renderer never opens serial; root inspected runtime controls, failed-at10 and stale status images. A final visual issue (disabled primary/danger buttons retaining enabled colors) was fixed; stale preview now also exercises actual JOB response handling and shows disabled start/save. Float32 limit-boundary regression covers a usable displayed maximum without accepting a substantive excess.

Updated firmware README/current-state/API docs and library API comments; host instructions/evidence in `RUNTIME_TUNING_VERIFICATION.md`. Source diff whitespace check (CRLF-aware) passed. No device connection, programming, commits or resets. Actual startup mechanics, mode-switch transients, encoder cadence and ISR timing still require future hardware validation.
