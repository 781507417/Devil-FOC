# Hybrid impedance control

User asks for position, velocity and torque to participate together with adjustable compliance. User confirmed velocity feedforward and motion speed limit are separate. Implementation is offline-only; preserve existing dirty changes and no serial, programming, automatic commit/reset.

Control law: torque = Kp * shortest-angle(position_target - position) + Kd * (velocity_feedforward - velocity) + torque_feedforward. Kp is stiffness in Nm/rad; Kd is damping in Nm*s/rad. This is a parallel spring/damper/feedforward law feeding the existing current loop. Same position with different Kp/Kd gives different compliance. Static position with nonzero velocity feedforward can shift equilibrium; velocity feedforward normally accompanies an externally updated trajectory.

Independent torque limit is bounded by Kt*configured current limit. The velocity limit bounds feedforward and suppresses further accelerating torque at its measured boundary, permitting braking. This is a drive envelope, not a trajectory planner or a guarantee against external-force/inertia overspeed. Position retains single-turn shortest-path semantics. Encoder and shadow only; existing pure sensorless restrictions remain.

- [x] Portable mode4 with seven-field atomic runtime command, validation, lifecycle clearing, law/limits and mechanical-response tests.
- [x] New capability bit9, SET0x1A/GET0x1B and response0x8F; bounded RX64, old command/response lengths unchanged; INFO1.6.0.
- [x] Board applies complete command at stopped/running under lock, boot/revision/axis/exclusivity/retained-ID checks, no implicit start; snapshot/readback tests.
- [x] Host group and shared GUI/CLI codec/client, explicit apply/no retries, Kt/source/capability/staleness guards, requested/applied state, previews.
- [x] Independent review, final offline suites/Keil, documentation and delivery evidence.

Runtime targets and impedance gains are not persisted and do not advance config revision. STOP/fault/alignment/config changes/leaving the mode clear target validity; a new complete command is needed before restarting impedance. This avoids reviving stale feedforward after a stop.

## Verification

2026-11-20, GCC 13.2 (`D:/mingw-w64-gcc-13.2-stable-r40/bin/gcc.exe`) and Keil ARMCC5.06u7, offline only:

- `foc_lib/tests/run_host_tests.ps1`: exit0, original 16 suites / 27 controller triples, 9 impedance suites / 27 triples / 3 mechanical load cases, sensorless unit tests and 128 PMSM scenarios. The impedance mechanical fixture assumes an ideal current actuator: at target1rad / load0.02Nm, Kp0.1 gives0.8rad, Kp0.4 gives0.95rad, Kp0.1 plus0.02Nm feedforward gives1rad. This verifies the impedance law, not real hardware stability or current-loop bandwidth.
- Firmware `tests/run_tests.ps1`: device/USB CDC/application compatibility and production board source with 1/2 axes passed. Board impedance tests additionally cover pending STOP, stale boot/revision, changed-body duplicate, retained duplicate after STOP/config change, current fault, complete-target START and running updates. Fault intent clearing and ALIGNED snapshot consistency were reproduced before fixing and rechecked for both axis counts.
- `run_feedback_protocol_tests.ps1`: 1/2-axis old/new protocol tests passed, including41/5/60-byte golden fixtures, invalid lengths/values, RX64/oversize65 recovery and legacy SET_TARGET mode4 rejection.
- `run_pwm_feedback_tests.ps1`, `run_tuning_tests.ps1`, `run_store_tests.ps1`: passed. The persistence suite covers10 append boundaries and32778 erase/program interruption boundaries; schema2 / journal envelope1 unchanged.
- `tools/build_keil.ps1`: final clean rebuild exit0, 0 errors / 0 warnings; Code89972, RO4124, RW568, ZI107956. HEX highest load address0x08017093; parameter sectors start0x080C0000. Static call graph reports impedance SET handler464B and GET196B; callbacks/interrupt nesting still require hardware stack and timing measurements.
- Host installed directory `.conda/python.exe run_offline_tests.py`: final exit0,24/24 isolated scripts,189 unittest checks +18 protocol/spec +12 loopback =219 checks,0 Traceback. New impedance coverage includes13 codec/client,3 GUI and5 CLI tests. Explicit whitelist excludes live hardware tests; results are in `devil_foc_tool/offline_verification_sensorless.json`. GUI previews for single-axis running/cleared and1320×820 single-/dual-axis layouts were visually inspected; all seven fields and buttons are accessible by the existing scroll view. Backup: `backups/impedance_20261120_101114_474` under the host directory.

## Review decisions

The original implementation allowed a requested torque ceiling above the configured current-derived ceiling, then clipped at runtime. The frozen contract instead rejects `torque_limit > Kt*current_limit`, matching GUI/CLI validation; the runtime limit remains a second defense. No Flash payload is changed.

Independent review reproduced tiny negative angles rounding to the2π endpoint; normalization now maps that endpoint to0. Host normalizes to the same float32 single-turn representation before sending, so strict full-target readback remains useful. Board emergency stop clears the runtime intent immediately even if ADC updates stop; retained request IDs still cannot resurrect it.

Final cross-layer review found and verified fixes for two host issues: the shared feedback-state parser still rejected mode4 (blocking subsequent runtime updates), and unknown SET recovery could remain locked after an acknowledged STOP in FAULTED state. The parser now accepts mode4 readback, including stopped historical modes after a feedback-source change; write guards still reject pure sensorless impedance. A matching-boot/axis STOP confirmation plus invalid target in STOPPED/FAULTED releases unknown request tracking without clearing motor faults. Independent in-memory reproduction and GUI/CLI regression tests passed after both fixes.

Working tree already contains prior user-authorized autotune, persistence, sensorless and tuning edits. This change continues in place with scoped backups (`.impedance_baseline_20261120` and the host impedance backup), without resetting, automatic commits or hardware operations.
