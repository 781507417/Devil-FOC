# Current-based hold, position and damping controls

User scope: debug existing speed/position modes on the connected board, provide adjustable resistance around a captured position, controllable position holding, and a damping knob. The user confirmed a secured motor with only a light eccentric direction pointer and selected current-based control because Kt/KV/model are unknown. Reuse existing encoder feedback, current control, limits, explicit apply and start semantics; do not invent a torque constant.

## Contract

FW 1.9.0 adds capability bit 12 and current-impedance mode 5. Legacy modes 0..4, torque units, target commands and Flash payload remain unchanged. New SET 0x1F has 41 bytes: boot u32, nonzero request u32, expected RAM revision u32, motor u8, then seven f32: position_rad, velocity_rad_s, current_ff_a, stiffness_a_rad, damping_a_s_rad, velocity_limit_rad_s, current_limit_a. GET 0x20 has boot u32 and motor u8. STATUS 0x92 is 60 bytes: boot/revision/last_request u32, motor/mode/state/flags u8, the seven target f32, then position_error_rad/q_target_a/current_command_a/speed_rad_s f32. Flag bits valid/active/calibrated/aligned match existing impedance semantics. Integer/f32 fields are little-endian and explicitly serialized.

SET changes only an explicitly current-based target, never starts output, never requires Kt and never writes Flash. Existing stopped/running, fault, encoder-feedback, configuration/job/mailbox and runtime-gain exclusions apply. Duplicate requests reconcile via GET with exact canonical float32 intent; no automatic SET replay. Targets clear on STOP/fault/configuration changes and switching to a different control law. The old Nm impedance GET must not report a current-unit target as a valid Nm target, and vice versa.

Current law: Iq = Kp_A * shortest_angle(position_target - position) + Kd_A * (velocity_ff - speed) + Iq_ff. Check finite values before clamping to min(target_current_limit, configured_current_limit); apply the existing symmetric velocity envelope, keeping braking current available. Stiffness/damping are finite and nonnegative, target limits positive, speed/current feedforward within their respective limits. Encoder and encoder+observer modes only; pure sensorless haptics remain unavailable. This law runs at the current-loop rate and bypasses the speed/position controllers; only the current-loop algorithm gains are active.

## Host behavior

Expose explicit modes in the waveform-side tuning panel: current, constant torque (requires real Kt), speed, position, current-position hold, damping knob. Position provides the existing cascaded control and an explicit compliant option using current impedance. Hold captures a fresh current position when explicitly requested; changing stiffness must preserve that anchor. Damping forces stiffness/velocity-feedforward/current-feedforward to zero and does not create restoring force. Label A/rad, A·s/rad and A clearly; do not display inferred Nm.

All edits remain drafts until Apply. Preserve per-axis and per-mode drafts; matching request/readback clears only the submitted draft. STOP is always available. Mode selection and target editing must visibly distinguish requested from actual device state; START cannot quietly activate an old mode/target after new draft edits. A capture action requires fresh encoder state; no stale position cached across reconnects. Current-impedance messages require firmware version/capability handshake. New target client participates in the central write/job/feedback/runtime-gain locks and STOP cancellation logic.

## Noise investigation and real validation

Baseline current scale is 0.080586 A/LSB (schematic 0.5 mOhm, DRV8301 gain 20), current filter alpha 1.0. Do not alter the physical scale or protection merely to make plots smooth. Record stopped raw ADC distributions, current samples with PWM on, mean/RMS/std/peak-to-peak, saturation, velocity/angle response and fault state. Separate display sampling/aliasing from actual feedback noise. Tune one variable at a time and preserve before/after values.

Begin bounded tests at low current/velocity, with monotonic deadlines, continuous telemetry checks and STOP in cleanup. Check current polarity before speed/position steps. Test speed tracking in both directions, short position steps and current hold/damping signs. Capture real evidence and explicitly identify limits (hand feel needs user observation; short tests do not prove long-term stability). No Flash save or automatic recalibration/algorithm sweep without need and review.
