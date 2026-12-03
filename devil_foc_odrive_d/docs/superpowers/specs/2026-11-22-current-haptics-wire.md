# FW 1.9 current-impedance wire contract

FW 1.9.0, capability bit 12, introduces mode 5 (`CURRENT_IMPEDANCE`). Modes 0..4 keep their existing meanings and units. This interface does not require a motor torque constant and never substitutes a current value for an Nm field.

## Frames

The existing frame, CRC-16/XMODEM, little-endian integers, binary32 floats and echoed response sequence remain unchanged. Payloads are serialized field by field; C structures are not wire layouts. `SET_TARGET` 0x04 continues to accept only modes 0..3.

| Message | Code | Bytes | Payload |
|---|---:|---:|---|
| SET_CURRENT_IMPEDANCE | 0x1F | 41 | boot u32, request u32, expected revision u32, motor u8, seven f32 |
| GET_CURRENT_IMPEDANCE | 0x20 | 5 | boot u32, motor u8 |
| CURRENT_IMPEDANCE_STATUS | 0x92 | 60 | boot/revision/last request u32, motor/mode/state/flags u8, seven target f32, four runtime f32 |

SET target offsets are 13, 17, 21, 25, 29, 33 and 37. STATUS target offsets are 16, 20, 24, 28, 32, 36 and 40, in this order:

1. `position_rad`
2. `velocity_rad_s` (feedforward)
3. `current_ff_a`
4. `stiffness_a_rad`
5. `damping_a_s_rad`
6. `velocity_limit_rad_s`
7. `current_limit_a`

STATUS runtime offsets 44, 48, 52 and 56 contain `position_error_rad`, `q_target_a`, `current_command_a`, `speed_rad_s`. `current_command_a` is the actual clamped/enveloped command and equals `q_target_a`; it is not a separate current measurement. Runtime values describe the latest control tick and may precede a just-accepted target by one tick.

Flags bit 0 = target valid, bit 1 = actively running this control law, bit 2 = current calibrated, bit 3 = aligned. All other bits are zero. Invalid target fields are all zero; inactive runtime fields are all zero. Mode and state always describe the actual axis. Old Nm GET 0x1B reports mode 5 with invalid/zero Nm target and runtime fields while current impedance is active; current GET reports invalid/zero current target and runtime fields while mode 4 is active.

## Law and validation

`Iq = Kp_A * shortest_angle(position_target - position) + Kd_A * (velocity_ff - speed) + current_ff`.

The law executes every current-control tick, bypassing the speed and position controllers and their divider. Only current-loop runtime gains are active while this mode runs. Position is normalized to [0, 2π) and uses a shortest single-turn error in [-π, π]; no multi-turn holding is implied.

All seven fields must be finite. Stiffness and damping lie in [0, 10000]. Both limits must be positive and no greater than their configured axis limits. Absolute feedforward values must fit their respective limits. Encoder and encoder-with-observer feedback are accepted; pure sensorless feedback is rejected. Kt=0 is accepted without changing Kt or inferred torque telemetry.

Nonfinite computed current/error faults before clamping. The current command is limited to the smaller of target and configured current limits. At a velocity boundary, current that would accelerate farther in that direction is suppressed; braking current remains available. This envelope cannot guarantee an absolute speed bound under external force, inertia or insufficient braking.

Holding uses a fixed position anchor, positive stiffness and optional damping. Damping-only uses zero stiffness, zero velocity feedforward and zero current feedforward; it resists motion and has no static restoring force. Capturing position is a host operation in this version: SET always contains an explicit position and has no implicit capture flag.

## Acceptance, clearing and recovery

SET requires a nonzero matching boot, nonzero request ID, matching current RAM revision, valid axis and no fault. It accepts STOPPED or RUNNING, obeys the existing configuration/job/feedback/mailbox/runtime-gain exclusions and running ADC/bus freshness checks, and applies the complete target under the board lock. It never starts PWM, writes Flash or advances the RAM configuration revision. Runtime target changes preserve current-controller state.

STOP, fault, calibration/alignment, persistent configuration application and leaving this control law clear the current target. Mode 4 and mode 5 cannot both have valid targets. An accepted runtime-gain change preserves the active target while advancing the configuration revision.

Each axis retains the latest successful current-impedance request body and base revision separately from Nm impedance. The same retained request ID with identical base revision and identical float field bits returns the current snapshot without reapplying. A differing body or base revision returns VALUE. Receipts survive target clearing and configuration changes; delayed duplicates cannot revive output or switch the current mode. Compare fields explicitly, not structure padding; +0 and -0 are distinct submitted bits. The host should normalize position to canonical binary32 before sending.

New requests with an outdated revision return REVISION. Existing error codes remain: BUSY 1, MOTOR 2, VALUE 4, LENGTH 6, REVISION 8 and SESSION 9. The host sends SET once and resolves uncertain delivery with GET, checking boot, request, revision, valid flag and all seven canonical target fields. GET does not rearm or resume motion. Targets and receipt state are RAM-only; the Flash configuration schema and payload remain unchanged.
