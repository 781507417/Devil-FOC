# Runtime controller gains, firmware 1.8.0

This feature changes one selected controller's three numeric gains while preserving controller state. It does not change the algorithm, limits, model, calibration, divider, feedback configuration or target. Legacy PARAM_SET and APPLY_ALGORITHMS retain their stopped-only behavior. No flashing or live motion tests form part of this implementation.

## Discovery and layout

INFO reports 1.8.0. CAPS bit 11 (`MOTOR_CAP_RUNTIME_GAINS`) advertises this contract. Hosts require both the version and capability plus a successful initial gain GET, and discard the handshake and revisions after reconnect/boot changes. Existing INFO/CAPS and all legacy packet lengths remain unchanged. Integers and IEEE754 binary32 are little-endian; serialize fields explicitly, never a C struct.

SET command `0x1D`, exactly 28 payload bytes:

| Offset | Field |
| --- | --- |
| 0 | boot_id u32 |
| 4 | nonzero request_id u32 |
| 8 | expected global RAM revision u32 |
| 12 | motor u8 |
| 13 | loop u8: 0 current, 1 speed, 2 position |
| 14 | expected algorithm u8: 0 PID, 1 LADRC, 2 SMC |
| 15 | reserved u8, must be zero |
| 16,20,24 | complete gain triple f32 |

The triples are PID `(kp,ki,kd)`, LADRC `(b0,wc,wo)`, SMC `(kp,k_switch,phi)`. Current gains are shared by d/q controllers. The expected algorithm must match the currently selected algorithm and is never used as an algorithm selector.

GET command `0x1E`, exactly 10 bytes: boot_id u32 at 0, request_id u32 at 4, motor u8 at 8, loop u8 at 9. Request 0 reads current values and the latest accepted receipt for this axis/loop. Nonzero requests must match that retained receipt; otherwise NAK NOT_FOUND. GET remains available while stopped, busy or faulted.

SET and GET return STATUS `0x91`, exactly 56 bytes, or the existing NAK codes:

| Offset | Field |
| --- | --- |
| 0,4,8 | boot_id, request_id, expected_revision u32 |
| 12,16,20 | applied_revision, current_revision, applied_sample_count u32 |
| 24,25,26,27 | motor, loop, current_algo, request_state u8 |
| 28,29,30,31 | reason, flags, requested_algo, reserved=0 u8 |
| 32,36,40 | original requested gain triple f32 |
| 44,48,52 | current gain triple for current_algo f32 |

States are NONE=0, QUEUED=1, APPLIED=2, REJECTED=3, CANCELLED=4. Reasons use the existing `MOTOR_REASON_*` enum in motor_jobs.h. Flags: bit0 ACTIVE (loop currently executes on an enabled, nonfaulted running axis), bit1 UNCHANGED (applied write made no numeric change), bit2 CURRENT_MATCHES (APPLIED receipt's algorithm and values match the current snapshot). No receipt produces zero request metadata, with valid current values.

## Commit, cancellation and readback

SET validates the complete candidate in task context and queues one immutable triple. One global pending slot serializes the global configuration revision. A successful SET response normally means QUEUED, not applied. At the next accepted ADC control boundary, state, revision, freshness and algorithm are checked again; only gain fields change. A changed commit increments global RAM revision once; a no-op is APPLIED with UNCHANGED and no revision increment. Both record the ADC sample count. Values remain in RAM until an explicit stopped SAVE. Existing persistence schema 2 stores these same fields.

The most recent accepted receipt is retained per axis/loop. An exact duplicate request ID and original body returns current status without queueing or applying again, including after STOP/configuration changes. Reusing a retained ID with different content, axis or loop is BAD_VALUE. Receipt retention is bounded: a later accepted request for that axis/loop replaces it, and reboot discards all receipts. Hosts must not treat an evicted receipt as proof of failure or automatically replay SET.

Lost SET responses are resolved with GET. An APPLIED receipt proves the operation committed at the recorded revision/sample; later configurations can change the current values. Hosts compare boot/request/axis/loop, requested algorithm/values, state and current readback before marking the edited group applied. APPLIED does not prove persistent storage, physical stability, or that a subsequent fault did not stop output.

Any STOP cancels the global pending request before queueing STOP. Shared emergency shutdown closes hardware gates first and cancels pending intent even if ADC no longer runs. Requests older than 2 ms are cancelled at application rather than replayed after a delayed sample. Existing ADC/bus freshness protection also cancels through shared emergency shutdown. Cancelled/rejected requests do not change gains or revision. Runtime gain work does not set `isr_command_ran` and does not receive the existing command-path ISR deadline exemption.

## Eligibility and numeric limits

Board must be ready, ADC/bus fresh (existing 2 ms window), no shared/axis fault, maintenance, tuning/identification or feedback transaction. Every axis must be STOPPED or RUNNING; every command mailbox must be empty. Stopped axes must have output and timer gate flags off. While a gain request is pending, configuration, jobs, feedback transactions, impedance SET, sensorless START and non-STOP commands reject BUSY. Pure sensorless RUNNING tuning is unsupported; STOPPED configuration remains supported.

In RUNNING state only executing loops can be changed: current in all modes; speed in SPEED/POSITION; position in POSITION. Impedance bypasses speed/position controllers, so only current gains are eligible. Its mechanical stiffness/damping continue using the existing impedance command. STOPPED supports all three controller groups.

All values must be finite. kp/ki: [0,1000]; kd/k_switch: [0,1e6]; b0/phi: [1e-4,1e6]; wc/wo: [0.1,1e5]. The current loop must retain positive kp or ki for PID, and positive kp or k_switch for SMC. LADRC wc*dt and wo*dt must each be <=0.5, with actual dt=current_period for current and current_period*speed_divider for outer loops. A full candidate config check still applies before publication.

## State retention and limitations

Gain application preserves PID integral/measurement history, LADRC z1/z2/u_prev, outer-loop divider phase, targets, impedance target, position continuity, feedback observer/sensorless state and previous output telemetry. It never calls foc_apply_config or resets controllers. The next scheduled control calculation uses the new gains; a dormant outer loop is not executed early. Preserving state does not guarantee zero output step. Large changes, particularly b0/wc or SMC gains, may produce saturation, transient motion or faults. Numeric checks and offline models do not prove stability on an arbitrary motor, nor establish actual interrupt timing. No automatic gain ramp, retry, restart, flash write or algorithm switch is performed.

Offline coverage is recorded in the accompanying implementation plan. Source boundaries: Board/Inc/motor_runtime_gains.h; Board/Src/motor_board.c; App/Inc/motor_protocol.h and App/Src/motor_protocol.c; ../foc_lib/include/foc.h and src/foc.c.
