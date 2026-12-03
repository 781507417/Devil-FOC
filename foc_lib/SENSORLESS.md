# Portable medium/high-speed sensorless control

`foc_observer.h/.c` implement selected SMO+PLL or bounded nonlinear flux+PLL;
`foc_sensorless.h/.c` own the explicit startup/transfer/loss state machine.
Both are C99 without hardware dependencies, allocation, or encoder inputs.
The default feedback source remains encoder and the per-phase Rs/Ls/flux model
is deliberately unconfigured. A complete validated model is required for either
observation or sensorless drive. Salient-machine compensation, HFI, flying start,
zero-speed holding and absolute sensorless position are outside this module.

The 30 named float members in `foc_feedback_config_t` follow the approved config
block order. Its typed C enums/padding are not a wire format: serialize each
member explicitly after the eight-byte version/source/algorithm/length header.
`foc_config_valid()` cross-checks the model, discretization, existing limits,
startup speeds, gains and timing, also when legacy limits/periods change.

After a stopped configuration apply, use the explicit
`foc_start_sensorless(m, mode, target, direction, auto_calibrate)` action. It
accepts current/speed only; direction is +1/-1 in electrical phase order and
does not use encoder direction. A successful call accepts the request without
enabling the bridge. Calibration, if authorized and necessary, preserves this
request and continues into ALIGN; STOP cancels continuation. A new start assumes
a stationary rotor. Alignment current establishment alone cannot prove rotor
position: subsequent observed quality gates decide takeover or timeout.

Before every accepted running sample call `foc_feed_applied_voltage()` with the
ideal inverter average alpha/beta voltage over the interval ending at that
sample. Use the final applied PWM history, including clipping/quantization and
enable timing; requested d/q voltages are unsuitable. Set `saturated` when final
hardware clipping occurred in either contributing half interval; this is ORed
with library circle saturation in the common quality window. Epochs advance by exactly
one modulo uint32. `WARMUP` is tolerated only for the first few ALIGN samples;
missing/repeated/skipped/invalid history then requests immediate drive shutdown
in sensorless mode. Shadow mode invalidates the estimate while encoder control
continues. The board retains responsibility for deadline and gate enforcement.

Raw calibrated alpha/beta currents enter the observer before the optional control
current filter. The current residual predicts the new current using *previous*
measured current and estimated EMF. Direction capture uses normalized vector
rotation over a 20 ms window, including motion and sign-consistency tests; q
current sign and encoder speed do not determine estimator direction. A positive
PLL vector dot product rejects pi equilibria. Only the selected estimator runs.
The fast path uses the port sincos callback, a bounded phase-angle approximation,
precomputed discrete R-L/filter/PLL constants and atan2 only on acquisition.

ALIGN changes coordinates into signed q current without changing the physical
alpha/beta alignment vector. I/f acceleration stops at takeover speed. QUALIFY
requires uninterrupted gates; BLEND maintains them, limits angle/current slew,
and presets the speed regulator using the projected I/f torque current. Speed
mode holds takeover speed through BLEND and applies the requested target after
CLOSED. Current mode preserves the I/f rotor-q torque projection through BLEND
without depending on any speed-loop gains. The retained output is separate from the slew-limited
current, and LADRC observes the released current. CLOSED uses observation quality
without a stale I/f comparison. Shared protection or invalid/numeric input is
immediate; soft loss uses the configured debounce. No automatic retry/fallback
occurs. Zero speed stops, reverse online speed and position/torque are rejected,
and opposite q current is allowed only after CLOSED for braking.

`foc_get_feedback_status()` returns a finite snapshot with explicit validity,
lock, phase, reason, startup sequence and reference-valid flags. Encoder reference
errors exist only in shadow mode with a valid encoder zero; they never feed the
observer. The reported sensorless mechanical angle integrates relative motion
after takeover and has no absolute position meaning. `foc_sample_t` stays binary
and source compatible with the prior four-member sample interface.

## Reproducible offline verification

Run `tests/run_host_tests.ps1 -Compiler <gcc-path>` using its absolute path.
It compiles with C99, optimization, pedantic warnings and warnings-as-errors,
runs the original 15 suites/27 algorithm triples and the new regressions, then
writes every plant metric to `.build/sensorless_metrics.txt`.

The independent plant integrates the alpha/beta PMSM electrical equations,
mechanical torque, inertia, load and friction using double precision midpoint
integration at ten times the control frequency. Only terminal current ADC codes
and applied voltage feed production FOC; no true rotor angle/speed enters any
estimator or production control. Nominal model: Rs=.5 ohm, Ls=1 mH, flux=.01 Wb,
7 pole pairs, J=.0004 kg m², damping=.0006 Nm/(rad/s), load=.02 Nm, bus=24 V.
Meaningful gains are specified for each current/speed PID/LADRC/SMC combination.
Startup uses 1.5 s alignment and .4 s continuous qualification for this mechanical
model; these are simulation settings, not recommended motor defaults.

Coverage includes both algorithms/directions, all 3 current algorithms and all
3x3 speed/current combinations, independent signed-direction reversal, pi
equilibrium rejection, 30 mA measurement noise, numeric/model invalidity,
configuration/start boundaries, calibration/STOP continuation, STOP and immediate
shared faults in each driven phase, model mismatch, ADC quantization/offset/noise,
bus/load steps, inverter voltage error, stall, unobservable models and multiple
initial angles/small initial speed. Every valid CLOSED estimate is checked against
the independent plant to exclude a wrong-angle lock. Invalid estimates during the
configured soft-loss debounce are not certified as locked measurements. Some heavily loaded initial
angles are outside the alignment capture range: they must explicitly time out
with zero false lock, rather than be reported as successful startups.

For each accepted nominal scenario the final uninterrupted one-second window
must have angle RMS <=.10 rad, P95 <=.20 rad and speed RMS relative error <=5%.
Peak current/voltage and maximum takeover angle step are recorded. The stall
tests enforce shutdown within loss debounce plus one sample once a quality gate
fails; injected driver faults shut down in one accepted sample. Host simulation
does not prove actual ADC polarity/resolution, inverter voltage accuracy, ISR
deadlines, motor/load capture range or hardware stability. Those require measured
hardware evidence; no serial device is opened by these tests.

Verified capture on 2026-11-19: original 15 suites/27 triples passed, focused
sensorless regressions passed, and all 128 coupled plant cases passed. Across
the 48 nominal controller/observer/direction cases the worst one-second angle
RMS was .04697 rad, P95 .07840 rad and speed RMS relative error 3.197%; startup
reached CLOSED at 2.850 s. Largest recorded phase current was 1.105 A and
voltage-vector magnitude 3.391 V, below the configured limits. The largest
BLEND/CLOSED sample-to-sample control angle step across these runs was .01582
rad (including normal closed-loop rotation). The fresh raw execution capture
is retained in `SENSORLESS_RESULTS.txt`; rerunning regenerates the build-directory
capture. The 128 cases include 40 phase STOP/hard-fault cases and eight explicit
zero-speed-gain/current-mode and final-hardware-clipping guards.
