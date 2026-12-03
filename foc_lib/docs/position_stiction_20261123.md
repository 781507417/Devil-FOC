# Small-position/static-friction diagnostic, 2026-11-23

This is a separate hypothesis test prompted by the report that both the UI angle
and physical pointer retained several degrees of error, including small moves
from STOP. The earlier 20-degree electrical model has no static sticking zone
and does not resolve that symptom. No device was accessed and no production
firmware or gains were changed by this diagnostic.

## Model and scope

`tests/test_position_stiction.c` calls the production `foc_step` and position,
speed, and current PID code. A deliberately simplified first-order Iq actuator
tracks the previous q-current target with a 1 ms time constant. **PWM voltage
does not drive this plant.** Thus this test cannot assess electrical stability,
voltage saturation, current-loop tuning, measured noise, or actual motor torque.
It is an isolated test of outer-loop integration, static sticking, and history.

The encoder is ideal and updated every 50 us. The synthetic current ADC uses
0.0001 A/count and no noise; this is not the measured board's resolution/noise.
Current PI is 0.6 / 25 in both profiles, with a 1 A current limit, 5 rad/s speed
limit and 1 ms outer-loop period. Mechanical acceleration is assumed to be
600 rad/s²/A and viscous drag 10/s; neither value identifies the real motor.

At rest, the plant sticks exactly while absolute Iq is at or below the assumed
static threshold. Above it, motion starts against kinetic friction equal to
0.6 times that threshold. At a zero-speed crossing, it sticks again when the
available current cannot overcome static friction. Thresholds are 0, 0.02,
0.1 and 0.2 A equivalent. No Kt, physical friction torque, or inertia is inferred.

The 144 cases cover two existing gain sets, ±1°/3°/5°, four thresholds and three
histories, observed for 12 s per small step:

| Profile | Speed PI | Position P |
| --- | --- | --- |
| Default outer gains | 0.02 / 0.2 | 5 |
| Previously tested outer gains | 0.4 / 2 | 10 |

Histories are cold start from STOP; ±90° then return, 2 s per leg, preserving
controller state; and the same preceding motion followed by STOP, passive
settling and restart. Each small target is relative to the actual position at
that point, and preceding motion error is separately reported. No gain search
was performed.

## Results and interpretation

The table gives cold positive moves with a **hypothetical 0.1 A static threshold**.
First motion means at least 0.05° displacement; errors are at exactly 12 s and
must not be called steady-state errors.

| Step | Default first motion | Default 12 s error | Previously tested first motion | Previously tested 12 s error |
| --- | ---: | ---: | ---: | ---: |
| 1° | 5.6385 s | −4.3085° | 0.0986 s | 0.0000022° |
| 3° | 1.8191 s | −1.5222° | 0.00615 s | 0.0000067° |
| 5° | 1.05515 s | −3.9011° | 0.00445 s | 0.0000044° |

The default 1° case has no motion during the first 5 s, then breaks away and
undergoes stick-slip. Its last second is stationary at −4.3085°, but the speed
integral continues changing from approximately +0.05144 A to −0.02338 A in the
200 Hz trace. This is a finite-window sticking interval, **not a demonstrated
permanent static error or a stopped integrator**. With no static friction,
the same default profile enters the final ±0.1° interval at 0.37105 s.

At the 0.02 A hypothesis, the default cold 1° case has a last-second error range
of −0.7802° to +0.7987°, peak speed 0.16364 rad/s and static sticking fraction
71.015%. At 0.2 A, first motion is delayed to 11.3662 s, the 12 s error is
−11.6684°, and the last second spans −11.6684° to +1° with peak speed 1.5051 rad/s.
An endpoint alone conceals that motion. The previously tested profile's cold
1°/0.2 A case first moves at 0.3806 s and ends at −0.02006°; finite-time
sticking can still occur with those gains.

The final continuous ±0.1° interval must last at least 0.2 s and persist through
the end of the observation. This finite-window criterion is met in 26/72
default-profile cases and 72/72 previously-tested-profile cases. It is not a
claim of asymptotic stability or a hardware acceptance result.

| History | Default meeting criterion | Previously tested meeting criterion |
| --- | ---: | ---: |
| Cold start | 8/24 | 24/24 |
| Prior movement, controller state retained | 10/24 | 24/24 |
| Prior movement then STOP/restart | 8/24 | 24/24 |

History matters: for positive 1° at the 0.1 A hypothesis, default first motion
is 5.6385 s cold, 7.5705 s with retained state, and 5.6385 s after STOP. The hot
case starts with speed integral −0.03372 A. The previously tested profile gives
0.0986 / 0.2705 / 0.0986 s respectively. STOP clears both outer integrals in the
production code; it removes history but does not remove the weak-gain delay
under this friction hypothesis.

Every small-step scenario has zero occupancy at |q target| ≥ 0.999 A and zero
occupancy at |speed integral| ≥ 0.999 A. These distinguish requested-current
clipping from integral-state saturation; neither metric measures phase-current
overcurrent. The preceding ±90° movements are not included in those occupancy
statistics. Reported final position integrals are zero in all cases with Ki zero.

The results support checking actual runtime/Flash gains, integral evolution,
breakaway delay and reversal history when hardware returns. They do not prove
that actual static friction is 0.1 A or that changing gains will resolve the
reported symptom. Ideal encoder feedback, absent noise and an imposed current
actuator can substantially overstate real-world precision. Compliant position
control uses a different direct current law; its better observed behavior does
not validate these assumed mechanical parameters.

## Verification and reproduction

From the `foc_lib` directory:

```powershell
& 'devil_foc_tool/.conda/python.exe' tools/position_stiction_probe.py --output .build/position_stiction_20261123
```

Fresh full run: 144 scenarios completed in 62.94 s. GCC uses
`-std=c99 -O2 -Wall -Wextra -Werror -pedantic`. Mechanical invariants cover
subthreshold sticking, positive breakaway, passive stopping and negative
breakaway. Additional production-code checks cover STOP disabled/zero PWM,
cleared outer integrals, and injected NaN current-integral fault causing
numeric-fault latching and disabled/zero PWM. All 144 motion scenarios separately
remain finite and fault-free. The repeated first
case matches exactly; opposite-direction endpoint differences are below 0.05°
(maximum 0.02053223°). This checks gross fixture symmetry and does not imply
trajectory identity in sensitive stick-slip cases.

Output includes the complete input list, 144 JSON records, a provenance report
and 12 selected 200 Hz CSV traces in `.build/position_stiction_20261123/`.
Report source hashes were freshly checked against the current files.

- Report SHA256: `4d31c9e2598e2485087cb3ac11ece8fa8710038ee9f782b245b9d70593358852`
- Executable SHA256: `7e5d78d21b7fb3cd42bd7c908bc10d053f9cc5e9bc39bb15dec4d53c4c491226`

The prior full-FOC v3 files and data were not changed by this diagnostic.
