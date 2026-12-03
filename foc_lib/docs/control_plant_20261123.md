# Full FOC offline robustness bank (2026-11-23)

This experiment executes production `foc_step`, d/q controllers, voltage-circle
limiting and SVPWM against an independent alpha/beta electrical model. It never
enumerates or opens a device and is intentionally separate from live probes and
the existing regression runner.

It is **not motor parameter identification or a hardware stability certificate**.
The previous 1 kHz host snapshots do not resolve the 20 kHz electrical transient;
R/L, acceleration per ampere, drag, equivalent load and back-EMF coefficients are
declared hypotheses. Kt and inertia are not invented or written to firmware.

## Reproduce

From `foc_lib`, use the existing host Python installation and GCC:

```powershell
& 'devil_foc_tool/.conda/python.exe' tools/control_plant_sweep.py --output .build/control_plant_final_v3_20261123
```

`--quick` limits outer-loop selection to one model and runs the 27 position/9 speed
combinations on two models. It still runs the locked-rotor electrical grid. Full
mode selects outer candidates on four models and evaluates the matrix on all
21 models. `--current-ladrc B0 WC WO` and `--current-smc KSWITCH PHI` override only
the explicit current-loop experiment values; no firmware or device is modified.

The tool compiles with `-Wall -Wextra -Werror -pedantic`, writes every input row,
raw JSONL result, a source/header/tool SHA256 manifest, and an expanded
`report.json`. It repeats an identical seeded input and verifies identical numeric
output. A simulated control failure remains in the report. The process returns
failure only for harness/setup/output/STOP problems; therefore exit code zero
must not be interpreted as all controller combinations passing.

## Model and provenance

Measured constraints come from the 2026-11-22 COM11 records, extracted by the host
`analyze_algorithm_evidence.py` into
`offline_algorithms_20261123/measured_evidence.json`:

- 20 kHz control, approximately 12 V bus, current scale 0.080586 A/count.
- Correlated B/C noise: sigma 0.1363/0.1512 A and correlation 0.8252, applied before
  12-bit quantization, Clarke and Park transforms. This is slightly conservative
  because the recorded standard deviation already includes ADC quantization.
- Current filter alpha 0.2; speed estimator filter alpha 0.2.
- Current PID 0.6/25/0, speed PID 0.4/2/0, position PID 10/0/0.
- Iq target limit 1 A, phase overcurrent 8 A, target speed limit 5 rad/s.

The model hypotheses are explicit in every result:

- R=0.05/0.12/0.3 ohm, L=20/50/200/1000 uH; a separate legacy-parameter case
  uses R=1 ohm, L=10 mH. These are uncertainty sweeps, not identified bounds.
- The alpha/beta R-L integration uses analytic electrical decay and four
  substeps per half-period. The first half-period uses the previously active PWM;
  the second half uses the newly selected PWM. Extra delay is 0, 1 or 2 complete
  periods. Actual duty is quantized to 4200 timer counts. Peaks and nonfinite
  values are checked inside every substep, rather than only at sample boundaries.
- Mechanical acceleration is `gain * (Iq - load_equivalent_A) - drag * speed`.
  Gains 100/600/2000 rad/s²/A, smooth Coulomb friction, an angle harmonic and an
  added 0.05 A-equivalent load at 0.7 s are stress assumptions. The legacy
  electro-mechanical parameter case uses gain 10. No Nm, Kt or inertia is inferred.
- Encoder positions are quantized to 16384 counts, with assumed 0.00065 rad angle
  noise; speed derives from angle differences and alpha 0.2 filtering. Updates
  are 1/2 ms, with 10 ms as an explicit stress case. Encoder freshness timeout is
  relaxed in this harness to evaluate that delayed feedback; this does not assert
  that production firmware accepts a 10 ms encoder stream.
- Seeded noise uses a common B/C component and independent components. Most cases
  redraw each current period; a four-tick sample-held case and doubled noise are
  separate stresses. The real 20 kHz noise spectrum was not measured.
- Electrical-grid cases lock the rotor, so current tracking is evaluated without
  the confounding free acceleration of constant-current control. Matrix speed
  and position cases include mechanical motion, back-EMF and feedback delay.

There is no model fit that forces the hypotheses to reproduce every PID trace.
The PID failure domain is retained and must accompany interpretations of LADRC
and SMC outcomes. In particular, a model where the measured PID fails cannot be
silently discarded or reported as confirmed real-motor behavior.

## Scenarios and criteria

Each electrical case commands +0.2 then -0.2 A over 1 s. Each speed case commands
+3 then -3 rad/s over 3 s. Each normal position case commands anchor+0.35 rad and
then returns to the anchor over 3 s. The `large_position_reversal` case changes
from anchor+0.35 to anchor-0.35, explicitly exercising a 0.7 rad hot reversal and
position-output saturation. The initial angle varies in a separate case.

Every position model runs all 27 current/speed/position algorithm combinations.
Speed mode runs the nine active current/speed combinations; repeating inactive
position choices would add no coverage. The electrical grid runs 36 R/L/delay
combinations for each current algorithm.
Another 36 SMC cases explicitly retain the original shared PID Kp=0.6 as a
pressure comparison. The selected SMC current Kp is 0.5, separately from the
measured PID Kp=0.6; switching algorithms requires changing this shared field.

`bounded` means the finite run completed without core faults/nonfinite state,
physical phase current stayed within 10 A and speed within 30 rad/s, and STOP
disabled PWM. It does **not** establish asymptotic stability, a stability margin,
or absence of sustained oscillation. Tail standard deviations and limit occupancy
are retained so a bounded oscillation is visible.

The last 0.3 s of each direction is evaluated separately. `tail_rmse` and
`tail_abs_bias` use the worst of the two directions; positive and negative static
errors cannot cancel. Tracking additionally requires:

| Mode | Worst tail RMSE | Worst absolute tail bias |
|---|---:|---:|
| Current | <0.08 A | <0.04 A |
| Speed | <0.6 rad/s | <0.15 rad/s |
| Position | <0.03 rad | <0.01 rad |

These are declared screening criteria, not a claim of motor specification.
Physical output is used for tracking, while measured Iq tracking is reported
separately. SMC without an integrator can be bounded yet fail the static-error
criterion; that is an expected tradeoff, not hidden by increasing tolerance.

`circle_limit_fraction` counts only production d/q vector-circle scaling.
`voltage_envelope_fraction` separately counts final d/q vectors at or above 99.9%
of the voltage envelope, including single-axis rails. Neither is a measured
hardware clipping probability. Directional tail current-limit, circle-limit and
voltage-envelope fractions are retained separately.

## Outputs

The final machine-readable record is
`../.build/control_plant_final_v3_20261123/report.json`. Its `selected_outer` values
are research candidates selected by bounded completion, then tracking pass count,
then mean worst-direction tail RMSE on the candidate models. A candidate remains
a research candidate when it misses precision on any stress case; selection does
not authorize hardware deployment.
LADRC speed candidates are compared jointly across all three selected current
algorithms and four representative models (108 cases); speed SMC candidates use
the measured PID inner loop (16 cases). LADRC position candidates then use all
three current algorithms with both PID and the selected LADRC speed loop (72
cases); position SMC candidates use PID inner loops (16 cases). This gives 212
candidate runs. The 27-way matrix then checks combinations without silently
retuning each pair. No single outer candidate is claimed universally valid for
all models. Failed runs that never reach a tail window carry zero tail sample
counts; their numeric zero tail placeholders are not precision data.

Initial exploratory runs are preserved under `control_plant_smoke_20261123` and
`control_plant_smoke_v2_20261123`. They predate final metric corrections and/or
the production Ki=0 PID anti-windup fix; they are not final acceptance evidence.
`control_plant_final_20261123` preserves the earlier complete matrix using
current SMC Kp=0.6. The v2 report first introduced the Kp=0.5 candidate.
The v2 record used PID-inner-only outer selection; v3 contains the joint selection
and is the final record. Older outputs remain as explicit before/after evidence.

## Final v3 results

The warning-clean build and all fixture/STOP/determinism checks completed. Source
hashes were rechecked after the full run and matched the compiled provenance.

| Current algorithm | Matrix bounded / total | Matrix tracking / total | Locked-rotor electrical bounded / 36 | Electrical tracking / 36 |
|---|---:|---:|---:|---:|
| PID 0.6/25 | 240/252 | 154/252 | 34/36 | 30/36 |
| LADRC 20000/300/900 | 252/252 | 140/252 | 36/36 | 36/36 |
| SMC 0.5/0.02/0.3 | 252/252 | 157/252 | 35/36 | 18/36 |

Overall matrix: **744/756 bounded, 451/756 tracking**. The additional 36
SMC-Kp0.6 electrical pressure cases are retained separately. They must not be
mixed into the selected SMC profile's denominator.

All 12 matrix core faults occur with PID current control in the combined
`fast_delay_2` hypothesis (20 uH, acceleration gain 2000, two extra PWM periods,
2 ms encoder). The electrical grid also contains PID failures; selected SMC
still faults for R=0.05 ohm, L=20 uH, two extra PWM periods. That SMC case reaches
about 9.63 A physical phase peak before raw-current protection latches. These
remain outside any claimed successful operating domain. Even fault-free SMC
cases often miss the current static-error criterion.

Selected outer research candidates:

| Loop/algorithm | Values |
|---|---|
| Speed LADRC | b0=300, wc=40, wo=120 |
| Speed SMC | Kp=0.4, k_switch=0.1, phi=0.5 |
| Position LADRC | b0=1, wc=5, wo=15 |
| Position SMC | Kp=10, k_switch=0.05, phi=0.1 |

Joint position selection prefers 1/5/15: it and 1/8/24 both pass tracking in
21/24 representative conditions, while their average worst-direction tail RMSE
is 0.00916 versus 0.01582 rad. This is a tradeoff, not a universal improvement:
the complete v2 matrix had 458 tracking passes versus v3's 451. All raw rows are
retained so the changed failure domains can be inspected.

The nominal all-LADRC position case has worst tail RMSE 0.00838 rad. The nominal
LADRC-current/LADRC-speed case still has 0.842 rad/s tail RMSE and **does not pass
tracking**. A controlled diagnostic removing only the assumed angle load changes
that speed RMSE to 0.0618 rad/s; the large ripple therefore must not be presented
as evidence of spontaneous runaway. Lowering speed bandwidth in the joint sweep
did not remove the loaded-case ripple. Extra observer/control-bandwidth probes
made no substantial improvement, so higher gains were not selected to conceal
this limitation. Diagnostic inputs/results are preserved under
`../.build/control_plant_speed_bandwidth_20261123/`.

The model uses smooth tanh friction with zero friction at exactly zero speed;
it **does not model a true sticking/static-friction region**. Its 20-degree steps
cannot establish that the user's separate 1–5-degree-from-STOP position residual
is fixed. That symptom requires a separate sticking/breakaway experiment with
default versus measured speed-loop gains and cold-start controller states.

Final report SHA256:
`C8B6FC2CE94D04F4EBFF708343F7D11F7715AE5EF809E65189F219FD864D6D1E`.
Executable SHA256:
`32007B9BAA133B6085703732A4608D8E0C9089C0BBDCE8F8DEE617FDCBF9D6F5`.
