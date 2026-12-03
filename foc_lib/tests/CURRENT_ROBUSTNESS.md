# Current-controller offline regression (2026-11-23)

Run `./tests/run_current_robustness_tests.ps1` with GCC. The parent test runner also calls it. This opens no port and uses no physical device. It links production `foc.c`, `foc_ctrl.c`, observer and sensorless code; the RL experiment calls the actual `foc_ctrl_step`.

## Product changes under test

- Current LADRC defaults: `b0=20000, wc=300, wo=900`.
- Current SMC defaults: `k_switch=0.02, phi=0.3`. The shared PID/SMC `kp` default remains **0.5**. No PID numeric defaults or positive-Ki calculation order changed.
- Ki=0 disables the integral contribution on the next valid PID tick. Neither scalar saturation nor the dq voltage circle may create a hidden integral for P/PD control. Corrupted NaN/Inf integral state still propagates to the existing numeric fault handling; it is not silently erased.
- Runtime `Ki>0 -> 0` retains the gain-transaction protocol but clears the old integral when the next controller step executes. This can change output; it is an explicit consequence of disabling integral action.

These LADRC/SMC values are **offline candidates, not motor identification or live tuning results**. `b0=20000` nominally means `L=50 uH`; the real motor's inductance remains unmeasured. Existing Flash/host profiles containing old values are not migrated by changing C defaults.

The retained test logs `current_robustness_pid_red.log` and `current_robustness_both_red.log` show failures before the product changes:

- Ki=0 P10: after a -0.7-rad-equivalent saturating error, +0.1 error gave 1.4 instead of 1.0; zero error retained bias.
- Runtime current Ki25->0: the next tick still included a 0.0025 V stored integral.
- Voltage-circle clipping created Ki=0 integral state.
- Old current LADRC100/1000/5000: on the PID-compatible R0.1/L100uH/one-period-delay counterexample, peak modeled current was 9.50094 A, tail standard deviation 5.23518 A and voltage saturation fraction 0.974.
- Old SMC defaults on the same example: peak 2.14703 A, tail standard deviation 1.19876 A.

After the changes, the same LADRC/SMC counterexample peaks are 0.268682/0.262950 A, with no voltage saturation. The SMC mean error is 0.03 A; this is reported rather than described as PID accuracy.

## Explicit model and scope

The current-only model is locked-rotor, one dq axis. It is not a complete inverter or rotating PMSM simulation. The test supplies an exact continuous RL evolution between command events, with 20 kHz float32 production controller steps and alpha0.2 measurement filtering.

The 1728-scenario grid is the Cartesian product of:

| Variable | Values |
|---|---|
| Resistance (ohm) | 0.05, 0.1, 0.2, 0.3 |
| Inductance (uH) | 20, 50, 100, 200, 500, 1000 |
| Command hold delay (periods) | 0, 0.5, 1, 1.5, 2, 2.5 |
| Electrical angle | 0, pi/2 |
| Measurement case | exact, ADC quantization, ADC quantization plus correlated noise |
| Target polarity | +0.2 A, -0.2 A |

The target changes at 5 ms. A 0.01 V independent disturbance is present from 60 to 120 ms. Each run lasts 200 ms; tail statistics cover the final 50 ms. Fractional delay advances the plant under the old voltage first, then the new voltage, using two exact RL intervals; **both endpoints contribute to peak current**. Earlier `current_candidate_*.csv` exploration files used average voltage over fractional holds and are superseded by the final `current_robustness*matrix.csv` files.

ADC scale 0.0805860683 A/count and B/C offsets 1988.380249/2020.519043 come from the prior board record. Injected B/C noise standard deviations are 0.136/0.151 A with correlation 0.825, matching its approximate amplitude/correlation. The deterministic noise generator does **not** reproduce the unknown 20 kHz hardware spectrum. A fixed angle makes phase filtering and the dq projection commute; rotating-current cross-coupling is outside this model.

Voltage command clipping is +/-4.5 V. The controller-only experiment continues even when its modeled current exceeds the physical protection threshold so the instability remains measurable. It does not simulate the actual phase-current fault latch, and its over-threshold time must not be called the board's trip time.

## Metrics and final results

`stable` is an experimental bounded-response label: finite values, peak current <1 A, tail standard deviation <0.15 A, voltage saturation fraction <0.001. It is **not proof of asymptotic stability**. `tracking` separately requires tail mean error <0.04 A. `pass` requires both. The criteria apply only to this 0.2 A / 200 ms experiment.

Each final CSV records all 1728 scenarios for all three controllers, including rejected PID cases. The measured PID reference is 0.6/25/0. Its full acceptance domain has 1606 scenarios; 122 fail at least one criterion and are retained in the files.

| Controller on the 1606-case PID acceptance domain | Bounded response | Tracking | Combined | Worst peak / mean error |
|---|---:|---:|---:|---|
| LADRC20000/300/900 | 1606 | 1606 | 1606 | 0.35434 A / 0.035989 A |
| SMC kp0.5, k_switch0.02, phi0.3 | 1606 | 801 | 801 | 0.673883 A / 0.095380 A |
| SMC with the user's previous kp0.6 retained | 1564 | 850 | 811 | 2.89543 A / 0.080082 A |

The third row deliberately checks the shared-Kp pitfall. Keeping the user's PID Kp0.6 while adding a positive SMC switching slope can destabilize cases where PID still meets the experiment's thresholds. The conservative SMC trial therefore needs **explicit Kp0.5**, while switching back to the measured PID profile restores Kp0.6 and Ki25. A profile must not silently imply both controllers use identical Kp.

SMC has no integrator or disturbance observer. Its static errors are real limitations of this implementation and coarse measurement, not failures to be hidden by loosening the tracking threshold. The test enforces the representative SMC instability regression, but the matrix reports its tracking failures without claiming universal acceptance.

The complete uncertainty grid also includes cases where PID itself fails; these are reported, not silently removed. Successful LADRC behavior in this finite set does not establish validity for arbitrary inductance, delays, voltage, speed, or load.

Final artifacts in `.build/`:

- `current_robustness_matrix.csv` and `current_robustness.log`: production defaults, SMC Kp0.5.
- `current_robustness_measured_smc_matrix.csv` and corresponding log: SMC Kp0.6 retained.
- `current_robustness_summary.json`: counts and extreme metrics for the complete and PID-compatible domains.
- `offline_algorithms_core_regression.log`: full legacy core regression plus the new runner, completed successfully after preserving the nonfinite-state fault check.

The full FOC/SVPWM/encoder and 27-combination plant experiments are separate evidence. No hand feel, hardware current spectrum, real PWM deadline or motor stability claim is made by this runner.
