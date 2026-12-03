/* Offline RL counterexamples for current-loop parameter selection.
 *
 * This is a locked-rotor, single dq-axis model using the production controller.
 * Rs/Ls are an explicit uncertainty grid, NOT parameters identified from the
 * 1 kHz host snapshots. The complete FOC/PWM/encoder model is a separate test.
 * Measurement generation includes correlated B/C noise and ADC quantization;
 * fixed electrical angles cover both quiet and noisy dq projections.
 */
#include "foc.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DT (0.00005)
#define STEPS 4000U
#define TAIL 1000U
#define VOLTAGE_LIMIT (4.5f)
#define ADC_SCALE (0.08058606833219528)

typedef struct {
    double resistance, inductance, delay, angle;
    unsigned noise;
    int polarity;
} scenario_t;

typedef struct {
    double peak, mean, deviation, saturation, error;
    unsigned finite;
} metrics_t;

static unsigned failures;

static void check(int good, const char *message)
{
    if (!good) { fprintf(stderr, "FAIL: %s\n", message); ++failures; }
}

static uint32_t random_word(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    *state = x;
    return x;
}

static double noise_unit(uint32_t *state)
{
    /* Twelve uniforms: deterministic, zero-mean, variance approximately one.
     * This preserves reproducibility without library-dependent Gaussian RNGs.
     * It does not claim the recorded hardware spectrum is white or Gaussian.
     */
    unsigned j;
    double sum = 0.0;
    for (j = 0; j < 12U; ++j)
        sum += (double)(random_word(state) >> 8) / 16777216.0;
    return sum - 6.0;
}

static double quantized_current(double current, double offset)
{
    double adc = floor(offset + current / ADC_SCALE + 0.5);
    if (adc < 0.0) adc = 0.0;
    if (adc > 4095.0) adc = 4095.0;
    return (adc - offset) * ADC_SCALE;
}

static metrics_t simulate(const foc_ctrl_cfg_t *cfg, const scenario_t *s)
{
    foc_ctrl_t ctrl;
    metrics_t m = {0};
    uint32_t rng = 0x51B29A37U;
    const double sine = sin(s->angle), cosine = cos(s->angle);
    const unsigned whole_delay = (unsigned)s->delay;
    const double fraction = s->delay - whole_delay;
    double current = 0.0, measured = 0.0, history[4] = {0};
    double sum = 0.0, sum2 = 0.0;
    unsigned n, limited = 0;
    foc_ctrl_reset(&ctrl);
    m.finite = 1U;
    for (n = 0; n < STEPS; ++n) {
        const double target = n < 100U ? 0.0 : 0.2 * s->polarity;
        const double alpha = -current * sine, beta = current * cosine;
        double phase_b = -0.5 * alpha + 0.8660254037844386 * beta;
        double phase_c = -0.5 * alpha - 0.8660254037844386 * beta;
        double raw, emf;
        float u;
        unsigned j;
        if (s->noise == 2U) {
            double shared = noise_unit(&rng), independent = noise_unit(&rng);
            phase_b += 0.136 * shared;
            phase_c += 0.151 * (0.825 * shared + 0.5651327277728657 * independent);
        }
        if (s->noise != 0U) {
            phase_b = quantized_current(phase_b, 1988.380249);
            phase_c = quantized_current(phase_c, 2020.519043);
        }
        raw = (phase_b + phase_c) * sine +
              (phase_b - phase_c) * 0.5773502691896258 * cosine;
        measured += 0.2 * (raw - measured);
        u = foc_ctrl_step(&ctrl, cfg, (float)DT, (float)target,
                          (float)measured, -VOLTAGE_LIMIT, VOLTAGE_LIMIT);
        for (j = 3U; j > 0U; --j) history[j] = history[j - 1U];
        history[0] = u;
        /* Small unknown voltage disturbance, independent of target/controller. */
        emf = n >= 1200U && n < 2400U ? 0.01 : 0.0;
        /* A fractional hold is two ordered voltage intervals, not their mean.
         * Check both endpoints so half-cycle peaks cannot disappear in the
         * sample-boundary metric, especially for small L and alternating PWM.
         */
        if (fraction > 0.0) {
            double decay = exp(-s->resistance * DT * fraction / s->inductance);
            current = decay * current + (1.0 - decay) / s->resistance *
                      (history[whole_delay + 1U] - emf);
            if (fabs(current) > m.peak) m.peak = fabs(current);
        }
        {
            double decay = exp(-s->resistance * DT * (1.0 - fraction) / s->inductance);
            current = decay * current + (1.0 - decay) / s->resistance *
                      (history[whole_delay] - emf);
        }
        if (!isfinite(current) || !isfinite(u)) { m.finite = 0U; break; }
        if (fabs(current) > m.peak) m.peak = fabs(current);
        if (fabs(u) >= 0.999 * VOLTAGE_LIMIT) ++limited;
        if (n >= STEPS - TAIL) { sum += current; sum2 += current * current; }
    }
    m.mean = sum / TAIL;
    m.deviation = sqrt(fmax(0.0, sum2 / TAIL - m.mean * m.mean));
    m.saturation = (double)limited / STEPS;
    m.error = fabs(m.mean - 0.2 * s->polarity);
    return m;
}

static int stable(const metrics_t *m)
{
    /* Offline acceptance envelope for this 0.2 A, 0.2 s experiment only.
     * The 1 A bound is a modeled actual-current bound, not a fake Iq clamp.
     */
    return m->finite && m->peak < 1.0 && m->deviation < 0.15 &&
           m->saturation < 0.001;
}

static int acceptable(const metrics_t *m)
{
    return stable(m) && m->error < 0.04;
}

static foc_ctrl_cfg_t measured_pid(void)
{
    foc_config_t config;
    foc_default_config(&config);
    config.current_loop.algo = FOC_CTRL_PID;
    config.current_loop.kp = 0.6f;
    config.current_loop.ki = 25.0f;
    config.current_loop.kd = 0.0f;
    return config.current_loop;
}

static void no_pwm(void *context, float a, float b, float c)
{ (void)context; (void)a; (void)b; (void)c; }

static bool allow_enable(void *context, bool enabled)
{ (void)context; (void)enabled; return true; }

static void pure_p_regressions(void)
{
    foc_ctrl_cfg_t cfg = measured_pid();
    foc_ctrl_t ctrl;
    foc_config_t config;
    foc_motor_t motor;
    foc_port_t port;
    foc_sample_t sample;
    const float values[3] = {0.6f, 0.0f, 0.0f};
    float u;
    unsigned i;
    cfg.kp = 10.0f; cfg.ki = 0.0f;
    foc_ctrl_reset(&ctrl);
    (void)foc_ctrl_step(&ctrl, &cfg, 0.001f, -0.7f, 0.0f, -5.0f, 5.0f);
    u = foc_ctrl_step(&ctrl, &cfg, 0.001f, 0.1f, 0.0f, -5.0f, 5.0f);
    printf("Pure P after saturation: small-error output=%.9g integral=%.9g\n", u, ctrl.integral);
    check(u == 1.0f && ctrl.integral == 0.0f,
          "Ki=0 P output must remain Kp*error after saturation");
    u = foc_ctrl_step(&ctrl, &cfg, 0.001f, 0.0f, 0.0f, -5.0f, 5.0f);
    check(u == 0.0f && ctrl.integral == 0.0f,
          "Ki=0 zero error must not retain a back-calculation bias");

    foc_default_config(&config);
    config.current_loop = measured_pid();
    config.current_amp_per_count = 0.005f;
    config.overcurrent_a = 8.0f;
    memset(&port, 0, sizeof(port)); port.set_pwm = no_pwm; port.set_enabled = allow_enable;
    check(foc_init(&motor, &config, &port), "runtime-gain fixture init");
    /* Fixture supplies already calibrated/aligned metadata; no physical I/O. */
    motor.current_calibrated = motor.aligned = true;
    motor.offset_b = motor.offset_c = 2048.0f;
    memset(&sample, 0, sizeof(sample));
    sample.phase_b_adc = sample.phase_c_adc = 2048U;
    sample.bus_voltage_v = 12.0f;
    check(foc_update_encoder(&motor, 0.0f, 0.0f), "runtime-gain encoder fixture");
    check(foc_set_current(&motor, 0.2f) && foc_start(&motor), "runtime-gain fixture start");
    for (i = 0; i < 10U; ++i) {
        (void)foc_update_encoder(&motor, 0.0f, 0.0f);
        foc_step(&motor, &sample);
    }
    check(motor.q_ctrl.integral > 0.0f && motor.output_enabled,
          "PI fixture must establish nonzero integral before disabling Ki");
    check(foc_apply_runtime_gains(&motor, 0U, FOC_CTRL_PID, values),
          "running current gains must accept Ki=0");
    (void)foc_update_encoder(&motor, 0.0f, 0.0f);
    foc_step(&motor, &sample);
    printf("Runtime Ki off: voltage=%.9g integral=%.9g\n",
           motor.telemetry.q_voltage_v, motor.q_ctrl.integral);
    check(motor.q_ctrl.integral == 0.0f &&
          motor.telemetry.q_voltage_v == config.current_loop.kp * 0.2f,
          "disabling Ki at runtime must remove its stored contribution on the next tick");
    foc_stop(&motor);

    /* Both dq scalar outputs hit the circle, even though Ki is zero. */
    config.current_loop.kp = 100.0f; config.current_loop.ki = 0.0f;
    check(foc_init(&motor, &config, &port), "circle-clipping fixture init");
    motor.current_calibrated = motor.aligned = true;
    motor.offset_b = motor.offset_c = 2048.0f;
    sample.phase_b_adc = 1948U; sample.phase_c_adc = 1748U;
    check(foc_update_encoder(&motor, 0.0f, 0.0f), "circle fixture encoder");
    check(foc_set_current(&motor, 0.2f) && foc_start(&motor), "circle fixture start");
    foc_step(&motor, &sample);
    check(motor.telemetry.saturation_count > 0U, "fixture must reach the voltage circle");
    check(motor.d_ctrl.integral == 0.0f && motor.q_ctrl.integral == 0.0f,
          "voltage-circle clipping must not create hidden Ki=0 integrals");
    foc_stop(&motor);
}

static void minimal_regression(void)
{
    const scenario_t scenario = {0.1, 0.0001, 1.0, 0.0, 0U, 1};
    foc_config_t defaults;
    foc_ctrl_cfg_t pid = measured_pid(), ladrc, smc;
    metrics_t p, l, s;
    foc_default_config(&defaults);
    ladrc = defaults.current_loop;
    ladrc.algo = FOC_CTRL_LADRC;
    smc = defaults.current_loop;
    smc.algo = FOC_CTRL_SMC;
    p = simulate(&pid, &scenario);
    l = simulate(&ladrc, &scenario);
    s = simulate(&smc, &scenario);
    printf("Minimal PID peak=%.6g error=%.6g std=%.6g saturation=%.6g\n",
           p.peak, p.error, p.deviation, p.saturation);
    printf("Minimal default LADRC peak=%.6g error=%.6g std=%.6g saturation=%.6g\n",
           l.peak, l.error, l.deviation, l.saturation);
    printf("Minimal default SMC peak=%.6g error=%.6g std=%.6g saturation=%.6g\n",
           s.peak, s.error, s.deviation, s.saturation);
    check(acceptable(&p), "measured PID reference must pass the counterexample");
    check(acceptable(&l), "default LADRC must not rail or exceed 1 A on the PID-stable small-L counterexample");
    check(stable(&s), "default SMC must suppress the low-L oscillation without promising PID static accuracy");
}

static int matrix(const char *path, const foc_ctrl_cfg_t *ladrc,
                  const foc_ctrl_cfg_t *smc, int enforce)
{
    const double resistances[] = {0.05, 0.1, 0.2, 0.3};
    const double inductances[] = {0.00002, 0.00005, 0.0001, 0.0002, 0.0005, 0.001};
    const double delays[] = {0.0, 0.5, 1.0, 1.5, 2.0, 2.5};
    const double angles[] = {0.0, 1.5707963267948966};
    foc_ctrl_cfg_t pid = measured_pid();
    unsigned ri, li, di, noise, ai, sign;
    unsigned total = 0, reference_pass = 0, l_fail = 0, s_fail = 0;
    unsigned s_stable_fail = 0, s_tracking_fail = 0, nonfinite = 0;
    double worst_l_error = 0.0, worst_s_error = 0.0, worst_l_peak = 0.0, worst_s_peak = 0.0;
    FILE *out = fopen(path, "w");
    if (out == NULL) { fprintf(stderr, "Cannot write matrix: %s\n", path); return 1; }
    fprintf(out, "R_ohm,L_h,delay_periods,angle_rad,noise_case,polarity,pid_pass,algorithm,finite,stable,tracking,pass,peak_a,tail_mean_a,tail_std_a,tail_error_a,voltage_limit_fraction,kp,b0,wc,wo,k_switch,phi\n");
    for (ri = 0; ri < 4U; ++ri) for (li = 0; li < 6U; ++li)
    for (di = 0; di < 6U; ++di) for (noise = 0; noise < 3U; ++noise)
    for (ai = 0; ai < 2U; ++ai) for (sign = 0; sign < 2U; ++sign) {
        const scenario_t scenario = {resistances[ri], inductances[li], delays[di],
                                     angles[ai], noise, sign ? -1 : 1};
        metrics_t results[3];
        const foc_ctrl_cfg_t *configs[] = {&pid, ladrc, smc};
        const char *names[] = {"PID_measured", "LADRC_candidate", "SMC_candidate"};
        unsigned k;
        int reference;
        results[0] = simulate(&pid, &scenario);
        results[1] = simulate(ladrc, &scenario);
        results[2] = simulate(smc, &scenario);
        reference = acceptable(&results[0]);
        ++total;
        if (reference) {
            ++reference_pass;
            if (!acceptable(&results[1])) ++l_fail;
            if (!acceptable(&results[2])) ++s_fail;
            if (!stable(&results[2])) ++s_stable_fail;
            if (results[2].error >= 0.04) ++s_tracking_fail;
            if (results[1].error > worst_l_error) worst_l_error = results[1].error;
            if (results[2].error > worst_s_error) worst_s_error = results[2].error;
            if (results[1].peak > worst_l_peak) worst_l_peak = results[1].peak;
            if (results[2].peak > worst_s_peak) worst_s_peak = results[2].peak;
        }
        for (k = 0; k < 3U; ++k) {
            if (!results[k].finite) ++nonfinite;
            fprintf(out, "%.8g,%.8g,%.3g,%.8g,%u,%d,%d,%s,%u,%d,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
                scenario.resistance, scenario.inductance, scenario.delay, scenario.angle,
                noise, scenario.polarity, reference, names[k], results[k].finite,
                stable(&results[k]), results[k].error < 0.04, acceptable(&results[k]),
                results[k].peak, results[k].mean, results[k].deviation,
                results[k].error, results[k].saturation, configs[k]->kp,
                configs[k]->b0, configs[k]->wc, configs[k]->wo,
                configs[k]->k_switch, configs[k]->phi);
        }
    }
    fclose(out);
    printf("Matrix total=%u PID_pass=%u PID_fail=%u LADRC_fail_on_PID_domain=%u SMC_fail_on_PID_domain=%u\n",
           total, reference_pass, total - reference_pass, l_fail, s_fail);
    printf("PID-domain worst LADRC peak=%.6g error=%.6g; SMC peak=%.6g error=%.6g\n",
           worst_l_peak, worst_l_error, worst_s_peak, worst_s_error);
    printf("PID-domain SMC kp=%.6g: stability_fail=%u tracking_fail=%u combined_fail=%u (kept in CSV, not hidden)\n",
           smc->kp, s_stable_fail, s_tracking_fail, s_fail);
    if (enforce) {
        check(reference_pass > 1000U, "matrix must retain a substantial PID-compatible domain");
        check(l_fail == 0U, "current LADRC candidate must pass all PID-compatible matrix cases");
        check(nonfinite == 0U, "all algorithms must remain numerically finite on every recorded case");
        /* SMC has no integral/observer: static error and borderline quantized
         * limit cycles remain explicit results, not erased by a looser label.
         * Its required default regression is the representative test above.
         */
    }
    return 0;
}

int main(int argc, char **argv)
{
    foc_config_t defaults;
    foc_ctrl_cfg_t ladrc, smc;
    foc_default_config(&defaults);
    ladrc = smc = defaults.current_loop;
    ladrc.algo = FOC_CTRL_LADRC;
    smc.algo = FOC_CTRL_SMC;
    if (argc == 8 && strcmp(argv[1], "--candidate") == 0) {
        ladrc.b0 = (float)atof(argv[2]); ladrc.wc = (float)atof(argv[3]);
        ladrc.wo = (float)atof(argv[4]); smc.k_switch = (float)atof(argv[5]);
        smc.phi = (float)atof(argv[6]);
        return matrix(argv[7], &ladrc, &smc, 0);
    }
    pure_p_regressions();
    minimal_regression();
    if (failures) return 1;
    if (argc == 3 && strcmp(argv[1], "--matrix") == 0)
        if (matrix(argv[2], &ladrc, &smc, 1)) return 1;
    if (argc == 3 && strcmp(argv[1], "--matrix-measured-smc") == 0) {
        smc.kp = 0.6f; /* Existing user's PID/SMC shared Kp; no default mutation. */
        if (matrix(argv[2], &ladrc, &smc, 1)) return 1;
    }
    if (failures) return 1;
    printf("PASS: current robustness regressions\n");
    return 0;
}
