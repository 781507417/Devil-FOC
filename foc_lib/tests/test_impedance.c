#include "foc.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Headless failures: Windows CRT assert may otherwise open an interactive box. */
#define CHECK(test) ((test) ? (void)0 : fail(#test, __LINE__))
static void fail(const char *test, int line)
{
    fprintf(stderr, "FAIL impedance line %d: %s\n", line, test);
    exit(1);
}

typedef struct {
    foc_motor_t motor;
    foc_sample_t sample;
    bool enabled;
    unsigned enable_calls, writes;
} fixture_t;

static void pwm(void *context, float a, float b, float c)
{
    fixture_t *f = context;
    CHECK(isfinite(a) && a >= 0.0f && a <= 1.0f);
    CHECK(isfinite(b) && b >= 0.0f && b <= 1.0f);
    CHECK(isfinite(c) && c >= 0.0f && c <= 1.0f);
    ++f->writes;
}

static bool enable(void *context, bool enabled)
{
    fixture_t *f = context;
    f->enabled = enabled;
    ++f->enable_calls;
    return true;
}

static void step(fixture_t *f, float position, float speed)
{
    CHECK(foc_update_encoder(&f->motor, position, speed));
    foc_step(&f->motor, &f->sample);
}

static void prepare(fixture_t *f)
{
    foc_config_t c;
    foc_port_t p;
    unsigned i;
    float d = 0.0f;
    memset(f, 0, sizeof(*f));
    foc_default_config(&c);
    c.current_amp_per_count = 0.005f;
    c.torque_constant_nm_per_a = 0.1f;
    c.current_loop.kp = 2.0f;
    c.current_loop.ki = 500.0f;
    c.calibration_samples = 16U;
    c.alignment_ticks = 32U;
    p.context = f; p.set_pwm = pwm; p.set_enabled = enable; p.sincos = NULL;
    CHECK(foc_init(&f->motor, &c, &p));
    f->sample.phase_b_adc = f->sample.phase_c_adc = 2048U;
    f->sample.bus_voltage_v = 24.0f;
    CHECK(foc_calibrate_current(&f->motor));
    for (i = 0; i < c.calibration_samples; ++i) step(f, 0.0f, 0.0f);
    CHECK(foc_update_encoder(&f->motor, 0.0f, 0.0f));
    CHECK(foc_align(&f->motor));
    for (i = 0; i < c.alignment_ticks; ++i) {
        f->sample.phase_b_adc = f->sample.phase_c_adc =
            (uint16_t)lroundf(2048.0f - 0.5f * d / c.current_amp_per_count);
        step(f, 0.0f, 0.0f);
        d += (f->motor.telemetry.d_voltage_v - d) / 0.0001f * c.current_period_s;
    }
    f->sample.phase_b_adc = f->sample.phase_c_adc = 2048U;
    CHECK(f->motor.state == FOC_STOPPED && f->motor.aligned);
    CHECK(foc_start(&f->motor));
}

static foc_impedance_target_t command(void)
{
    foc_impedance_target_t t = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 10.0f, 0.15f};
    return t;
}

static void near(float actual, float expected)
{
    CHECK(fabsf(actual - expected) < 0.00003f);
}

/* Missing any law term, using velocity as a speed cap, or accidentally retaining
 * the cascade makes these independent hand-computed current requests wrong. */
static void test_independent_terms(void)
{
    fixture_t f;
    foc_impedance_target_t t = command();
    prepare(&f);
    t.position_rad = 0.5f; t.stiffness_nm_rad = 0.1f;
    CHECK(foc_set_impedance(&f.motor, &t));
    step(&f, 0.0f, 0.0f);
    near(f.motor.telemetry.q_target_a, 0.5f);
    near(f.motor.telemetry.position_target_rad, 0.5f);
    near(f.motor.telemetry.position_error_rad, 0.5f);
    t.stiffness_nm_rad = 0.2f;
    CHECK(foc_set_impedance(&f.motor, &t));
    step(&f, 0.0f, 0.0f);
    near(f.motor.telemetry.q_target_a, 1.0f);
    t = command(); t.velocity_rad_s = 3.0f; t.damping_nm_s_rad = 0.02f;
    CHECK(foc_set_impedance(&f.motor, &t));
    step(&f, 0.0f, 1.0f);
    near(f.motor.telemetry.q_target_a, 0.4f);
    t.velocity_rad_s = -2.0f;
    CHECK(foc_set_impedance(&f.motor, &t));
    step(&f, 0.0f, 1.0f);
    near(f.motor.telemetry.q_target_a, -0.6f);
    t = command(); t.torque_ff_nm = -0.07f;
    CHECK(foc_set_impedance(&f.motor, &t));
    step(&f, 0.0f, 0.0f);
    near(f.motor.telemetry.q_target_a, -0.7f);
    t.position_rad = 0.5f; t.stiffness_nm_rad = 0.1f;
    t.velocity_rad_s = 3.0f; t.damping_nm_s_rad = 0.02f; t.torque_ff_nm = 0.01f;
    CHECK(foc_set_impedance(&f.motor, &t));
    step(&f, 0.0f, 1.0f);
    near(f.motor.telemetry.q_target_a, 1.0f);
}

static void test_speed_drive_envelope(void)
{
    fixture_t f;
    foc_impedance_target_t t = command();
    const float speed[] = {9.0f, 10.0f, 12.0f, -12.0f, -10.0f, -9.0f};
    const float forward[] = {0.8f, 0.0f, 0.0f, 0.8f, 0.8f, 0.8f};
    const float reverse[] = {-0.8f, -0.8f, -0.8f, 0.0f, 0.0f, -0.8f};
    unsigned i;
    prepare(&f);
    t.torque_ff_nm = 0.08f;
    CHECK(foc_set_impedance(&f.motor, &t));
    for (i = 0; i < 6U; ++i) {
        step(&f, 0.0f, speed[i]); near(f.motor.telemetry.q_target_a, forward[i]);
    }
    t.torque_ff_nm = -0.08f;
    CHECK(foc_set_impedance(&f.motor, &t));
    for (i = 0; i < 6U; ++i) {
        step(&f, 0.0f, speed[i]); near(f.motor.telemetry.q_target_a, reverse[i]);
    }
    /* A zero velocity reference is not a zero speed limit. */
    t = command(); t.damping_nm_s_rad = 0.01f;
    CHECK(foc_set_impedance(&f.motor, &t));
    step(&f, 0.0f, 12.0f); near(f.motor.telemetry.q_target_a, -1.2f);
    step(&f, 0.0f, -12.0f); near(f.motor.telemetry.q_target_a, 1.2f);
}

static void test_shortest_arc_and_limits(void)
{
    fixture_t f;
    foc_impedance_target_t t = command();
    prepare(&f);
    t.position_rad = 0.1f; t.stiffness_nm_rad = 0.1f;
    CHECK(foc_set_impedance(&f.motor, &t));
    step(&f, FOC_TWO_PI - 0.1f, 0.0f);
    near(f.motor.telemetry.q_target_a, 0.2f);
    near(f.motor.telemetry.position_error_rad, 0.2f);
    t.position_rad = -0.1f;
    CHECK(foc_set_impedance(&f.motor, &t));
    step(&f, 0.1f, 0.0f);
    near(f.motor.telemetry.q_target_a, -0.2f);
    near(f.motor.impedance_target.position_rad, FOC_TWO_PI - 0.1f);
    t.position_rad = 1.0f; t.stiffness_nm_rad = 100.0f;
    CHECK(foc_set_impedance(&f.motor, &t));
    step(&f, 0.0f, 0.0f); near(f.motor.telemetry.q_target_a, 1.5f);
    /* Tighten the global ceiling directly to exercise the runtime defense;
     * supported config APIs are stopped-only and invalidate the command. */
    f.motor.config.current_limit_a = 1.0f;
    step(&f, 0.0f, 0.0f); near(f.motor.telemetry.q_target_a, 1.0f);
    f.motor.config.current_limit_a = 2.0f;
    t.position_rad = -1.0f;
    CHECK(foc_set_impedance(&f.motor, &t));
    f.motor.config.current_limit_a = 1.0f;
    step(&f, 0.0f, 0.0f); near(f.motor.telemetry.q_target_a, -1.0f);
    f.motor.config.current_limit_a = 2.0f;
    t.position_rad = FLT_MAX;
    CHECK(foc_set_impedance(&f.motor, &t));
    CHECK(f.motor.impedance_target.position_rad >= 0.0f &&
          f.motor.impedance_target.position_rad < FOC_TWO_PI);
    /* Tiny negative floats round up to 2*pi during float32 addition; the
     * public half-open angle interval must still exclude that upper endpoint. */
    t.position_rad = -1.0e-8f;
    CHECK(foc_set_impedance(&f.motor, &t));
    CHECK(f.motor.impedance_target.position_rad < FOC_TWO_PI);
    step(&f, -1.0e-8f, 0.0f);
    CHECK(f.motor.telemetry.mechanical_angle_rad < FOC_TWO_PI);
    near(f.motor.telemetry.position_error_rad, 0.0f);
}

static void field(foc_impedance_target_t *t, unsigned index, float value)
{
    switch (index) {
    case 0: t->position_rad = value; break;
    case 1: t->velocity_rad_s = value; break;
    case 2: t->torque_ff_nm = value; break;
    case 3: t->stiffness_nm_rad = value; break;
    case 4: t->damping_nm_s_rad = value; break;
    case 5: t->velocity_limit_rad_s = value; break;
    case 6: t->torque_limit_nm = value; break;
    default: CHECK(false);
    }
}

static void rejected(fixture_t *f, const foc_impedance_target_t *t)
{
    fixture_t before = *f;
    CHECK(!foc_set_impedance(&f->motor, t));
    CHECK(memcmp(&before, f, sizeof(*f)) == 0);
}

static void test_validation_and_rejection_atomicity(void)
{
    fixture_t f;
    foc_impedance_target_t t = command(), invalid;
    foc_config_t bad;
    const float nonfinite[] = {NAN, INFINITY, -INFINITY};
    unsigned i, j;
    prepare(&f);
    CHECK(foc_set_impedance(&f.motor, &t));
    CHECK(!foc_impedance_target_valid(NULL, &t));
    CHECK(!foc_impedance_target_valid(&f.motor.config, NULL));
    CHECK(!foc_set_impedance(NULL, &t));
    rejected(&f, NULL);
    for (i = 0; i < 7U; ++i) for (j = 0; j < 3U; ++j) {
        invalid = t; field(&invalid, i, nonfinite[j]);
        CHECK(!foc_impedance_target_valid(&f.motor.config, &invalid));
        rejected(&f, &invalid);
    }
    invalid = t; invalid.velocity_rad_s = 10.01f; rejected(&f, &invalid);
    invalid.velocity_rad_s = -10.01f; rejected(&f, &invalid);
    invalid = t; invalid.torque_ff_nm = 0.16f; rejected(&f, &invalid);
    invalid.torque_ff_nm = -0.16f; rejected(&f, &invalid);
    for (i = 3U; i < 7U; ++i) {
        invalid = t; field(&invalid, i, -0.001f); rejected(&f, &invalid);
    }
    invalid = t; invalid.stiffness_nm_rad = 10001.0f; rejected(&f, &invalid);
    invalid = t; invalid.damping_nm_s_rad = 10001.0f; rejected(&f, &invalid);
    invalid = t; invalid.velocity_limit_rad_s = 0.0f; rejected(&f, &invalid);
    invalid = t; invalid.torque_limit_nm = 0.0f; rejected(&f, &invalid);
    invalid = t; invalid.torque_limit_nm = 0.21f; rejected(&f, &invalid);
    invalid = t; invalid.velocity_limit_rad_s = 101.0f; rejected(&f, &invalid);
    bad = f.motor.config; bad.torque_constant_nm_per_a = 0.0f;
    CHECK(!foc_impedance_target_valid(&bad, &t));
    bad.torque_constant_nm_per_a = NAN;
    CHECK(!foc_impedance_target_valid(&bad, &t));
    f.motor.config.feedback.source = FOC_FEEDBACK_SENSORLESS; rejected(&f, &t);
    f.motor.config.feedback.source = FOC_FEEDBACK_ENCODER;
    f.motor.state = FOC_CALIBRATING; rejected(&f, &t);
    f.motor.state = FOC_ALIGNING; rejected(&f, &t);
    f.motor.state = FOC_FAULTED; rejected(&f, &t);
    f.motor.state = FOC_RUNNING; f.motor.faults = FOC_FAULT_DRIVER; rejected(&f, &t);
    f.motor.faults = 0U; f.motor.initialized = false; rejected(&f, &t);
}

static void target_cleared(const foc_motor_t *m)
{
    foc_impedance_target_t zero;
    memset(&zero, 0, sizeof(zero));
    CHECK(!m->impedance_target_valid);
    CHECK(memcmp(&m->impedance_target, &zero, sizeof(zero)) == 0);
}

static void test_rearm_and_lifecycle(void)
{
    fixture_t f, before;
    foc_impedance_target_t t = command();
    foc_config_t c;
    prepare(&f);
    t.position_rad = 0.7f; t.stiffness_nm_rad = 0.1f;
    CHECK(foc_set_impedance(&f.motor, &t));
    step(&f, 0.0f, 0.0f);
    foc_stop(&f.motor); target_cleared(&f.motor);
    before = f;
    CHECK(!foc_start(&f.motor)); CHECK(memcmp(&f, &before, sizeof(f)) == 0);
    CHECK(foc_set_impedance(&f.motor, &t));
    CHECK(!f.enabled);
    CHECK(foc_start(&f.motor)); step(&f, 0.0f, 0.0f);
    near(f.motor.telemetry.q_target_a, 0.7f);
    foc_latch_fault(&f.motor, FOC_FAULT_DRIVER); target_cleared(&f.motor);
    CHECK(foc_clear_fault(&f.motor)); target_cleared(&f.motor);
    CHECK(foc_set_impedance(&f.motor, &t));
    CHECK(foc_align(&f.motor)); target_cleared(&f.motor);
    foc_stop(&f.motor);
    CHECK(foc_set_impedance(&f.motor, &t));
    CHECK(foc_calibrate_current(&f.motor)); target_cleared(&f.motor);
    foc_stop(&f.motor);
    CHECK(foc_set_impedance(&f.motor, &t));
    c = f.motor.config; CHECK(foc_apply_config(&f.motor, &c)); target_cleared(&f.motor);
    CHECK(foc_set_impedance(&f.motor, &t));
    CHECK(foc_set_speed(&f.motor, 1.0f)); target_cleared(&f.motor);
}

static void test_live_transitions_and_all_algorithms(void)
{
    fixture_t f;
    foc_impedance_target_t t = command();
    foc_ctrl_t d, q;
    unsigned i, j, k, enables, writes;
    for (i = 0; i < 3U; ++i) for (j = 0; j < 3U; ++j) for (k = 0; k < 3U; ++k) {
        foc_config_t c;
        prepare(&f); foc_stop(&f.motor); c = f.motor.config;
        c.current_loop.algo = (foc_ctrl_algo_t)i;
        c.speed_loop.algo = (foc_ctrl_algo_t)j;
        c.position_loop.algo = (foc_ctrl_algo_t)k;
        CHECK(foc_apply_config(&f.motor, &c));
        t.position_rad = 0.5f; t.stiffness_nm_rad = 0.1f;
        CHECK(foc_set_impedance(&f.motor, &t)); CHECK(foc_start(&f.motor));
        step(&f, 0.0f, 0.0f); near(f.motor.telemetry.q_target_a, 0.5f);
        CHECK(f.motor.state == FOC_RUNNING && f.enabled);
        /* Neither the selected outer algorithms nor their divider may change
         * the algebraic torque law. The inner current loop remains active. */
        t.position_rad = 0.8f;
        CHECK(foc_set_impedance(&f.motor, &t));
        step(&f, 0.0f, 0.0f); near(f.motor.telemetry.q_target_a, 0.8f);
    }
    prepare(&f);
    for (i = 0; i < 4U; ++i) {
        bool accepted = false;
        switch (i) {
        case 0: accepted = foc_set_current(&f.motor, 0.3f); break;
        case 1: accepted = foc_set_torque(&f.motor, 0.03f); break;
        case 2: accepted = foc_set_speed(&f.motor, 3.0f); break;
        case 3: accepted = foc_set_position(&f.motor, 0.3f); break;
        }
        CHECK(accepted); target_cleared(&f.motor); step(&f, 0.0f, 0.0f);
        d = f.motor.d_ctrl; q = f.motor.q_ctrl;
        enables = f.enable_calls; writes = f.writes;
        CHECK(foc_set_impedance(&f.motor, &t));
        CHECK(memcmp(&d, &f.motor.d_ctrl, sizeof(d)) == 0);
        CHECK(memcmp(&q, &f.motor.q_ctrl, sizeof(q)) == 0);
        CHECK(f.enable_calls == enables && f.writes == writes);
        CHECK(f.motor.state == FOC_RUNNING && f.enabled);
        CHECK(foc_set_impedance(&f.motor, &f.motor.impedance_target));
        CHECK(memcmp(&q, &f.motor.q_ctrl, sizeof(q)) == 0);
    }
}

static void test_runtime_fault_and_start_revalidation(void)
{
    fixture_t f, before;
    foc_impedance_target_t t = command();
    prepare(&f);
    t.damping_nm_s_rad = 10000.0f;
    CHECK(foc_set_impedance(&f.motor, &t));
    /* Simulate corrupted runtime storage; valid commands cannot overflow at
     * the encoder API's speed bound. Overflow must never become full current. */
    f.motor.impedance_target.damping_nm_s_rad = FLT_MAX;
    step(&f, 0.0f, 2.0f);
    CHECK(f.motor.faults & FOC_FAULT_NUMERIC);
    CHECK(!f.enabled); target_cleared(&f.motor);
    prepare(&f);
    CHECK(foc_set_impedance(&f.motor, &t));
    f.motor.config.torque_constant_nm_per_a = 0.0f;
    step(&f, 0.0f, 0.0f);
    CHECK(f.motor.faults & FOC_FAULT_CONFIG); target_cleared(&f.motor);
    prepare(&f);
    CHECK(foc_set_impedance(&f.motor, &t));
    f.motor.impedance_target_valid = false;
    step(&f, 0.0f, 0.0f);
    CHECK(f.motor.faults & FOC_FAULT_CONFIG); CHECK(!f.enabled);
    prepare(&f); foc_stop(&f.motor);
    CHECK(foc_set_impedance(&f.motor, &t));
    f.motor.impedance_target.torque_ff_nm = 1.0f;
    before = f; CHECK(!foc_start(&f.motor));
    CHECK(memcmp(&before, &f, sizeof(f)) == 0);
    CHECK(foc_set_impedance(&f.motor, &t));
    f.motor.config.speed_limit_rad_s = 5.0f;
    before = f; CHECK(!foc_start(&f.motor));
    CHECK(memcmp(&before, &f, sizeof(f)) == 0);
}

static void test_encoder_observer_shadow(void)
{
    fixture_t f;
    foc_config_t c;
    foc_impedance_target_t t = command();
    unsigned i;
    prepare(&f); foc_stop(&f.motor); c = f.motor.config;
    c.feedback.source = FOC_FEEDBACK_ENCODER_WITH_OBSERVER;
    c.feedback.resistance_ohm = 0.5f; c.feedback.inductance_h = 0.001f;
    c.feedback.flux_linkage_wb = 0.01f;
    CHECK(foc_apply_config(&f.motor, &c));
    t.position_rad = 0.5f; t.stiffness_nm_rad = 0.1f;
    CHECK(foc_set_impedance(&f.motor, &t)); CHECK(foc_start(&f.motor));
    for (i = 0; i < 100U; ++i) {
        step(&f, 0.0f, 0.0f); near(f.motor.telemetry.q_target_a, 0.5f);
        CHECK(f.motor.state == FOC_RUNNING);
    }
    /* Missing observer voltage feedback does not replace the encoder reference. */
    CHECK(!f.motor.observer.output.valid);
}

/* Independent J/load model with an ideal current actuator: demonstrates the
 * mechanical law's compliance, NOT stability of a real current loop or plant. */
static void test_ideal_current_mechanical_compliance(void)
{
    const float stiffness[] = {0.1f, 0.4f, 0.1f};
    const float ff[] = {0.0f, 0.0f, 0.02f};
    const float expected_position[] = {0.8f, 0.95f, 1.0f};
    unsigned i, k;
    for (i = 0; i < 3U; ++i) {
        fixture_t f;
        foc_impedance_target_t t = command();
        double p = 1.0, v = 0.0;
        const double inertia = 0.002, load_nm = 0.02, dt = 0.00005;
        prepare(&f);
        t.position_rad = 1.0f; t.stiffness_nm_rad = stiffness[i];
        t.damping_nm_s_rad = 0.03f; t.torque_ff_nm = ff[i];
        CHECK(foc_set_impedance(&f.motor, &t));
        for (k = 0; k < 80000U; ++k) {
            double torque;
            step(&f, (float)p, (float)v);
            CHECK(f.motor.state == FOC_RUNNING);
            torque = (double)f.motor.telemetry.q_target_a * 0.1;
            v += (torque - load_nm) / inertia * dt;
            p += v * dt;
            CHECK(isfinite(p) && isfinite(v));
        }
        near((float)p, expected_position[i]);
        CHECK(fabs(v) < 0.00001);
        printf("  ideal-current load=0.02 Nm Kp=%.2f ff=%.2f: position=%.6f rad\n",
               stiffness[i], ff[i], p);
    }
}

int main(void)
{
    test_independent_terms();
    test_speed_drive_envelope();
    test_shortest_arc_and_limits();
    test_validation_and_rejection_atomicity();
    test_rearm_and_lifecycle();
    test_live_transitions_and_all_algorithms();
    test_runtime_fault_and_start_revalidation();
    test_encoder_observer_shadow();
    test_ideal_current_mechanical_compliance();
    puts("PASS: 9 impedance suites (27 algorithm combinations, 3 mechanical load cases)");
    return 0;
}
