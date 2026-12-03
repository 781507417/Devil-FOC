#include "foc.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(test) ((test) ? (void)0 : fail(#test, __LINE__))
static void fail(const char *test, int line)
{
    fprintf(stderr, "FAIL current impedance line %d: %s\n", line, test);
    exit(1);
}

typedef struct {
    foc_motor_t motor;
    foc_sample_t sample;
    bool enabled;
    unsigned writes, enables;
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
    ++f->enables;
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
    memset(f, 0, sizeof(*f));
    foc_default_config(&c);
    c.current_amp_per_count = 0.005f;
    p.context = f; p.set_pwm = pwm; p.set_enabled = enable; p.sincos = NULL;
    CHECK(foc_init(&f->motor, &c, &p));
    f->sample.phase_b_adc = f->sample.phase_c_adc = 2048U;
    f->sample.bus_voltage_v = 24.0f;
    /* The fixture supplies previously completed calibration/alignment. */
    f->motor.current_calibrated = f->motor.aligned = true;
    f->motor.offset_b = f->motor.offset_c = 2048.0f;
    CHECK(foc_update_encoder(&f->motor, 0.0f, 0.0f));
    CHECK(foc_start(&f->motor));
}

/* Wire mode 5 must never interpret its scalar position as a current command
 * when no complete current-impedance target has been accepted. */
static void test_missing_target_fault(void)
{
    fixture_t f;
    prepare(&f);
    f.motor.mode = (foc_mode_t)5;
    f.motor.target = 0.5f;
    step(&f, 0.0f, 0.0f);
    CHECK(f.motor.faults & FOC_FAULT_CONFIG);
    CHECK(!f.enabled && f.motor.telemetry.q_target_a == 0.0f);
}

static foc_current_impedance_target_t command(void)
{
    foc_current_impedance_target_t t = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 10.0f, 1.5f};
    return t;
}

static void near(float actual, float expected)
{
    CHECK(fabsf(actual - expected) < 0.00003f);
}

/* A wrong torque conversion, missing term, or retained cascade changes these
 * independently calculated requests. No torque constant is available. */
static void test_unknown_kt_and_independent_terms(void)
{
    fixture_t f;
    foc_current_impedance_target_t t = command();
    foc_impedance_target_t nm = {0.0f, 0.0f, 0.0f, 0.1f, 0.0f, 10.0f, 0.1f};
    prepare(&f);
    CHECK(f.motor.config.torque_constant_nm_per_a == 0.0f);
    CHECK(FOC_MODE_CURRENT_IMPEDANCE == 5 && FOC_MODE_IMPEDANCE == 4);
    CHECK(!foc_set_impedance(&f.motor, &nm));
    CHECK(!foc_set_torque(&f.motor, 0.01f));
    t.position_rad = 0.5f; t.stiffness_a_rad = 0.6f;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    step(&f, 0.0f, 0.0f); near(f.motor.telemetry.q_target_a, 0.3f);
    step(&f, 1.0f, 0.0f); near(f.motor.telemetry.q_target_a, -0.3f);
    t.stiffness_a_rad = 1.2f;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    step(&f, 0.0f, 0.0f); near(f.motor.telemetry.q_target_a, 0.6f);
    near(f.motor.current_impedance_target.position_rad, 0.5f);
    t = command(); t.velocity_rad_s = 3.0f; t.damping_a_s_rad = 0.2f;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    step(&f, 0.0f, 1.0f); near(f.motor.telemetry.q_target_a, 0.4f);
    t = command(); t.current_ff_a = -0.7f;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    step(&f, 0.0f, 0.0f); near(f.motor.telemetry.q_target_a, -0.7f);
    t.position_rad = 0.5f; t.stiffness_a_rad = 0.6f;
    t.velocity_rad_s = 3.0f; t.damping_a_s_rad = 0.2f; t.current_ff_a = 0.1f;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    step(&f, 0.0f, 1.0f); near(f.motor.telemetry.q_target_a, 0.8f);
    near(f.motor.telemetry.position_target_rad, 0.5f);
    near(f.motor.telemetry.position_error_rad, 0.5f);
    CHECK(f.motor.config.torque_constant_nm_per_a == 0.0f);
    near(f.motor.telemetry.torque_nm, 0.0f);
}

static void test_damping_dissipativity_and_no_anchor(void)
{
    fixture_t f;
    foc_current_impedance_target_t t = command();
    const float speeds[] = {-100.0f, -12.0f, -10.0f, -2.0f, -0.01f, 0.0f,
                            0.01f, 2.0f, 10.0f, 12.0f, 100.0f};
    unsigned i;
    prepare(&f);
    t.position_rad = 2.0f; t.damping_a_s_rad = 0.2f;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    for (i = 0; i < sizeof(speeds)/sizeof(speeds[0]); ++i) {
        float wanted = -0.2f * speeds[i];
        if (wanted > 1.5f) wanted = 1.5f;
        if (wanted < -1.5f) wanted = -1.5f;
        step(&f, (float)i * 0.3f, speeds[i]);
        near(f.motor.telemetry.q_target_a, wanted);
        CHECK(f.motor.telemetry.q_target_a * speeds[i] <= 0.0f);
    }
    for (i = 0; i < 24U; ++i) {
        step(&f, (float)i * FOC_PI / 12.0f, 0.0f);
        near(f.motor.telemetry.q_target_a, 0.0f);
    }
}

static void test_wrap_current_caps_and_speed_envelope(void)
{
    fixture_t f;
    foc_current_impedance_target_t t = command();
    const float speeds[] = {9.0f, 10.0f, 12.0f, -12.0f, -10.0f, -9.0f};
    const float forward[] = {0.8f, 0.0f, 0.0f, 0.8f, 0.8f, 0.8f};
    const float reverse[] = {-0.8f, -0.8f, -0.8f, 0.0f, 0.0f, -0.8f};
    unsigned i;
    prepare(&f);
    t.position_rad = 0.1f; t.stiffness_a_rad = 1.0f;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    step(&f, FOC_TWO_PI - 0.1f, 0.0f);
    near(f.motor.telemetry.q_target_a, 0.2f);
    t.position_rad = -0.1f;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    step(&f, 0.1f, 0.0f); near(f.motor.telemetry.q_target_a, -0.2f);
    near(f.motor.current_impedance_target.position_rad, FOC_TWO_PI - 0.1f);
    t.position_rad = 1.0f; t.stiffness_a_rad = 100.0f;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    step(&f, 0.0f, 0.0f); near(f.motor.telemetry.q_target_a, 1.5f);
    f.motor.config.current_limit_a = 0.9f;
    step(&f, 0.0f, 0.0f); near(f.motor.telemetry.q_target_a, 0.9f);
    step(&f, 2.0f, 0.0f); near(f.motor.telemetry.q_target_a, -0.9f);
    f.motor.config.current_limit_a = 2.0f;
    t.position_rad = FLT_MAX;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    CHECK(f.motor.current_impedance_target.position_rad >= 0.0f &&
          f.motor.current_impedance_target.position_rad < FOC_TWO_PI);
    t.position_rad = -1.0e-8f;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    CHECK(f.motor.current_impedance_target.position_rad < FOC_TWO_PI);
    t = command(); t.current_ff_a = 0.8f;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    for (i = 0; i < 6U; ++i) {
        step(&f, 0.0f, speeds[i]); near(f.motor.telemetry.q_target_a, forward[i]);
    }
    t.current_ff_a = -0.8f;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    for (i = 0; i < 6U; ++i) {
        step(&f, 0.0f, speeds[i]); near(f.motor.telemetry.q_target_a, reverse[i]);
    }
}

static void field(foc_current_impedance_target_t *t, unsigned index, float value)
{
    switch (index) {
    case 0: t->position_rad = value; break;
    case 1: t->velocity_rad_s = value; break;
    case 2: t->current_ff_a = value; break;
    case 3: t->stiffness_a_rad = value; break;
    case 4: t->damping_a_s_rad = value; break;
    case 5: t->velocity_limit_rad_s = value; break;
    case 6: t->current_limit_a = value; break;
    default: CHECK(false);
    }
}

static void rejected(fixture_t *f, const foc_current_impedance_target_t *t)
{
    fixture_t before = *f;
    CHECK(!foc_set_current_impedance(&f->motor, t));
    CHECK(memcmp(&before, f, sizeof(*f)) == 0);
}

static void test_validation_and_atomic_rejection(void)
{
    fixture_t f;
    foc_current_impedance_target_t t = command(), bad;
    foc_config_t c;
    const float nonfinite[] = {NAN, INFINITY, -INFINITY};
    unsigned i, j;
    prepare(&f);
    CHECK(foc_current_impedance_target_valid(&f.motor.config, &t));
    CHECK(foc_set_current_impedance(&f.motor, &t));
    CHECK(!foc_current_impedance_target_valid(NULL, &t));
    CHECK(!foc_current_impedance_target_valid(&f.motor.config, NULL));
    CHECK(!foc_set_current_impedance(NULL, &t)); rejected(&f, NULL);
    for (i = 0; i < 7U; ++i) for (j = 0; j < 3U; ++j) {
        bad = t; field(&bad, i, nonfinite[j]);
        CHECK(!foc_current_impedance_target_valid(&f.motor.config, &bad));
        rejected(&f, &bad);
    }
    bad = t; bad.velocity_rad_s = 10.01f; rejected(&f, &bad);
    bad.velocity_rad_s = -10.01f; rejected(&f, &bad);
    bad = t; bad.current_ff_a = 1.51f; rejected(&f, &bad);
    bad.current_ff_a = -1.51f; rejected(&f, &bad);
    for (i = 3U; i < 7U; ++i) {
        bad = t; field(&bad, i, -0.001f); rejected(&f, &bad);
    }
    bad = t; bad.stiffness_a_rad = 10001.0f; rejected(&f, &bad);
    bad = t; bad.damping_a_s_rad = 10001.0f; rejected(&f, &bad);
    bad = t; bad.current_limit_a = 0.0f; rejected(&f, &bad);
    bad = t; bad.current_limit_a = 2.01f; rejected(&f, &bad);
    bad = t; bad.velocity_limit_rad_s = 0.0f; rejected(&f, &bad);
    bad = t; bad.velocity_limit_rad_s = 101.0f; rejected(&f, &bad);
    c = f.motor.config; c.torque_constant_nm_per_a = NAN;
    CHECK(!foc_current_impedance_target_valid(&c, &t));
    f.motor.config.feedback.source = FOC_FEEDBACK_SENSORLESS; rejected(&f, &t);
    f.motor.config.feedback.source = FOC_FEEDBACK_ENCODER;
    f.motor.state = FOC_CALIBRATING; rejected(&f, &t);
    f.motor.state = FOC_ALIGNING; rejected(&f, &t);
    f.motor.state = FOC_FAULTED; rejected(&f, &t);
    f.motor.state = FOC_RUNNING; f.motor.faults = FOC_FAULT_DRIVER; rejected(&f, &t);
    f.motor.faults = 0U; f.motor.initialized = false; rejected(&f, &t);
}

static void current_target_cleared(const foc_motor_t *m)
{
    foc_current_impedance_target_t zero;
    memset(&zero, 0, sizeof(zero));
    CHECK(!m->current_impedance_target_valid);
    CHECK(memcmp(&m->current_impedance_target, &zero, sizeof(zero)) == 0);
    CHECK(m->current_impedance_integral_rad_s == 0.0f);
}

static void nm_target_cleared(const foc_motor_t *m)
{
    foc_impedance_target_t zero;
    memset(&zero, 0, sizeof(zero));
    CHECK(!m->impedance_target_valid);
    CHECK(memcmp(&m->impedance_target, &zero, sizeof(zero)) == 0);
}

static void test_lifecycle_and_units_do_not_alias(void)
{
    fixture_t f, before;
    foc_current_impedance_target_t t = command();
    foc_impedance_target_t nm = {0.5f, 0.0f, 0.0f, 0.1f, 0.0f, 10.0f, 0.1f};
    foc_config_t c;
    prepare(&f);
    t.position_rad = 0.7f; t.stiffness_a_rad = 1.0f;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    f.motor.current_impedance_integral_rad_s = 0.125f;
    f.motor.config.torque_constant_nm_per_a = 0.1f;
    CHECK(foc_set_impedance(&f.motor, &nm)); current_target_cleared(&f.motor);
    CHECK(foc_set_current_impedance(&f.motor, &t)); nm_target_cleared(&f.motor);
    nm.torque_limit_nm = -1.0f; before = f;
    CHECK(!foc_set_impedance(&f.motor, &nm));
    CHECK(memcmp(&before, &f, sizeof(f)) == 0);
    step(&f, 0.0f, 0.0f);
    f.motor.current_impedance_integral_rad_s = 0.125f;
    foc_stop(&f.motor);
    current_target_cleared(&f.motor); nm_target_cleared(&f.motor);
    before = f; CHECK(!foc_start(&f.motor)); CHECK(memcmp(&before, &f, sizeof(f)) == 0);
    CHECK(foc_set_current_impedance(&f.motor, &t)); CHECK(!f.enabled);
    f.motor.current_impedance_integral_rad_s = 0.125f;
    CHECK(foc_start(&f.motor));
    CHECK(f.motor.current_impedance_integral_rad_s == 0.0f);
    step(&f, 0.0f, 0.0f);
    near(f.motor.telemetry.q_target_a, 0.7f);
    f.motor.current_impedance_integral_rad_s = 0.125f;
    foc_latch_fault(&f.motor, FOC_FAULT_DRIVER); current_target_cleared(&f.motor);
    f.motor.current_impedance_integral_rad_s = 0.125f;
    CHECK(foc_clear_fault(&f.motor)); current_target_cleared(&f.motor);
    f.motor.aligned = true;
    CHECK(foc_set_current_impedance(&f.motor, &t));
    f.motor.current_impedance_integral_rad_s = 0.125f;
    CHECK(foc_align(&f.motor)); current_target_cleared(&f.motor);
    foc_stop(&f.motor);
    CHECK(foc_set_current_impedance(&f.motor, &t));
    f.motor.current_impedance_integral_rad_s = 0.125f;
    CHECK(foc_calibrate_current(&f.motor)); current_target_cleared(&f.motor);
    foc_stop(&f.motor);
    CHECK(foc_set_current_impedance(&f.motor, &t));
    f.motor.current_impedance_integral_rad_s = 0.125f;
    c = f.motor.config; CHECK(foc_apply_config(&f.motor, &c)); current_target_cleared(&f.motor);
    CHECK(foc_set_current_impedance(&f.motor, &t));
    CHECK(foc_set_position(&f.motor, 0.5f)); current_target_cleared(&f.motor);
}

static void test_runtime_continuity_and_all_algorithms(void)
{
    fixture_t f;
    foc_current_impedance_target_t t = command();
    foc_impedance_target_t nm = {0.5f, 0.0f, 0.0f, 0.1f, 0.0f, 10.0f, 0.1f};
    foc_ctrl_t d, q, speed, position;
    unsigned i, j, k, writes, enables;
    const float gains[] = {0.6f, 25.0f, 0.0f};
    for (i = 0; i < 3U; ++i) for (j = 0; j < 3U; ++j) for (k = 0; k < 3U; ++k) {
        foc_config_t c;
        prepare(&f); foc_stop(&f.motor); c = f.motor.config;
        c.current_loop.algo = (foc_ctrl_algo_t)i;
        c.speed_loop.algo = (foc_ctrl_algo_t)j;
        c.position_loop.algo = (foc_ctrl_algo_t)k;
        CHECK(foc_apply_config(&f.motor, &c));
        t.position_rad = 0.5f; t.stiffness_a_rad = 1.0f;
        CHECK(foc_set_current_impedance(&f.motor, &t)); CHECK(foc_start(&f.motor));
        step(&f, 0.0f, 0.0f); near(f.motor.telemetry.q_target_a, 0.5f);
        t.position_rad = 0.8f;
        CHECK(foc_set_current_impedance(&f.motor, &t));
        step(&f, 0.0f, 0.0f); near(f.motor.telemetry.q_target_a, 0.8f);
        CHECK(foc_runtime_loop_active(&f.motor, 0U));
        CHECK(!foc_runtime_loop_active(&f.motor, 1U));
        CHECK(!foc_runtime_loop_active(&f.motor, 2U));
    }
    prepare(&f); f.motor.config.torque_constant_nm_per_a = 0.1f;
    for (i = 0; i < 5U; ++i) {
        bool accepted = false;
        switch (i) {
        case 0: accepted = foc_set_current(&f.motor, 0.3f); break;
        case 1: accepted = foc_set_torque(&f.motor, 0.03f); break;
        case 2: accepted = foc_set_speed(&f.motor, 3.0f); break;
        case 3: accepted = foc_set_position(&f.motor, 0.3f); break;
        case 4: accepted = foc_set_impedance(&f.motor, &nm); break;
        }
        CHECK(accepted); current_target_cleared(&f.motor); step(&f, 0.0f, 0.0f);
        d = f.motor.d_ctrl; q = f.motor.q_ctrl;
        writes = f.writes; enables = f.enables;
        CHECK(foc_set_current_impedance(&f.motor, &t));
        CHECK(memcmp(&d, &f.motor.d_ctrl, sizeof(d)) == 0);
        CHECK(memcmp(&q, &f.motor.q_ctrl, sizeof(q)) == 0);
        CHECK(f.writes == writes && f.enables == enables && f.enabled);
        f.motor.speed_count = 7U;
        f.motor.speed_ctrl.integral = 0.123f;
        f.motor.position_ctrl.integral = 0.456f;
        speed = f.motor.speed_ctrl; position = f.motor.position_ctrl;
        CHECK(foc_set_current_impedance(&f.motor, &f.motor.current_impedance_target));
        CHECK(memcmp(&q, &f.motor.q_ctrl, sizeof(q)) == 0);
        step(&f, 0.0f, 0.0f);
        CHECK(f.motor.speed_count == 7U);
        CHECK(memcmp(&speed, &f.motor.speed_ctrl, sizeof(speed)) == 0);
        CHECK(memcmp(&position, &f.motor.position_ctrl, sizeof(position)) == 0);
    }
    q = f.motor.q_ctrl;
    CHECK(foc_apply_runtime_gains(&f.motor, 0U, FOC_CTRL_PID, gains));
    CHECK(memcmp(&q, &f.motor.q_ctrl, sizeof(q)) == 0);
    CHECK(f.motor.current_impedance_target_valid);
    CHECK(!foc_apply_runtime_gains(&f.motor, 1U, FOC_CTRL_PID, gains));
    CHECK(!foc_apply_runtime_gains(&f.motor, 2U, FOC_CTRL_PID, gains));
}

static void test_runtime_numeric_fault_and_start_validation(void)
{
    fixture_t f, before;
    foc_current_impedance_target_t t = command();
    prepare(&f);
    CHECK(foc_set_current_impedance(&f.motor, &t));
    f.motor.current_impedance_target.damping_a_s_rad = FLT_MAX;
    step(&f, 0.0f, 2.0f);
    CHECK(f.motor.faults & FOC_FAULT_NUMERIC);
    CHECK(!f.enabled); current_target_cleared(&f.motor);
    prepare(&f); foc_stop(&f.motor);
    CHECK(foc_set_current_impedance(&f.motor, &t));
    f.motor.current_impedance_target.current_ff_a = 1.6f;
    before = f; CHECK(!foc_start(&f.motor)); CHECK(memcmp(&before, &f, sizeof(f)) == 0);
    CHECK(foc_set_current_impedance(&f.motor, &t));
    f.motor.config.current_limit_a = 1.0f;
    before = f; CHECK(!foc_start(&f.motor)); CHECK(memcmp(&before, &f, sizeof(f)) == 0);
}

static void test_encoder_observer_source(void)
{
    fixture_t f;
    foc_config_t c;
    foc_current_impedance_target_t t = command();
    unsigned i;
    prepare(&f); foc_stop(&f.motor); c = f.motor.config;
    c.feedback.source = FOC_FEEDBACK_ENCODER_WITH_OBSERVER;
    c.feedback.resistance_ohm = 0.5f; c.feedback.inductance_h = 0.001f;
    c.feedback.flux_linkage_wb = 0.01f;
    CHECK(foc_apply_config(&f.motor, &c));
    t.position_rad = 0.5f; t.stiffness_a_rad = 1.0f;
    CHECK(foc_set_current_impedance(&f.motor, &t)); CHECK(foc_start(&f.motor));
    for (i = 0; i < 100U; ++i) {
        step(&f, 0.0f, 0.0f); near(f.motor.telemetry.q_target_a, 0.5f);
        CHECK(f.motor.state == FOC_RUNNING);
    }
    CHECK(!f.motor.observer.output.valid);
}

/* The physical Kt belongs only to this independent ideal-actuator model.
 * The library still has Kt=0. This is not a real current-loop stability test. */
static void test_ideal_actuator_damping_energy(void)
{
    int direction;
    for (direction = -1; direction <= 1; direction += 2) {
        fixture_t f;
        foc_current_impedance_target_t t = command();
        double v = direction * 8.0, p = 1.0, energy = 0.5 * 0.002 * v * v;
        unsigned i;
        prepare(&f); t.damping_a_s_rad = 0.2f;
        CHECK(foc_set_current_impedance(&f.motor, &t));
        for (i = 0; i < 20000U; ++i) {
            double next_energy;
            step(&f, (float)p, (float)v);
            CHECK(f.motor.state == FOC_RUNNING);
            v += (0.1 * (double)f.motor.telemetry.q_target_a) / 0.002 * 0.00005;
            p += v * 0.00005;
            next_energy = 0.5 * 0.002 * v * v;
            CHECK(next_energy <= energy + 1.0e-12);
            energy = next_energy;
        }
        CHECK(fabs(v) < 0.001 && energy < 1.0e-9);
    }
}

static void test_position_integral_load(void)
{
    const float gains[] = {0.0f, 0.15f};
    unsigned run;
    for (run = 0; run < sizeof(gains) / sizeof(gains[0]); ++run) {
        fixture_t f;
        foc_config_t c;
        foc_current_impedance_target_t t = command();
        double position = 0.6, speed = 0.0;
        unsigned tick;
        prepare(&f);
        CHECK(f.motor.config.current_impedance_ki_a_s_rad == 0.0f);
        foc_stop(&f.motor);
        c = f.motor.config;
        c.current_impedance_ki_a_s_rad = gains[run];
        CHECK(foc_apply_config(&f.motor, &c));
        t.position_rad = 0.8f;
        t.stiffness_a_rad = 0.2f;
        t.damping_a_s_rad = 0.1f;
        CHECK(foc_set_current_impedance(&f.motor, &t));
        CHECK(foc_start(&f.motor));
        for (tick = 0; tick < 200000U; ++tick) {
            step(&f, (float)position, (float)speed);
            CHECK(f.motor.state == FOC_RUNNING);
            /* Ideal current actuator under constant opposing load, expressed as 0.04 A. */
            speed += 50.0 * (f.motor.telemetry.q_target_a - 0.04) * c.current_period_s;
            position += speed * c.current_period_s;
        }
        if (run == 0U) {
            CHECK(fabs(position - 0.6) < 0.0001);
            CHECK(f.motor.current_impedance_integral_rad_s == 0.0f);
        } else {
            CHECK(fabs(position - 0.8) < 0.001);
            CHECK(fabsf(gains[run] * f.motor.current_impedance_integral_rad_s - 0.04f) < 0.0002f);
        }
    }
}

static void test_integral_limits_and_reset(void)
{
    const float two_pi = 6.283185307f;
    int sign;
    for (sign = -1; sign <= 1; sign += 2) {
        fixture_t f;
        foc_current_impedance_target_t t = command();
        float direction = (float)sign;
        float increment;
        prepare(&f);
        f.motor.config.current_impedance_ki_a_s_rad = 1000.0f;
        t.position_rad = 0.1f * direction;
        t.current_limit_a = 0.25f;
        f.motor.current_impedance_integral_rad_s = 1.0f;
        CHECK(foc_set_current_impedance(&f.motor, &t));
        CHECK(f.motor.current_impedance_integral_rad_s == 0.0f);
        step(&f, 0.0f, 0.0f);
        increment = t.position_rad * f.motor.config.current_period_s;
        CHECK(fabsf(f.motor.current_impedance_integral_rad_s - increment) < 1.0e-9f);
        near(f.motor.telemetry.q_target_a, increment * 1000.0f);
        CHECK(foc_set_current_impedance(&f.motor, &t));
        CHECK(fabsf(f.motor.current_impedance_integral_rad_s - increment) < 1.0e-9f);

        f.motor.current_impedance_integral_rad_s = 0.000248f * direction;
        step(&f, 0.0f, 0.0f);
        CHECK(fabsf(f.motor.current_impedance_integral_rad_s - 0.000248f * direction) < 1.0e-9f);
        near(f.motor.telemetry.q_target_a, 0.248f * direction);
        f.motor.current_impedance_integral_rad_s = 0.0001f * direction;
        step(&f, 0.0f, t.velocity_limit_rad_s * direction);
        CHECK(fabsf(f.motor.current_impedance_integral_rad_s - 0.0001f * direction) < 1.0e-9f);
        near(f.motor.telemetry.q_target_a, 0.0f);

        f.motor.current_impedance_integral_rad_s = -0.0005f * direction;
        step(&f, 0.0f, t.velocity_limit_rad_s * direction);
        CHECK(fabsf(f.motor.current_impedance_integral_rad_s + 0.0005f * direction - increment) < 1.0e-9f);
        near(f.motor.telemetry.q_target_a, -0.25f * direction);

        t.position_rad = sign > 0 ? 0.05f : two_pi - 0.05f;
        CHECK(foc_set_current_impedance(&f.motor, &t));
        f.motor.current_impedance_integral_rad_s = 0.0f;
        step(&f, sign > 0 ? two_pi - 0.05f : 0.05f, 0.0f);
        near(f.motor.telemetry.position_error_rad, 0.1f * direction);
        CHECK(fabsf(f.motor.current_impedance_integral_rad_s - increment) < 1.0e-9f);

        f.motor.config.current_impedance_ki_a_s_rad = 0.0f;
        step(&f, 0.0f, 0.0f);
        CHECK(f.motor.current_impedance_integral_rad_s == 0.0f);
        CHECK(f.motor.telemetry.q_target_a == 0.0f);
        f.motor.current_impedance_integral_rad_s = increment;
        CHECK(foc_set_position(&f.motor, 0.5f));
        CHECK(f.motor.current_impedance_integral_rad_s == 0.0f);
    }
}

static void test_integral_numeric_fault(void)
{
    const float initial[] = {NAN, FLT_MAX, 0.0f, 0.0f};
    unsigned i;
    for (i = 0U; i < sizeof(initial) / sizeof(initial[0]); ++i) {
        fixture_t f;
        foc_current_impedance_target_t t = command();
        prepare(&f);
        t.position_rad = 2.0f;
        CHECK(foc_set_current_impedance(&f.motor, &t));
        f.motor.config.current_impedance_ki_a_s_rad = 2.0f;
        f.motor.current_impedance_integral_rad_s = initial[i];
        if (i == 2U) f.motor.config.current_period_s = FLT_MAX;
        if (i == 3U) f.motor.current_impedance_target.stiffness_a_rad = FLT_MAX;
        step(&f, 0.0f, 0.0f);
        CHECK((f.motor.faults & FOC_FAULT_NUMERIC) && !f.enabled);
        CHECK(f.motor.current_impedance_integral_rad_s == 0.0f);
    }
}

int main(void)
{
    test_missing_target_fault();
    test_unknown_kt_and_independent_terms();
    test_damping_dissipativity_and_no_anchor();
    test_wrap_current_caps_and_speed_envelope();
    test_validation_and_atomic_rejection();
    test_lifecycle_and_units_do_not_alias();
    test_runtime_continuity_and_all_algorithms();
    test_runtime_numeric_fault_and_start_validation();
    test_encoder_observer_source();
    test_ideal_actuator_damping_energy();
    test_position_integral_load();
    test_integral_limits_and_reset();
    test_integral_numeric_fault();
    puts("PASS: 13 current-impedance suites (legacy PD, PI load, saturation, lifecycle, numeric faults)");
    return 0;
}
