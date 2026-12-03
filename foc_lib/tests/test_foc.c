#include "foc.h"

#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* CRT abort opens an interactive dialog on Windows; failures must be headless. */
#undef assert
#define assert(test) ((test) ? (void)0 : test_failure(#test, __LINE__))
static void test_failure(const char *test, int line)
{
    fprintf(stderr, "FAIL line %d: %s\n", line, test);
    exit(1);
}

typedef struct {
    bool enabled;
    bool reject_enable;
    unsigned enables;
    unsigned writes;
    float duty[3];
} bridge_t;

typedef struct {
    foc_motor_t motor;
    bridge_t bridge;
    foc_sample_t sample;
} fixture_t;

static void write_pwm(void *context, float a, float b, float c)
{
    bridge_t *bridge = (bridge_t *)context;
    assert(isfinite(a) && isfinite(b) && isfinite(c));
    assert(a >= 0.0f && a <= 1.0f);
    assert(b >= 0.0f && b <= 1.0f);
    assert(c >= 0.0f && c <= 1.0f);
    bridge->duty[0] = a;
    bridge->duty[1] = b;
    bridge->duty[2] = c;
    ++bridge->writes;
}

static bool enable_pwm(void *context, bool enabled)
{
    bridge_t *bridge = (bridge_t *)context;
    if (enabled) {
        /* Enabling requires a valid vector to have been written first. */
        assert(bridge->duty[0] + bridge->duty[1] + bridge->duty[2] > 0.0f);
        if (bridge->reject_enable) return false;
        ++bridge->enables;
    }
    bridge->enabled = enabled;
    return true;
}

static void init_fixture(fixture_t *f, int direction)
{
    foc_config_t c;
    foc_port_t p;
    memset(f, 0, sizeof(*f));
    foc_default_config(&c);
    c.current_amp_per_count = 0.005f;
    c.current_loop.kp = 2.0f;
    c.current_loop.ki = 500.0f;
    c.speed_loop.kp = 0.2f;
    c.speed_loop.ki = 0.8f;
    c.position_loop.kp = 2.0f;
    c.position_loop.ki = 0.0f;
    c.torque_constant_nm_per_a = 0.1f;
    c.calibration_samples = 16U;
    c.alignment_ticks = 32U;
    c.encoder_timeout_ticks = 10U;
    c.encoder_direction = (int8_t)direction;
    p.context = &f->bridge;
    p.set_pwm = write_pwm;
    p.set_enabled = enable_pwm;
    p.sincos = NULL;
    assert(foc_init(&f->motor, &c, &p));
    f->sample.phase_b_adc = 2048U;
    f->sample.phase_c_adc = 2048U;
    f->sample.bus_voltage_v = 24.0f;
    assert(!f->bridge.enabled);
    assert(!foc_start(&f->motor));
}

static void tick(fixture_t *f)
{
    assert(foc_update_encoder(&f->motor, 0.0f, 0.0f));
    foc_step(&f->motor, &f->sample);
}

static void calibrate(fixture_t *f)
{
    unsigned i;
    assert(foc_calibrate_current(&f->motor));
    for (i = 0; i < f->motor.config.calibration_samples; ++i) {
        tick(f);
        assert(!f->bridge.enabled);
    }
    assert(f->motor.state == FOC_STOPPED);
    assert(f->motor.current_calibrated);
    assert(!foc_start(&f->motor));
}

static void align(fixture_t *f)
{
    unsigned i;
    float d = 0.0f;
    assert(foc_update_encoder(&f->motor, 0.0f, 0.0f));
    assert(foc_align(&f->motor));
    assert(!f->bridge.enabled);
    for (i = 0; i < f->motor.config.alignment_ticks; ++i) {
        /* Fast first-order electrical plant at theta=0 (L=1e-4, R=1):
         * the alignment-completion check requires the d-axis current to
         * actually establish, so the fixture must respond to the voltage. */
        float half = -0.5f * d;
        f->sample.phase_b_adc =
            (uint16_t)lroundf(2048.0f + half / f->motor.config.current_amp_per_count);
        f->sample.phase_c_adc =
            (uint16_t)lroundf(2048.0f + half / f->motor.config.current_amp_per_count);
        tick(f);
        d += (f->motor.telemetry.d_voltage_v - d) / 0.0001f *
             f->motor.config.current_period_s;
    }
    /* Bridge is off again: the plant no longer conducts. */
    f->sample.phase_b_adc = 2048U;
    f->sample.phase_c_adc = 2048U;
    assert(f->motor.state == FOC_STOPPED);
    assert(f->motor.aligned);
    assert(!f->bridge.enabled);
}

static void prepare(fixture_t *f)
{
    init_fixture(f, 1);
    calibrate(f);
    align(f);
    assert(foc_start(&f->motor));
}

static void test_lifecycle_and_independence(void)
{
    fixture_t a;
    fixture_t b;
    unsigned i;
    prepare(&a);
    prepare(&b);
    assert(foc_set_current(&a.motor, 1.0f));
    assert(foc_set_current(&b.motor, -0.7f));
    for (i = 0; i < 10U; ++i) { tick(&a); tick(&b); }
    assert(a.bridge.enabled && b.bridge.enabled);
    assert(a.motor.telemetry.q_voltage_v > 0.0f);
    assert(b.motor.telemetry.q_voltage_v < 0.0f);
    foc_stop(&a.motor);
    assert(!a.bridge.enabled && b.bridge.enabled);
    assert(a.motor.target == 0.0f);
    assert(a.motor.d_ctrl.integral == 0.0f && a.motor.q_ctrl.integral == 0.0f);
    a.sample.driver_fault = true;
    tick(&a);
    assert(a.motor.state == FOC_FAULTED);
    assert(b.motor.state == FOC_RUNNING);
    assert(!foc_start(&a.motor));
    assert(foc_clear_fault(&a.motor));
    assert(!foc_start(&a.motor));
    assert(!a.bridge.enabled);
    a.sample.driver_fault = false;
    align(&a);
    assert(foc_start(&a.motor));
}

static void test_fault_paths(void)
{
    fixture_t f;
    unsigned i;
    prepare(&f);
    tick(&f);
    for (i = 0; i <= f.motor.config.encoder_timeout_ticks; ++i)
        foc_step(&f.motor, &f.sample);
    assert(f.motor.faults & FOC_FAULT_ENCODER);
    assert(!f.bridge.enabled);

    prepare(&f);
    f.sample.bus_voltage_v = 0.0f;
    tick(&f);
    assert(f.motor.faults & FOC_FAULT_BUS);
    assert(!f.bridge.enabled);

    prepare(&f);
    f.sample.bus_voltage_v = NAN;
    tick(&f);
    assert(f.motor.faults & FOC_FAULT_BUS);
    assert(!f.bridge.enabled);

    prepare(&f);
    f.sample.phase_b_adc = 0U;
    tick(&f);
    assert(f.motor.faults & FOC_FAULT_ADC);
    assert(!f.motor.current_calibrated);
    assert(!f.bridge.enabled);

    prepare(&f);
    f.motor.config.current_filter_alpha = 0.001f;
    f.sample.phase_b_adc = 3000U;
    tick(&f);
    assert(f.motor.faults & FOC_FAULT_OVERCURRENT);
    assert(!f.bridge.enabled);

    prepare(&f);
    f.bridge.reject_enable = true;
    tick(&f);
    assert(f.motor.faults & FOC_FAULT_DRIVER);
    assert(!f.bridge.enabled);

    prepare(&f);
    tick(&f);
    assert(!foc_update_encoder(&f.motor, NAN, 0.0f));
    assert(f.motor.faults & FOC_FAULT_ENCODER);
    assert(!f.bridge.enabled);

    init_fixture(&f, 1);
    assert(foc_calibrate_current(&f.motor));
    f.sample.phase_b_adc = 20U;
    for (i = 0; i < f.motor.config.calibration_samples; ++i) tick(&f);
    assert(f.motor.faults & FOC_FAULT_ADC);
    assert(!f.bridge.enabled);

    /* Starved alignment: the plant never conducts (static zero-current
     * samples), so completion must refuse to mark the axis aligned. */
    init_fixture(&f, 1);
    calibrate(&f);
    assert(foc_update_encoder(&f.motor, 0.0f, 0.0f));
    assert(foc_align(&f.motor));
    for (i = 0; i < f.motor.config.alignment_ticks; ++i) tick(&f);
    assert(f.motor.state == FOC_FAULTED);
    assert(f.motor.faults & FOC_FAULT_CONFIG);
    assert(!f.motor.aligned);
    assert(!f.bridge.enabled);

    /* Torque armed with a valid Kt, then Kt cleared while stopped: the
     * next step must fault instead of dividing towards full current. */
    prepare(&f);
    assert(foc_set_torque(&f.motor, 0.1f));
    foc_stop(&f.motor);
    f.motor.config.torque_constant_nm_per_a = 0.0f;
    assert(foc_start(&f.motor));
    tick(&f);
    assert(f.motor.state == FOC_FAULTED);
    assert(f.motor.faults & FOC_FAULT_CONFIG);
    assert(f.motor.telemetry.q_target_a == 0.0f);
    assert(!f.bridge.enabled);
}

static void test_configuration_and_units(void)
{
    fixture_t f;
    foc_config_t c;
    foc_port_t p;
    init_fixture(&f, -1);
    assert(foc_update_encoder(&f.motor, 0.25f, -3.0f));
    foc_step(&f.motor, &f.sample);
    assert(fabsf(f.motor.telemetry.mechanical_speed_rad_s - 3.0f) < 0.0001f);
    assert(fabsf(f.motor.telemetry.mechanical_angle_rad - (FOC_TWO_PI - 0.25f)) < 0.0001f);
    c = f.motor.config;
    p = f.motor.port;
    c.current_period_s = 0.0f;
    assert(!foc_init(&f.motor, &c, &p));
    assert(f.motor.faults & FOC_FAULT_CONFIG);
    assert(!f.bridge.enabled);
    assert(!foc_clear_fault(&f.motor));

    prepare(&f);
    assert(!foc_set_current(&f.motor, NAN));
    assert(!foc_set_speed(&f.motor, INFINITY));
    assert(foc_set_torque(&f.motor, 0.1f));
    tick(&f);
    assert(fabsf(f.motor.telemetry.q_target_a - 1.0f) < 0.0001f);
    assert(foc_set_torque(&f.motor, 100.0f));
    tick(&f);
    assert(f.motor.telemetry.q_target_a <= f.motor.config.current_limit_a);
    foc_stop(&f.motor);
    f.motor.config.torque_constant_nm_per_a = 0.0f;
    assert(!foc_set_torque(&f.motor, 0.1f));
}

typedef struct {
    float d;
    float q;
    float speed;
    float angle;
    /* Constant load torque in N*m applied against q-axis torque. */
    float load;
} plant_t;

static void plant_step(fixture_t *f, plant_t *p, bool mechanical)
{
    float dt = f->motor.config.current_period_s;
    float theta = (float)f->motor.config.pole_pairs * p->angle;
    float alpha = p->d * cosf(theta) - p->q * sinf(theta);
    float beta = p->d * sinf(theta) + p->q * cosf(theta);
    float b = -0.5f * alpha + 0.866025403784f * beta;
    float c = -0.5f * alpha - 0.866025403784f * beta;
    f->sample.phase_b_adc = (uint16_t)lroundf(2048.0f + b / f->motor.config.current_amp_per_count);
    f->sample.phase_c_adc = (uint16_t)lroundf(2048.0f + c / f->motor.config.current_amp_per_count);
    assert(foc_update_encoder(&f->motor, p->angle, p->speed));
    foc_step(&f->motor, &f->sample);
    assert(f->motor.state == FOC_RUNNING);
    /* A simple R-L electrical plant; speed comes from torque and viscous drag. */
    p->d += (f->motor.telemetry.d_voltage_v - p->d) / 0.01f * dt;
    p->q += (f->motor.telemetry.q_voltage_v - p->q) / 0.01f * dt;
    if (mechanical) {
        p->speed += (0.1f * p->q - 0.005f * p->speed - p->load) / 0.01f * dt;
        p->angle = fmodf(p->angle + p->speed * dt, FOC_TWO_PI);
        if (p->angle < 0.0f) p->angle += FOC_TWO_PI;
    }
}

static void test_current_and_speed_closed_loops(void)
{
    fixture_t f;
    plant_t p = {0};
    unsigned i;
    prepare(&f);
    assert(foc_set_current(&f.motor, 1.0f));
    for (i = 0; i < 10000U; ++i) plant_step(&f, &p, false);
    assert(fabsf(p.q - 1.0f) < 0.025f);
    assert(fabsf(p.d) < 0.025f);
    assert(foc_set_torque(&f.motor, -0.1f));
    for (i = 0; i < 10000U; ++i) plant_step(&f, &p, false);
    assert(fabsf(p.q + 1.0f) < 0.025f);

    prepare(&f);
    memset(&p, 0, sizeof(p));
    assert(foc_set_speed(&f.motor, 20.0f));
    for (i = 0; i < 160000U; ++i) plant_step(&f, &p, true);
    assert(fabsf(p.speed - 20.0f) < 0.2f);
    assert(fabsf(p.q - 1.0f) < 0.1f);
    assert(foc_set_speed(&f.motor, -10.0f));
    for (i = 0; i < 160000U; ++i) plant_step(&f, &p, true);
    assert(fabsf(p.speed + 10.0f) < 0.2f);
}

static void test_position_closed_loop(void)
{
    fixture_t f;
    plant_t p = {0};
    unsigned i;
    float minimum_speed = 0.0f;

    /* Step to 1 rad through the position -> speed -> current cascade. */
    prepare(&f);
    assert(foc_set_position(&f.motor, 1.0f));
    assert(f.motor.mode == FOC_MODE_POSITION);
    assert(fabsf(f.motor.telemetry.position_target_rad - 1.0f) < 0.0001f);
    for (i = 0; i < 400000U; ++i) plant_step(&f, &p, true);
    assert(fabsf(p.angle - 1.0f) < 0.01f);
    assert(fabsf(f.motor.telemetry.position_error_rad) < 0.01f);
    assert(fabsf(p.speed) < 0.02f);

    /* Shortest arc: 6.2 rad is reached by moving backwards from 1 rad. */
    assert(foc_set_position(&f.motor, 6.2f));
    for (i = 0; i < 400000U; ++i) {
        plant_step(&f, &p, true);
        if (p.speed < minimum_speed) minimum_speed = p.speed;
    }
    assert(minimum_speed < -0.1f);
    assert(fabsf(p.angle - 6.2f) < 0.02f);

    /* Multi-turn commands wrap to one mechanical turn. */
    assert(foc_set_position(&f.motor, FOC_TWO_PI + 5.0f));
    assert(fabsf(f.motor.telemetry.position_target_rad - 5.0f) < 0.0001f);
    for (i = 0; i < 400000U; ++i) plant_step(&f, &p, true);
    assert(fabsf(p.angle - 5.0f) < 0.02f);

    /* Constant load: the speed integral supplies holding torque, so the
     * P-only position loop still settles with zero steady-state error. */
    p.load = 0.02f;
    for (i = 0; i < 400000U; ++i) plant_step(&f, &p, true);
    assert(fabsf(f.motor.telemetry.position_error_rad) < 0.01f);
    assert(p.q > 0.1f);

    /* Position integral anti-windup, and mode-switch state hygiene. */
    foc_stop(&f.motor);
    assert(foc_set_position(&f.motor, 1.0f));
    assert(foc_start(&f.motor));
    f.motor.config.position_loop.ki = 2.0f;
    for (i = 0; i < 200000U; ++i) plant_step(&f, &p, true);
    assert(fabsf(f.motor.telemetry.position_error_rad) < 0.01f);
    assert(fabsf(f.motor.position_ctrl.integral) <= f.motor.config.speed_limit_rad_s);
    assert(foc_set_speed(&f.motor, 3.0f));
    assert(f.motor.position_ctrl.integral == 0.0f);
    assert(f.motor.telemetry.position_target_rad == 0.0f);
    assert(f.motor.telemetry.position_error_rad == 0.0f);
    for (i = 0; i < 200000U; ++i) plant_step(&f, &p, true);
    assert(fabsf(p.speed - 3.0f) < 0.05f);
    assert(f.motor.mode == FOC_MODE_SPEED);

    /* Invalid commands leave the wrapped target untouched. */
    assert(!foc_set_position(&f.motor, NAN));
    assert(!foc_set_position(&f.motor, INFINITY));
    assert(f.motor.telemetry.q_target_a <= f.motor.config.current_limit_a);
}

/* First-order plant: xdot = -a*x + b*u + d, used for direct foc_ctrl tests. */
static float ctrl_plant_step(float *x, float a, float b, float u, float d,
                             float dt)
{
    *x += (-a * *x + b * u + d) * dt;
    return *x;
}

static void test_ctrl_library(void)
{
    const float dt = 0.001f;
    unsigned i;
    float x;
    foc_ctrl_t c;
    foc_ctrl_cfg_t cfg;
    float u;
    float prev_u;
    float max_jump;

    /* LADRC rejects a constant disturbance; plain P cannot. */
    foc_ctrl_reset(&c);
    cfg.algo = FOC_CTRL_LADRC;
    cfg.kp = 0.0f; cfg.ki = 0.0f; cfg.kd = 0.0f;
    cfg.b0 = 3.0f; cfg.wc = 20.0f; cfg.wo = 100.0f;
    cfg.k_switch = 0.0f; cfg.phi = 1.0f;
    x = 0.0f;
    for (i = 0; i < 5000U; ++i)
        u = foc_ctrl_step(&c, &cfg, dt, 1.0f, ctrl_plant_step(&x, 2.0f, 3.0f, c.u_prev, 0.5f, dt), -10.0f, 10.0f);
    assert(fabsf(x - 1.0f) < 0.005f);

    foc_ctrl_reset(&c);
    cfg.algo = FOC_CTRL_PID;
    cfg.kp = 2.0f; cfg.ki = 0.0f; cfg.kd = 0.0f;
    x = 0.0f;
    for (i = 0; i < 5000U; ++i)
        u = foc_ctrl_step(&c, &cfg, dt, 1.0f, ctrl_plant_step(&x, 2.0f, 3.0f, u, 0.5f, dt), -10.0f, 10.0f);
    assert(fabsf(x - 1.0f) > 0.1f);

    /* LADRC survives output saturation without windup and recovers. */
    foc_ctrl_reset(&c);
    cfg.algo = FOC_CTRL_LADRC;
    cfg.b0 = 3.0f; cfg.wc = 20.0f; cfg.wo = 100.0f;
    x = 0.0f;
    for (i = 0; i < 3000U; ++i)
        u = foc_ctrl_step(&c, &cfg, dt, 1.0f, ctrl_plant_step(&x, 2.0f, 3.0f, u, 0.0f, dt), -0.2f, 0.2f);
    assert(u <= 0.2001f);
    assert(x < 0.6f);
    for (i = 0; i < 6000U; ++i)
        u = foc_ctrl_step(&c, &cfg, dt, 1.0f, ctrl_plant_step(&x, 2.0f, 3.0f, u, 0.0f, dt), -10.0f, 10.0f);
    assert(fabsf(x - 1.0f) < 0.005f);

    /* SMC converges with a smooth (chattering-free) control signal. */
    foc_ctrl_reset(&c);
    cfg.algo = FOC_CTRL_SMC;
    cfg.kp = 1.0f; cfg.k_switch = 0.5f; cfg.phi = 0.05f;
    x = 0.0f;
    prev_u = 0.0f;
    max_jump = 0.0f;
    for (i = 0; i < 5000U; ++i) {
        u = foc_ctrl_step(&c, &cfg, dt, 1.0f, ctrl_plant_step(&x, 2.0f, 3.0f, u, 0.5f, dt), -10.0f, 10.0f);
        if (i > 4500U && fabsf(u - prev_u) > max_jump) max_jump = fabsf(u - prev_u);
        prev_u = u;
    }
    assert(fabsf(x - 1.0f) < 0.06f);
    assert(max_jump < 0.02f);

    /* PID integral stays bounded while saturated, then recovers. */
    foc_ctrl_reset(&c);
    cfg.algo = FOC_CTRL_PID;
    cfg.kp = 1.0f; cfg.ki = 2.0f; cfg.kd = 0.0f;
    x = 0.0f;
    for (i = 0; i < 1000U; ++i)
        u = foc_ctrl_step(&c, &cfg, dt, 1.0f, ctrl_plant_step(&x, 1.0f, 1.0f, u, 0.0f, dt), -0.5f, 0.5f);
    assert(u <= 0.5001f);
    assert(fabsf(c.integral) <= 0.5001f);
    for (i = 0; i < 5000U; ++i)
        u = foc_ctrl_step(&c, &cfg, dt, 1.0f, ctrl_plant_step(&x, 1.0f, 1.0f, u, 0.0f, dt), -10.0f, 10.0f);
    assert(fabsf(x - 1.0f) < 0.01f);

    /* Malformed configurations are rejected and return a safe zero. */
    assert(!foc_ctrl_cfg_valid(NULL));
    cfg.algo = (foc_ctrl_algo_t)7;
    assert(!foc_ctrl_cfg_valid(&cfg));
    cfg.algo = FOC_CTRL_LADRC;
    cfg.b0 = 0.0f;
    assert(!foc_ctrl_cfg_valid(&cfg));
    cfg.algo = FOC_CTRL_PID;
    cfg.kp = 1.0f; cfg.ki = 0.0f; cfg.kd = 0.0f;
    assert(foc_ctrl_step(&c, &cfg, 0.0f, 1.0f, 0.0f, -1.0f, 1.0f) == 0.0f);
    assert(foc_ctrl_step(NULL, &cfg, dt, 1.0f, 0.0f, -1.0f, 1.0f) == 0.0f);
    (void)u;
}

/* Fixture with per-loop algorithm overrides applied before start. */
static void prepare_with(fixture_t *f, void (*tune)(foc_config_t *c))
{
    init_fixture(f, 1);
    calibrate(f);
    align(f);
    if (tune != NULL) tune(&f->motor.config);
    assert(foc_start(&f->motor));
}

static void tune_current_ladrc(foc_config_t *c)
{
    c->current_loop.algo = FOC_CTRL_LADRC;
    /* Plant: di/dt = (V - R*i)/L with tau = 0.01 s -> b0 = 100. */
    c->current_loop.b0 = 100.0f;
    c->current_loop.wc = 500.0f;
    c->current_loop.wo = 2000.0f;
}

static void tune_speed_ladrc(foc_config_t *c)
{
    c->speed_loop.algo = FOC_CTRL_LADRC;
    /* Plant: dv/dt = 10*Iq - 0.5*v - 100*load -> b0 = 10. */
    c->speed_loop.b0 = 10.0f;
    c->speed_loop.wc = 30.0f;
    c->speed_loop.wo = 150.0f;
}

static void tune_speed_smc(foc_config_t *c)
{
    c->speed_loop.algo = FOC_CTRL_SMC;
    c->speed_loop.kp = 1.0f;
    c->speed_loop.k_switch = 2.0f;
    c->speed_loop.phi = 0.5f;
}

static void tune_position_ladrc(foc_config_t *c)
{
    c->position_loop.algo = FOC_CTRL_LADRC;
    /* Speed command to angle is nearly a unit gain once the inner loop
     * tracks; both LADRC bandwidths must stay well below the inner speed
     * loop, otherwise the observer fights the unmodeled inner lag. */
    c->position_loop.b0 = 1.0f;
    c->position_loop.wc = 0.5f;
    c->position_loop.wo = 3.0f;
}

static void tune_position_smc(foc_config_t *c)
{
    c->position_loop.algo = FOC_CTRL_SMC;
    /* Effective stiffness inside the boundary layer is kp + k_switch/phi;
     * keep it comparable to the inner speed-loop bandwidth. */
    c->position_loop.kp = 0.5f;
    c->position_loop.k_switch = 0.5f;
    c->position_loop.phi = 0.5f;
}

static void test_algorithm_selection_and_switching(void)
{
    fixture_t f;
    plant_t p = {0};
    unsigned i;

    /* Current loop under LADRC. */
    prepare_with(&f, tune_current_ladrc);
    assert(f.motor.config.current_loop.algo == FOC_CTRL_LADRC);
    assert(foc_set_current(&f.motor, 1.0f));
    for (i = 0; i < 10000U; ++i) plant_step(&f, &p, false);
    assert(fabsf(p.q - 1.0f) < 0.02f);
    assert(fabsf(f.motor.telemetry.d_current_a) < 0.05f);

    /* Speed loop under LADRC, also with a constant load torque. */
    prepare_with(&f, tune_speed_ladrc);
    memset(&p, 0, sizeof(p));
    assert(foc_set_speed(&f.motor, 20.0f));
    for (i = 0; i < 160000U; ++i) plant_step(&f, &p, true);
    assert(fabsf(p.speed - 20.0f) < 0.2f);
    p.load = 0.02f;
    for (i = 0; i < 160000U; ++i) plant_step(&f, &p, true);
    assert(fabsf(p.speed - 20.0f) < 0.2f);

    /* Live algorithm swap on the speed loop: PID running, switch to LADRC. */
    prepare_with(&f, NULL);
    memset(&p, 0, sizeof(p));
    assert(foc_set_speed(&f.motor, 20.0f));
    for (i = 0; i < 160000U; ++i) plant_step(&f, &p, true);
    assert(fabsf(p.speed - 20.0f) < 0.2f);
    tune_speed_ladrc(&f.motor.config);
    foc_ctrl_reset(&f.motor.speed_ctrl);
    for (i = 0; i < 160000U; ++i) plant_step(&f, &p, true);
    assert(fabsf(p.speed - 20.0f) < 0.2f);

    /* Speed loop under SMC (bounded residual error by design). */
    prepare_with(&f, tune_speed_smc);
    memset(&p, 0, sizeof(p));
    assert(foc_set_speed(&f.motor, 20.0f));
    for (i = 0; i < 160000U; ++i) plant_step(&f, &p, true);
    assert(fabsf(p.speed - 20.0f) < 0.5f);

    /* Position loop under LADRC and under SMC. */
    prepare_with(&f, tune_position_ladrc);
    memset(&p, 0, sizeof(p));
    assert(foc_set_position(&f.motor, 1.0f));
    for (i = 0; i < 400000U; ++i) plant_step(&f, &p, true);
    assert(fabsf(p.angle - 1.0f) < 0.01f);
    foc_stop(&f.motor);

    prepare_with(&f, tune_position_smc);
    memset(&p, 0, sizeof(p));
    assert(foc_set_position(&f.motor, 2.5f));
    for (i = 0; i < 400000U; ++i) plant_step(&f, &p, true);
    assert(fabsf(f.motor.telemetry.position_error_rad) < 0.02f);

    /* Invalid algorithm configuration fails initialization. */
    init_fixture(&f, 1);
    f.motor.config.current_loop.algo = (foc_ctrl_algo_t)7;
    {
        foc_config_t broken = f.motor.config;
        foc_port_t port = f.motor.port;
        assert(!foc_init(&f.motor, &broken, &port));
        assert(f.motor.faults & FOC_FAULT_CONFIG);
    }
    init_fixture(&f, 1);
    {
        foc_config_t broken = f.motor.config;
        foc_port_t port = f.motor.port;
        broken.speed_loop.algo = FOC_CTRL_LADRC;
        broken.speed_loop.b0 = 0.0f;
        assert(!foc_init(&f.motor, &broken, &port));
        assert(f.motor.faults & FOC_FAULT_CONFIG);
    }
}
static void test_voltage_saturation_and_recovery(void)
{
    fixture_t f;
    unsigned i;
    float maximum;
    prepare(&f);
    f.motor.config.current_loop.kp = 100.0f;
    f.motor.config.modulation_limit = 0.65f;
    f.sample.bus_voltage_v = 8.0f;
    maximum = 8.0f * 0.57735026919f * f.motor.config.modulation_limit;
    assert(foc_set_current(&f.motor, 2.0f));
    for (i = 0; i < 4000U; ++i) {
        /* Force both axes into saturation; protection remains below its limit. */
        f.sample.phase_b_adc = 2148U;
        f.sample.phase_c_adc = 2148U;
        assert(foc_update_encoder(&f.motor, (float)i * 0.013f, 0.0f));
        foc_step(&f.motor, &f.sample);
        assert(hypotf(f.motor.telemetry.d_voltage_v,
                      f.motor.telemetry.q_voltage_v) <= maximum + 0.0001f);
        assert(fabsf(f.motor.d_ctrl.integral) <= maximum);
        assert(fabsf(f.motor.q_ctrl.integral) <= maximum);
        {
            float high = fmaxf(f.bridge.duty[0], fmaxf(f.bridge.duty[1], f.bridge.duty[2]));
            float low = fminf(f.bridge.duty[0], fminf(f.bridge.duty[1], f.bridge.duty[2]));
            assert(high - low <= 0.650001f);
            assert(low >= 0.174999f && high <= 0.825001f);
        }
    }
    assert(f.motor.telemetry.saturation_count > 0U);
    assert(foc_set_current(&f.motor, -2.0f));
    tick(&f);
    assert(f.motor.telemetry.q_voltage_v < 0.0f);
    foc_stop(&f.motor);
    assert(f.motor.q_ctrl.integral == 0.0f && f.motor.d_ctrl.integral == 0.0f);
    assert(!f.bridge.enabled);
}

static void test_nonfinite_targets(void)
{
    fixture_t f;
    unsigned i;
    const float bad[] = { NAN, INFINITY, -INFINITY };
    for (i = 0; i < 3; ++i) {
        prepare(&f);
        assert(!foc_set_current(&f.motor, bad[i]));
        assert(!foc_set_speed(&f.motor, bad[i]));
        assert(!foc_set_position(&f.motor, bad[i]));
        f.motor.target = bad[i]; /* Runtime corruption must not clamp to full current. */
        tick(&f);
        assert(f.motor.state == FOC_FAULTED);
        assert(f.motor.faults & FOC_FAULT_NUMERIC);
        assert(!f.bridge.enabled);
        assert(f.motor.telemetry.q_target_a == 0.0f);
    }
    prepare(&f);
    f.motor.mode = FOC_MODE_TORQUE;
    f.motor.target = FLT_MAX; /* Finite inputs can overflow during Nm/A conversion. */
    tick(&f);
    assert(f.motor.faults & FOC_FAULT_NUMERIC);
    assert(!f.bridge.enabled);
    for (i = 0; i < FOC_CTRL_ALGO_COUNT; ++i) {
        prepare(&f);
        assert(foc_set_speed(&f.motor, 2.0f));
        f.motor.config.speed_loop.algo = (foc_ctrl_algo_t)i;
        f.motor.config.speed_loop.kp = FLT_MAX;
        f.motor.config.speed_loop.wc = FLT_MAX;
        f.motor.config.speed_loop.b0 = 1.0f;
        tick(&f);
        assert(f.motor.faults & FOC_FAULT_NUMERIC);
        assert(!f.bridge.enabled);
    }
    prepare(&f);
    assert(foc_set_position(&f.motor, 1.0f));
    f.motor.position_ctrl.integral = INFINITY;
    tick(&f);
    assert(f.motor.faults & FOC_FAULT_NUMERIC);
    assert(!f.bridge.enabled);
    prepare(&f);
    assert(foc_set_speed(&f.motor, 1.0f));
    f.motor.speed_ctrl.integral = INFINITY;
    tick(&f);
    assert(f.motor.faults & FOC_FAULT_NUMERIC);
    assert(!f.bridge.enabled);
}

/* Catches zero-seeded derivative/observer memory causing a false startup kick. */
static void test_first_measurement_initialization(void)
{
    foc_config_t config;
    foc_ctrl_t ctrl;
    foc_default_config(&config);
    config.position_loop.kp = 2.0f;
    config.position_loop.kd = 0.2f;
    foc_ctrl_reset(&ctrl);
    assert(fabsf(foc_ctrl_step(&ctrl, &config.position_loop, 0.001f,
                              2.0f, 2.0f, -10.0f, 10.0f)) < 0.0001f);
    config.position_loop.algo = FOC_CTRL_LADRC;
    foc_ctrl_reset(&ctrl);
    assert(fabsf(foc_ctrl_step(&ctrl, &config.position_loop, 0.001f,
                              2.0f, 2.0f, -10.0f, 10.0f)) < 0.0001f);
}

/* Catches START trusting config mutated after init, and recalibration erasing
 * an independently verified commutation offset. */
static void test_start_validation_and_calibration_trust(void)
{
    fixture_t f;
    foc_motor_t snapshot;
    unsigned i;
    prepare(&f);
    foc_stop(&f.motor);
    f.motor.config.current_filter_alpha = 0.0f;
    snapshot = f.motor;
    assert(!foc_start(&f.motor));
    assert(memcmp(&snapshot, &f.motor, sizeof(snapshot)) == 0);
    f.motor.config.current_filter_alpha = 1.0f;
    f.motor.electrical_offset_rad = 1.23f;
    assert(foc_calibrate_current(&f.motor));
    assert(f.motor.aligned);
    for (i = 0; i < f.motor.config.calibration_samples; ++i) tick(&f);
    assert(f.motor.current_calibrated && f.motor.aligned);
    assert(fabsf(f.motor.electrical_offset_rad - 1.23f) < 0.000001f);
    assert(foc_start(&f.motor));
}

/* Catches out-of-range float-to-int conversion in wrapping finite angles. */
static void test_huge_finite_angles(void)
{
    fixture_t f;
    unsigned i;
    const float angles[] = { FLT_MAX, -FLT_MAX, 1.0e20f, -1.0e20f };
    init_fixture(&f, 1);
    for (i = 0; i < sizeof(angles)/sizeof(angles[0]); ++i) {
        assert(foc_set_position(&f.motor, angles[i]));
        assert(f.motor.target >= 0.0f && f.motor.target < FOC_TWO_PI);
        assert(foc_update_encoder(&f.motor, angles[i], 0.0f));
        assert(f.motor.encoder_angle_rad >= 0.0f && f.motor.encoder_angle_rad < FOC_TWO_PI);
    }
}

/* Catches partial commits, inactive-PID checks rejecting LADRC, and using
 * current dt for slower outer-loop observer limits. */
static void test_atomic_configuration(void)
{
    fixture_t f;
    foc_config_t c;
    foc_motor_t before;
    init_fixture(&f, 1);
    assert(!foc_config_valid(NULL));
    c = f.motor.config;
    assert(foc_config_valid(&c));
    c.current_loop.kp = 0.0f;
    c.current_loop.ki = 0.0f;
    assert(!foc_config_valid(&c));
    c.current_loop.algo = FOC_CTRL_LADRC;
    assert(foc_config_valid(&c));
    c.current_loop.wo = 10001.0f;
    assert(!foc_config_valid(&c));
    c.current_loop.wo = 10000.0f;
    assert(foc_config_valid(&c));
    c.speed_loop.algo = FOC_CTRL_LADRC;
    c.speed_loop.wo = 501.0f;
    assert(!foc_config_valid(&c));
    c.speed_loop.wo = 500.0f;
    assert(foc_config_valid(&c));
    c.position_loop.algo = FOC_CTRL_LADRC;
    c.position_loop.wc = 501.0f;
    assert(!foc_config_valid(&c));
    c.position_loop.algo = FOC_CTRL_PID; /* inactive bandwidth may be edited */
    assert(foc_config_valid(&c));
    c.current_loop.algo = FOC_CTRL_SMC;
    c.current_loop.k_switch = 1.0f;
    assert(foc_config_valid(&c));
    c.current_loop.k_switch = 0.0f;
    assert(!foc_config_valid(&c));
    before = f.motor;
    assert(!foc_apply_config(&f.motor, &c));
    assert(memcmp(&before, &f.motor, sizeof(before)) == 0);
    assert(!foc_apply_config(&f.motor, NULL));
    assert(!foc_apply_config(NULL, &c));

    prepare(&f);
    c = f.motor.config;
    c.speed_loop.kp += 0.01f;
    before = f.motor;
    assert(!foc_apply_config(&f.motor, &c));
    assert(memcmp(&before, &f.motor, sizeof(before)) == 0);
    foc_stop(&f.motor);
    f.motor.target = 1.0f;
    f.motor.speed_ctrl.integral = 0.25f;
    assert(foc_apply_config(&f.motor, &c));
    assert(f.motor.target == 0.0f && f.motor.speed_ctrl.integral == 0.0f);
    assert(f.motor.aligned && f.motor.current_calibrated);
    c.pole_pairs++;
    assert(foc_apply_config(&f.motor, &c));
    assert(!f.motor.aligned && f.motor.current_calibrated);
    f.motor.aligned = true;
    c.encoder_direction = -1;
    assert(foc_apply_config(&f.motor, &c));
    assert(!f.motor.aligned && !f.motor.encoder_valid);
    c.current_amp_per_count *= 2.0f;
    assert(foc_apply_config(&f.motor, &c));
    assert(!f.motor.current_calibrated);
}

/* A wrapped measurement must never look like a full-turn physical jump to
 * derivative or observer state. Outputs, rather than state layout, prove it. */
static void test_position_measurement_continuity(void)
{
    fixture_t f;
    unsigned algorithm;
    unsigned direction;
    for (algorithm = 0; algorithm < 2U; ++algorithm) {
        for (direction = 0; direction < 2U; ++direction) {
            float first = direction == 0U ? 6.27f : 0.01f;
            float second = direction == 0U ? 0.003f : 6.28f;
            float target = direction == 0U ? 0.02f : 6.26f;
            prepare(&f);
            foc_stop(&f.motor);
            f.motor.config.current_period_s = 0.001f;
            f.motor.config.speed_divider = 1U;
            f.motor.config.position_loop.algo = (foc_ctrl_algo_t)algorithm;
            f.motor.config.position_loop.kd = 0.01f;
            f.motor.config.position_loop.b0 = 1.0f;
            f.motor.config.position_loop.wc = 10.0f;
            f.motor.config.position_loop.wo = 50.0f;
            assert(foc_set_position(&f.motor, target));
            assert(foc_update_encoder(&f.motor, first, 0.0f));
            assert(foc_start(&f.motor));
            foc_step(&f.motor, &f.sample);
            assert(fabsf(f.motor.telemetry.q_target_a) < 0.5f);
            assert(foc_update_encoder(&f.motor, second, 0.0f));
            foc_step(&f.motor, &f.sample);
            assert(fabsf(f.motor.telemetry.q_target_a) < 0.5f);
            assert(fabsf(f.motor.telemetry.position_error_rad) < 0.03f);
        }
    }
}

/* Deterministic regression model, not a hardware stability proof:
 * R=1 ohm, L=10 mH, Kt=0.1 Nm/A, J=0.01 kg m^2, drag=0.005.
 * Every triple traverses zero both ways from a nonzero initial position,
 * rejects a running transaction, then rejects an invalid stopped one. */
static void test_all_algorithm_triples(void)
{
    fixture_t f;
    foc_config_t baseline;
    unsigned current, speed, position, i;
    prepare(&f);
    foc_stop(&f.motor);
    baseline = f.motor.config;
    for (current = 0U; current < 3U; ++current) {
        for (speed = 0U; speed < 3U; ++speed) {
            for (position = 0U; position < 3U; ++position) {
                foc_config_t candidate = baseline;
                foc_motor_t before;
                plant_t p = {0};
                unsigned writes;
                candidate.current_loop.algo = (foc_ctrl_algo_t)current;
                if (current == 1U) tune_current_ladrc(&candidate);
                if (current == 2U) {
                    candidate.current_loop.kp = 2.0f;
                    candidate.current_loop.k_switch = 1.0f;
                    candidate.current_loop.phi = 0.1f;
                }
                if (speed == 1U) tune_speed_ladrc(&candidate);
                if (speed == 2U) tune_speed_smc(&candidate);
                if (position == 1U) tune_position_ladrc(&candidate);
                if (position == 2U) tune_position_smc(&candidate);
                assert(foc_apply_config(&f.motor, &candidate));
                assert(f.motor.target == 0.0f && f.motor.speed_count == 0U);
                p.angle = 6.2f;
                assert(foc_update_encoder(&f.motor, p.angle, 0.0f));
                assert(foc_set_position(&f.motor, 0.15f));
                assert(foc_start(&f.motor));
                before = f.motor;
                writes = f.bridge.writes;
                assert(!foc_apply_config(&f.motor, &baseline));
                assert(memcmp(&before, &f.motor, sizeof(before)) == 0);
                assert(f.bridge.writes == writes);
                for (i = 0; i < 300000U; ++i) plant_step(&f, &p, true);
                if (!(fabsf(f.motor.telemetry.position_error_rad) < 0.035f)) {
                    fprintf(stderr, "matrix positive %u/%u/%u: angle=%g error=%g\n",
                            current, speed, position, p.angle,
                            f.motor.telemetry.position_error_rad);
                    exit(1);
                }
                /* Known mechanical load and a one-off speed perturbation. */
                p.load = 0.01f;
                p.speed += 1.0f;
                for (i = 0; i < 400000U; ++i) plant_step(&f, &p, true);
                if (!(fabsf(f.motor.telemetry.position_error_rad) < 0.04f)) {
                    fprintf(stderr, "matrix load %u/%u/%u: angle=%g error=%g speed=%g\n",
                            current, speed, position, p.angle,
                            f.motor.telemetry.position_error_rad, p.speed);
                    exit(1);
                }
                assert(foc_set_position(&f.motor, 6.05f));
                for (i = 0; i < 300000U; ++i) plant_step(&f, &p, true);
                if (!(fabsf(f.motor.telemetry.position_error_rad) < 0.035f)) {
                    fprintf(stderr, "matrix negative %u/%u/%u: angle=%g error=%g\n",
                            current, speed, position, p.angle,
                            f.motor.telemetry.position_error_rad);
                    exit(1);
                }
                assert(fabsf(p.speed) < 0.05f);
                foc_stop(&f.motor);
                candidate.speed_loop.algo = FOC_CTRL_LADRC;
                candidate.speed_loop.wo = 501.0f;
                before = f.motor;
                assert(!foc_apply_config(&f.motor, &candidate));
                assert(memcmp(&before, &f.motor, sizeof(before)) == 0);
            }
        }
    }
}

/* Speed is the same active inner cascade in SPEED and POSITION. Under an
 * unchanged zero-speed request, changing only the source of that request must
 * not discard the load compensation which the motor has already established. */
static void test_running_mode_commands(void)
{
    fixture_t f, reference;
    plant_t p;
    unsigned algorithm, i, enables, writes;
    for (algorithm=0U; algorithm<3U; ++algorithm) {
        float angle, speed;
        foc_ctrl_t d_before, q_before;
        foc_motor_t before;
        prepare(&f);
        memset(&p,0,sizeof(p));
        p.load=0.02f;
        if (algorithm==1U) tune_speed_ladrc(&f.motor.config);
        if (algorithm==2U) tune_speed_smc(&f.motor.config);
        assert(foc_set_speed(&f.motor,0.0f));
        for(i=0U;i<200000U;++i) plant_step(&f,&p,true);
        assert(fabsf(f.motor.telemetry.q_target_a)>0.1f);
        reference=f; reference.motor.port.context=&reference.bridge;
        angle=f.motor.telemetry.mechanical_angle_rad;
        speed=f.motor.telemetry.mechanical_speed_rad_s;
        enables=f.bridge.enables; writes=f.bridge.writes;
        d_before=f.motor.d_ctrl; q_before=f.motor.q_ctrl;
        assert(foc_set_position(&f.motor,angle));
        assert(f.bridge.enabled && f.bridge.enables==enables && f.bridge.writes==writes);
        assert(memcmp(&d_before,&f.motor.d_ctrl,sizeof(d_before))==0);
        assert(memcmp(&q_before,&f.motor.q_ctrl,sizeof(q_before))==0);
        /* Compare applied current to an uninterrupted loaded speed controller,
         * preserving its actual outer-loop schedule as well as its state. */
        for(i=0U;i<40U;++i) {
            assert(foc_update_encoder(&f.motor,angle,speed));
            assert(foc_update_encoder(&reference.motor,angle,speed));
            foc_step(&f.motor,&f.sample); foc_step(&reference.motor,&reference.sample);
            assert(fabsf(f.motor.telemetry.q_target_a-reference.motor.telemetry.q_target_a)<0.0001f);
        }
        assert(foc_set_speed(&f.motor,0.0f));
        assert(foc_update_encoder(&f.motor,angle,speed));
        assert(foc_update_encoder(&reference.motor,angle,speed));
        foc_step(&f.motor,&f.sample); foc_step(&reference.motor,&reference.sample);
        assert(fabsf(f.motor.telemetry.q_target_a-reference.motor.telemetry.q_target_a)<0.0001f);
        assert(f.motor.telemetry.position_target_rad==0.0f && f.motor.telemetry.position_error_rad==0.0f);

        /* Direct torque requests remain explicit Nm/current commands; they
         * neither stop the running bridge nor retain an old speed objective. */
        assert(foc_set_torque(&f.motor,-0.05f));
        tick(&f);
        assert(f.motor.mode==FOC_MODE_TORQUE && fabsf(f.motor.telemetry.q_target_a+0.5f)<0.0001f);
        assert(foc_set_torque(&f.motor,1000.0f));
        tick(&f);
        assert(f.motor.telemetry.q_target_a==f.motor.config.current_limit_a);
        assert(foc_set_speed(&f.motor,1000.0f));
        tick(&f);
        assert(f.motor.mode==FOC_MODE_SPEED && f.motor.target==f.motor.config.speed_limit_rad_s);
        assert(fabsf(f.motor.telemetry.q_target_a)<=f.motor.config.current_limit_a);
        assert(foc_set_position(&f.motor,FOC_TWO_PI+0.02f));
        tick(&f);
        assert(f.motor.mode==FOC_MODE_POSITION && fabsf(f.motor.target-0.02f)<0.00001f);
        assert(f.motor.state==FOC_RUNNING && f.bridge.enabled && f.bridge.enables==enables);
        before=f.motor;
        assert(!foc_set_torque(&f.motor,NAN));
        assert(!foc_set_speed(&f.motor,INFINITY));
        assert(!foc_set_position(&f.motor,NAN));
        assert(memcmp(&before,&f.motor,sizeof(before))==0);
    }
    /* Switching the source of an equivalent speed request between scheduled
     * outer-loop ticks must not run a full-dt PID/observer update early. Use
     * changing measurements and PID derivative/LADRC state to expose timing
     * errors which a constant steady-state measurement cannot reveal. */
    for(algorithm=0U;algorithm<2U;++algorithm) {
        unsigned phase, reverse;
        for(reverse=0U;reverse<2U;++reverse) {
            for(phase=1U;phase<20U;++phase) {
                float angle=0.2f, speed=0.5f;
                prepare(&f);
                if(algorithm==0U) f.motor.config.speed_loop.kd=0.1f;
                else tune_speed_ladrc(&f.motor.config);
                assert(foc_set_speed(&f.motor,1.0f));
                if(reverse) assert(foc_set_position(&f.motor,angle+0.5f));
                for(i=0U;i<phase;++i) {
                    speed+=0.01f;
                    angle+=speed*f.motor.config.current_period_s;
                    if(reverse) assert(foc_set_position(&f.motor,angle+0.5f));
                    assert(foc_update_encoder(&f.motor,angle,speed));
                    foc_step(&f.motor,&f.sample);
                }
                reference=f;reference.motor.port.context=&reference.bridge;
                if(reverse) assert(foc_set_speed(&f.motor,1.0f));
                else assert(foc_set_position(&f.motor,angle+0.5f));
                for(i=phase;i<20U;++i) {
                    speed+=0.01f;
                    angle+=speed*f.motor.config.current_period_s;
                    assert(foc_update_encoder(&f.motor,angle,speed));
                    assert(foc_update_encoder(&reference.motor,angle,speed));
                    foc_step(&f.motor,&f.sample);
                    foc_step(&reference.motor,&reference.sample);
                    assert(fabsf(f.motor.telemetry.q_target_a-reference.motor.telemetry.q_target_a)<0.0001f);
                }
            }
        }
    }
}

/* Gain writes may change only the selected config triple: clearing observer,
 * integral, held output or divider phase would violate this comparison. */
static void test_runtime_gains(void)
{
    fixture_t f;
    foc_motor_t expected, before;
    foc_ctrl_cfg_t candidate;
    unsigned algo, loop, phase;
    const float values[3][3]={{0.3f,0.5f,0.01f},{100.0f,10.0f,30.0f},{0.4f,0.2f,0.05f}};
    for(algo=0;algo<3;algo++) for(loop=0;loop<3;loop++) {
        prepare(&f);tick(&f);
        f.motor.mode=FOC_MODE_POSITION;
        f.motor.config.current_loop.algo=(foc_ctrl_algo_t)algo;
        f.motor.config.speed_loop.algo=(foc_ctrl_algo_t)algo;
        f.motor.config.position_loop.algo=(foc_ctrl_algo_t)algo;
        f.motor.d_ctrl.integral=0.7f;f.motor.q_ctrl.z2=2.0f;
        f.motor.speed_ctrl.u_prev=0.8f;f.motor.position_ctrl.prev_meas=1.2f;
        f.motor.speed_count=7U;f.motor.target=0.4f;
        before=f.motor;expected=before;
        assert(foc_prepare_runtime_gains(&f.motor.config,(uint8_t)loop,(foc_ctrl_algo_t)algo,values[algo],&candidate));
        /* Derive expected fields independently of the production preparer. */
        candidate=loop==0?before.config.current_loop:(loop==1?before.config.speed_loop:before.config.position_loop);
        if(algo==0) {candidate.kp=0.3f;candidate.ki=0.5f;candidate.kd=0.01f;}
        if(algo==1) {candidate.b0=100.0f;candidate.wc=10.0f;candidate.wo=30.0f;}
        if(algo==2) {candidate.kp=0.4f;candidate.k_switch=0.2f;candidate.phi=0.05f;}
        if(loop==0) expected.config.current_loop=candidate;
        if(loop==1) expected.config.speed_loop=candidate;
        if(loop==2) expected.config.position_loop=candidate;
        assert(foc_apply_runtime_gains(&f.motor,(uint8_t)loop,(foc_ctrl_algo_t)algo,values[algo]));
        assert(memcmp(&f.motor,&expected,sizeof(expected))==0);
        assert(!foc_apply_runtime_gains(&f.motor,(uint8_t)loop,(foc_ctrl_algo_t)((algo+1)%3),values[algo]));
        assert(memcmp(&f.motor,&expected,sizeof(expected))==0);
    }
    prepare(&f);tick(&f);before=f.motor;
    { const float bad[][3]={{NAN,1,0},{1,INFINITY,0},{1001,1,0},{1,1001,0},{0,0,0}};
      for(loop=0;loop<5;loop++) assert(!foc_apply_runtime_gains(&f.motor,0,FOC_CTRL_PID,bad[loop])); }
    assert(memcmp(&f.motor,&before,sizeof(before))==0);
    assert(!foc_apply_runtime_gains(&f.motor,3,FOC_CTRL_PID,values[0]));
    f.motor.mode=FOC_MODE_IMPEDANCE;
    assert(!foc_apply_runtime_gains(&f.motor,1,FOC_CTRL_PID,values[0]));
    assert(foc_apply_runtime_gains(&f.motor,0,FOC_CTRL_PID,values[0]));
    f.motor.config.feedback.source=FOC_FEEDBACK_SENSORLESS;
    assert(!foc_apply_runtime_gains(&f.motor,0,FOC_CTRL_PID,values[0]));
    f.motor.state=FOC_STOPPED;f.motor.output_enabled=false;
    assert(foc_apply_runtime_gains(&f.motor,1,FOC_CTRL_PID,values[0]));
    f.motor.config.speed_loop.algo=FOC_CTRL_LADRC;
    { const float bad[3]={100,10,501};
      assert(!foc_prepare_runtime_gains(&f.motor.config,1,FOC_CTRL_LADRC,bad,&candidate)); }
    for(algo=0;algo<3;algo++) for(phase=1;phase<20;phase++) {
        prepare(&f);tick(&f);f.motor.mode=FOC_MODE_SPEED;f.motor.speed_count=(uint16_t)phase;
        f.motor.config.speed_loop.algo=(foc_ctrl_algo_t)algo;
        f.motor.telemetry.q_target_a=0.2f;before=f.motor;
        assert(foc_apply_runtime_gains(&f.motor,1,(foc_ctrl_algo_t)algo,values[algo]));
        tick(&f);
        assert(fabsf(f.motor.telemetry.q_target_a-0.2f)<1e-7f);
        assert(memcmp(&f.motor.speed_ctrl,&before.speed_ctrl,sizeof(foc_ctrl_t))==0);
        assert(f.motor.speed_count==(phase==19?0:phase+1));
    }
    /* Nine modest gain changes while an independent R-L/mechanical fixture
     * holds a load. This checks the integration, not arbitrary-motor stability. */
    for(algo=0;algo<3;algo++) for(loop=0;loop<3;loop++) {
        plant_t p={0};foc_config_t cfg;float gains[3];unsigned i,writes,enables;
        prepare(&f);foc_stop(&f.motor);cfg=f.motor.config;
        if(algo==1 && loop==0) tune_current_ladrc(&cfg);
        if(algo==1 && loop==1) tune_speed_ladrc(&cfg);
        if(algo==1 && loop==2) tune_position_ladrc(&cfg);
        if(algo==2 && loop==0) {cfg.current_loop.algo=FOC_CTRL_SMC;cfg.current_loop.kp=2;cfg.current_loop.k_switch=1;cfg.current_loop.phi=0.1f;}
        if(algo==2 && loop==1) tune_speed_smc(&cfg);
        if(algo==2 && loop==2) tune_position_smc(&cfg);
        assert(foc_apply_config(&f.motor,&cfg));
        assert(foc_set_position(&f.motor,0.4f));assert(foc_start(&f.motor));p.load=0.01f;
        for(i=0;i<300000;i++) plant_step(&f,&p,true);
        candidate=loop==0?cfg.current_loop:(loop==1?cfg.speed_loop:cfg.position_loop);
        if(algo==0) {gains[0]=candidate.kp;gains[1]=candidate.ki;gains[2]=candidate.kd;}
        if(algo==1) {gains[0]=candidate.b0;gains[1]=candidate.wc;gains[2]=candidate.wo;}
        if(algo==2) {gains[0]=candidate.kp;gains[1]=candidate.k_switch;gains[2]=candidate.phi;}
        for(i=0;i<3;i++) gains[i]*=1.02f;
        writes=f.bridge.writes;enables=f.bridge.enables;
        assert(foc_apply_runtime_gains(&f.motor,(uint8_t)loop,(foc_ctrl_algo_t)algo,gains));
        assert(f.bridge.writes==writes && f.bridge.enables==enables);
        p.speed+=0.2f;
        for(i=0;i<400000;i++) plant_step(&f,&p,true);
        assert(fabsf(f.motor.telemetry.position_error_rad)<0.06f);
        assert(fabsf(f.motor.telemetry.q_target_a)<=f.motor.config.current_limit_a);
    }
}

int main(void)
{
    test_runtime_gains();
    test_running_mode_commands();
    test_all_algorithm_triples();
    test_position_measurement_continuity();
    test_atomic_configuration();
    test_first_measurement_initialization();
    test_start_validation_and_calibration_trust();
    test_huge_finite_angles();
    test_lifecycle_and_independence();
    test_fault_paths();
    test_configuration_and_units();
    test_current_and_speed_closed_loops();
    test_position_closed_loop();
    test_ctrl_library();
    test_algorithm_selection_and_switching();
    test_voltage_saturation_and_recovery();
    test_nonfinite_targets();
    puts("FOC host tests: 17 suites passed (including runtime gain state/phase retention, live torque/speed/position commands, "
         "27 algorithm triples, atomic configuration, startup seeding, trusted recalibration and bidirectional wrap).");
    return 0;
}
