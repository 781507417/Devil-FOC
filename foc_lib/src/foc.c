/*
 * Devil FOC 核心实现 —— 纯 C99，可移植到任何三相驱动板。
 * 只依赖上面的 foc_port_t 硬件回调，不触碰任何寄存器。
 */
#include "foc.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#define INV_SQRT3 (0.57735026918962576451f)
#define SQRT3_OVER_2 (0.86602540378443864676f)
/* 电压圆限幅后 PID 积分器的反算跟踪系数（0~1，越大回退越快）。 */
#define TRACKING_GAIN (0.2f)

/* ============================ 小工具 ============================ */

static bool finite_float(float value)
{
    return value == value && value <= FLT_MAX && value >= -FLT_MAX;
}

static bool in_range(float value, float minimum, float maximum)
{
    return finite_float(value) && value >= minimum && value <= maximum;
}

static float clamp(float value, float minimum, float maximum)
{
    if (value > maximum)
    {
        return maximum;
    }
    if (value < minimum)
    {
        return minimum;
    }
    return value;
}

static float wrap_angle(float angle)
{
    /* 算法折返代替 fmodf：电流环 ISR 里 libm 的 fmodf 要 1µs 以上。 */
    const float inv_two_pi = 0.15915494309189535f;
    float turns;
    int32_t whole;

    if (!(angle == angle))   /* NaN 原样返回，交给上层判非有限 */
    {
        return angle;
    }
    if ((angle >= 0.0f) && (angle < FOC_TWO_PI))
    {
        return angle;
    }
    /* 外部命令可为任意有限 float；只在安全的小角范围做整数快路。 */
    if (!finite_float(angle) || angle <= -65536.0f || angle >= 65536.0f)
    {
        angle = fmodf(angle, FOC_TWO_PI);
        if (angle < 0.0f) angle += FOC_TWO_PI;
        if (angle >= FOC_TWO_PI) angle = 0.0f;
        return angle;
    }
    turns = angle * inv_two_pi;
    whole = (int32_t)turns;
    angle -= (float)whole * FOC_TWO_PI;
    if (angle < 0.0f)
    {
        angle += FOC_TWO_PI;
    }
    else if (angle >= FOC_TWO_PI)
    {
        angle -= FOC_TWO_PI;
    }
    /* 很小的负角加 2π 后可能舍入为恰好 2π，仍须保持半开区间。 */
    if (angle >= FOC_TWO_PI) angle = 0.0f;
    return angle;
}

/* ============================ 配置校验 ============================ */

/* 一个环路的所有算法参数都必须合法（不只是当前选中的算法），
 * 这样运行中切换算法类型才不会突然用到越界参数。 */
static bool loop_params_valid(const foc_ctrl_cfg_t *l)
{
    return (int)l->algo >= 0 && (int)l->algo < FOC_CTRL_ALGO_COUNT &&
        in_range(l->kp, 0.0f, 1000000.0f) &&
        in_range(l->ki, 0.0f, 10000000.0f) &&
        in_range(l->kd, 0.0f, 1000000.0f) &&
        in_range(l->b0, 0.0001f, 1000000.0f) &&
        in_range(l->wc, 0.1f, 100000.0f) &&
        in_range(l->wo, 0.1f, 1000000.0f) &&
        in_range(l->k_switch, 0.0f, 1000000.0f) &&
        in_range(l->phi, 0.0001f, 1000000.0f);
}

static bool loop_period_valid(const foc_ctrl_cfg_t *loop, float dt)
{
    return loop->algo != FOC_CTRL_LADRC ||
        (loop->wo * dt <= 0.5f && loop->wc * dt <= 0.5f);
}

bool foc_config_valid(const foc_config_t *c)
{
    bool current_has_gain;
    float outer_dt;
    if (c == NULL) return false;
    current_has_gain = c->current_loop.algo == FOC_CTRL_LADRC ||
        c->current_loop.kp > 0.0f ||
        (c->current_loop.algo == FOC_CTRL_PID && c->current_loop.ki > 0.0f) ||
        (c->current_loop.algo == FOC_CTRL_SMC && c->current_loop.k_switch > 0.0f);
    outer_dt = c->current_period_s * (float)c->speed_divider;

    /* 板级硬件 */
    return in_range(c->current_period_s, 0.0000001f, 0.1f) &&
        in_range(fabsf(c->current_amp_per_count), 0.0000001f, 1000.0f) &&
        c->adc_max_count >= 31U &&
        in_range(c->bus_min_v, 0.1f, 10000.0f) &&
        in_range(c->bus_max_v, c->bus_min_v + 0.1f, 10000.0f) &&
        /* 电机参数 */
        c->pole_pairs > 0U &&
        in_range(c->torque_constant_nm_per_a, 0.0f, 1000.0f) &&
        (c->encoder_direction == 1 || c->encoder_direction == -1) &&
        /* 三个环路（含速度环分频） */
        loop_params_valid(&c->current_loop) && current_has_gain &&
        loop_params_valid(&c->speed_loop) &&
        loop_params_valid(&c->position_loop) &&
        c->speed_divider > 0U &&
        loop_period_valid(&c->current_loop, c->current_period_s) &&
        loop_period_valid(&c->speed_loop, outer_dt) &&
        loop_period_valid(&c->position_loop, outer_dt) &&
        in_range(c->current_impedance_ki_a_s_rad, 0.0f, 1000.0f) &&
        /* 保护限制 */
        in_range(c->current_limit_a, 0.001f, 1000000.0f) &&
        in_range(c->overcurrent_a, c->current_limit_a, 1000000.0f) &&
        in_range(c->speed_limit_rad_s, 0.01f, 100000.0f) &&
        in_range(c->modulation_limit, 0.01f, 1.0f) &&
        /* 校准与对齐 */
        in_range(c->alignment_current_a, 0.001f, c->current_limit_a) &&
        in_range(c->alignment_voltage_v, 0.001f, c->bus_max_v) &&
        in_range(c->current_filter_alpha, 0.000001f, 1.0f) &&
        c->calibration_samples > 0U && c->calibration_samples <= 65535U &&
        c->alignment_ticks > 0U && c->alignment_ticks <= 100000000U &&
        c->encoder_timeout_ticks > 0U && c->encoder_timeout_ticks <= 1000000U &&
        foc_feedback_config_valid(&c->feedback, c->current_period_s, c->pole_pairs,
          c->current_limit_a, c->bus_max_v, c->speed_limit_rad_s);
}

/* ============================ 默认配置 ============================ */

/* 三个环路的默认参数模板（按下标取：0=电流 1=速度 2=位置）。
 * PID 数值保持历史配置。电流 LADRC/SMC 是 2026-11-23 含延迟/量化/
 * 噪声的离线候选，未做实机验收；b0=20000 对应名义 L=50uH，并非
 * 当前电机辨识结果。外环 LADRC/SMC 仍需独立整定，不能仅切算法启用。
 * SMC 的 kp 与 PID 共用；保留用户已写入的 kp，不在切算法时覆盖。 */
static const foc_ctrl_cfg_t LOOP_DEFAULTS[3] = {
    {FOC_CTRL_PID, 0.5f, 20.0f, 0.0f, 20000.0f, 300.0f, 900.0f, 0.02f, 0.3f},
    {FOC_CTRL_PID, 0.02f, 0.2f, 0.0f, 10.0f, 50.0f, 250.0f, 1.0f, 0.5f},
    {FOC_CTRL_PID, 5.0f, 0.0f, 0.0f, 1.0f, 20.0f, 100.0f, 2.0f, 0.05f},
};

void foc_default_config(foc_config_t *c)
{
    if (c == NULL)
    {
        return;
    }
    memset(c, 0, sizeof(*c));
    foc_feedback_default_config(&c->feedback);
    /* 通用示例：3.3V、12 位 ADC、10mΩ/×20；板级必须覆盖实际换算。
     * MKS Mini 的 0.5mΩ 配置由 board_default_config 单独提供。 */
    c->current_period_s = 0.00005f;                    /* 20 kHz */
    c->current_amp_per_count = 3.3f / (4095.0f * 0.01f * 20.0f);
    c->adc_max_count = 4095U;
    c->bus_min_v = 6.0f;
    c->bus_max_v = 30.0f;
    /* 电机参数：常见 7 对极云台电机，Kt 未配置 */
    c->pole_pairs = 7U;
    c->torque_constant_nm_per_a = 0.0f;
    c->encoder_direction = 1;
    /* 三个环路 */
    c->current_loop = LOOP_DEFAULTS[0];
    c->speed_loop = LOOP_DEFAULTS[1];
    c->position_loop = LOOP_DEFAULTS[2];
    c->speed_divider = 20U;                            /* 1 kHz 速度环 */
    /* 保护限制 */
    c->current_limit_a = 2.0f;
    c->overcurrent_a = 4.0f;
    c->speed_limit_rad_s = 100.0f;
    c->modulation_limit = 0.90f;
    /* 校准与对齐 */
    c->alignment_current_a = 0.5f;
    c->alignment_voltage_v = 1.0f;
    c->current_filter_alpha = 1.0f;                    /* 不滤波 */
    c->calibration_samples = 1024U;
    c->alignment_ticks = 20000U;                       /* 20 kHz 下 1 秒 */
    c->encoder_timeout_ticks = 100U;
}

/* ============================ 状态与输出 ============================ */

static void clear_impedance_target(foc_motor_t *m)
{
    m->impedance_target_valid = false;
    memset(&m->impedance_target, 0, sizeof(m->impedance_target));
}

static void clear_current_impedance_target(foc_motor_t *m)
{
    m->current_impedance_target_valid = false;
    m->current_impedance_integral_rad_s = 0.0f;
    memset(&m->current_impedance_target, 0, sizeof(m->current_impedance_target));
}

static void clear_impedance_targets(foc_motor_t *m)
{
    clear_impedance_target(m);
    clear_current_impedance_target(m);
}

static void reset_controllers(foc_motor_t *m)
{
    foc_ctrl_reset(&m->d_ctrl);
    foc_ctrl_reset(&m->q_ctrl);
    foc_ctrl_reset(&m->speed_ctrl);
    foc_ctrl_reset(&m->position_ctrl);
    m->current_impedance_integral_rad_s = 0.0f;
    m->speed_count = 0U;
    m->position_initialized = false;
    m->telemetry.q_target_a = 0.0f;
    m->telemetry.d_voltage_v = 0.0f;
    m->telemetry.q_voltage_v = 0.0f;
    m->telemetry.position_target_rad = 0.0f;
    m->telemetry.position_error_rad = 0.0f;
}

static bool disable_output(foc_motor_t *m)
{
    bool success = true;

    /* 先关使能再写零占空比：只写比较寄存器关不掉桥臂。 */
    if (m->port.set_enabled != NULL)
    {
        success = m->port.set_enabled(m->port.context, false);
    }
    if (m->port.set_pwm != NULL)
    {
        m->port.set_pwm(m->port.context, 0.0f, 0.0f, 0.0f);
    }
    m->output_enabled = false;
    m->telemetry.duty_a = 0.0f;
    m->telemetry.duty_b = 0.0f;
    m->telemetry.duty_c = 0.0f;
    return success;
}

void foc_latch_fault(foc_motor_t *m, uint32_t faults)
{
    if (m == NULL || faults == FOC_FAULT_NONE)
    {
        return;
    }
    m->faults |= faults;
    if (m->sensorless_active) {
        if (m->sensorless.phase != FOC_SENSORLESS_FAILED)
            foc_sensorless_abort(&m->sensorless, FOC_SENSORLESS_REASON_PROTECTION);
        m->sensorless_active = false;
    }
    m->observer.output.valid = false;
    m->state = FOC_FAULTED;
    m->aligned = false;
    if ((faults & FOC_FAULT_ADC) != 0U)
    {
        m->current_calibrated = false;
    }
    m->target = 0.0f;
    clear_impedance_targets(m);
    reset_controllers(m);
    if (!disable_output(m))
    {
        m->faults |= FOC_FAULT_DRIVER;
    }
}

bool foc_init(foc_motor_t *m, const foc_config_t *c, const foc_port_t *p)
{
    if (m == NULL)
    {
        return false;
    }
    memset(m, 0, sizeof(*m));
    if (p != NULL)
    {
        m->port = *p;
    }
    if (!foc_config_valid(c) || p == NULL || p->set_pwm == NULL ||
        p->set_enabled == NULL)
    {
        foc_latch_fault(m, FOC_FAULT_CONFIG);
        return false;
    }
    m->config = *c;
    m->initialized = true;
    m->state = FOC_STOPPED;
    m->mode = FOC_MODE_CURRENT;
    if (!disable_output(m))
    {
        foc_latch_fault(m, FOC_FAULT_DRIVER);
        return false;
    }
    return true;
}

void foc_stop(foc_motor_t *m)
{
    if (m == NULL || !m->initialized)
    {
        return;
    }
    m->target = 0.0f;
    clear_impedance_targets(m);
    m->sensorless_active = false;
    foc_sensorless_abort(&m->sensorless, FOC_SENSORLESS_REASON_STOP);
    m->observer.output.valid = false;
    m->voltage_pending = false;
    m->voltage_have_epoch = false;
    reset_controllers(m);
    if (!disable_output(m))
    {
        foc_latch_fault(m, FOC_FAULT_DRIVER);
    }
    if (m->faults == FOC_FAULT_NONE)
    {
        m->state = FOC_STOPPED;
    }
}

bool foc_clear_fault(foc_motor_t *m)
{
    if (m == NULL || !m->initialized || m->state != FOC_FAULTED)
    {
        return false;
    }
    if (!disable_output(m))
    {
        return false;
    }
    m->faults = FOC_FAULT_NONE;
    m->state = FOC_STOPPED;
    m->target = 0.0f;
    clear_impedance_targets(m);
    reset_controllers(m);
    return true;
}

/* ============================ 校准与对齐流程 ============================ */

bool foc_calibrate_current(foc_motor_t *m)
{
    if (m == NULL || !m->initialized || m->state != FOC_STOPPED)
    {
        return false;
    }
    foc_stop(m);
    if (m->faults != FOC_FAULT_NONE)
    {
        return false;
    }
    m->current_calibrated = false;
    m->calibration_count = 0U;
    m->calibration_sum_b = 0U;
    m->calibration_sum_c = 0U;
    m->state = FOC_CALIBRATING;
    return true;
}

/* 编码器数据"新鲜"且方向有效才允许对齐/运行。 */
static bool encoder_fresh(const foc_motor_t *m)
{
    return m->encoder_valid &&
        m->encoder_age_ticks <= m->config.encoder_timeout_ticks;
}

bool foc_align(foc_motor_t *m)
{
    if (m == NULL || !m->initialized || m->state != FOC_STOPPED ||
        m->config.feedback.source == FOC_FEEDBACK_SENSORLESS ||
        !m->current_calibrated || !encoder_fresh(m))
    {
        return false;
    }
    reset_controllers(m);
    m->aligned = false;
    m->alignment_count = 0U;
    m->target = 0.0f;
    clear_impedance_targets(m);
    m->state = FOC_ALIGNING;
    return true;
}

bool foc_start(foc_motor_t *m)
{
    if (m == NULL || !m->initialized || m->state != FOC_STOPPED ||
        m->config.feedback.source == FOC_FEEDBACK_SENSORLESS ||
        m->faults != FOC_FAULT_NONE || m->output_enabled ||
        !foc_config_valid(&m->config) ||
        !m->current_calibrated || !m->aligned || !encoder_fresh(m))
    {
        return false;
    }
    if (m->mode == FOC_MODE_IMPEDANCE &&
        (!m->impedance_target_valid ||
         !foc_impedance_target_valid(&m->config, &m->impedance_target)))
    {
        return false;
    }
    if (m->mode == FOC_MODE_CURRENT_IMPEDANCE &&
        (!m->current_impedance_target_valid ||
         !foc_current_impedance_target_valid(&m->config, &m->current_impedance_target)))
    {
        return false;
    }
    reset_controllers(m);
    if (m->config.feedback.source == FOC_FEEDBACK_ENCODER_WITH_OBSERVER) {
        if (!foc_observer_init(&m->observer, &m->config.feedback,
            m->config.current_period_s, 0, 0.0f)) return false;
        m->observer.sincos=m->port.sincos;
        m->feedback_observer_reason=FOC_SENSORLESS_REASON_NONE;
        m->voltage_pending = false; m->voltage_have_epoch = false;
    }
    m->state = FOC_RUNNING;
    return true;
}

bool foc_start_sensorless(foc_motor_t *m, foc_mode_t mode, float target,
                          int8_t direction, bool auto_calibrate)
{
    if (m == NULL || !m->initialized || m->state != FOC_STOPPED ||
        m->output_enabled || m->faults != FOC_FAULT_NONE ||
        m->config.feedback.source != FOC_FEEDBACK_SENSORLESS ||
        !foc_config_valid(&m->config) || !finite_float(target) ||
        (direction != 1 && direction != -1) ||
        (mode != FOC_MODE_CURRENT && mode != FOC_MODE_SPEED) ||
        target * (float)direction <= 0.0f ||
        (!m->current_calibrated && !auto_calibrate)) return false;
    if (mode == FOC_MODE_CURRENT && fabsf(target) > m->config.current_limit_a) return false;
    if (mode == FOC_MODE_SPEED && (fabsf(target) > m->config.speed_limit_rad_s ||
        fabsf(target) * m->config.pole_pairs <= m->config.feedback.takeover_speed_rad_s)) return false;
    if (!foc_observer_init(&m->observer, &m->config.feedback,
        m->config.current_period_s, direction, 0.0f)) return false;
    m->observer.sincos=m->port.sincos;
    reset_controllers(m);
    m->mode = mode; m->target = target;
    m->sensorless_active = true;
    m->voltage_pending = false; m->voltage_have_epoch = false;
    m->feedback_previous_bus_v = 0.0f; m->feedback_saturation_ratio = 0.0f;
    m->feedback_requested_current_a = 0.0f;
    m->feedback_last_saturation_count = m->telemetry.saturation_count;
    ++m->feedback_run_sequence;
    foc_sensorless_begin(&m->sensorless, direction, !m->current_calibrated);
    if (!m->current_calibrated) {
        m->calibration_count=0U;m->calibration_sum_b=0U;m->calibration_sum_c=0U;
        m->state=FOC_CALIBRATING;
    } else m->state=FOC_RUNNING;
    return true;
}

void foc_feed_applied_voltage(foc_motor_t *m, const foc_applied_voltage_t *v)
{
    if (m == NULL || !m->initialized) return;
    if (v == NULL) { m->voltage_pending=false; return; }
    m->applied_voltage=*v; m->voltage_pending=true;
}

void foc_get_feedback_status(const foc_motor_t *m, foc_feedback_status_t *s)
{
    const foc_observer_output_t *o;
    if (s == NULL) return;
    memset(s,0,sizeof(*s));
    if (m == NULL || !m->initialized) return;
    o=&m->observer.output;
    s->source=m->config.feedback.source;s->observer=m->config.feedback.observer;
    s->phase=m->sensorless.phase;s->reason=m->sensorless.reason;
    if(m->config.feedback.source==FOC_FEEDBACK_ENCODER_WITH_OBSERVER)
        s->reason=m->feedback_observer_reason;
    s->run_sequence=m->feedback_run_sequence;s->valid=o->valid;
    s->locked=m->sensorless.locked;s->direction=o->direction;
    s->relative_position=m->config.feedback.source==FOC_FEEDBACK_SENSORLESS;
    s->angle_rad=o->angle_rad;s->speed_rad_s=o->speed_rad_s;
    s->bemf_v=o->bemf_v;s->flux_wb=o->flux_wb;
    s->phase_error_rad=o->phase_error_rad;s->residual_a=o->residual_a;
    if (finite_float(m->applied_voltage.alpha_v)) s->applied_alpha_v=m->applied_voltage.alpha_v;
    if (finite_float(m->applied_voltage.beta_v)) s->applied_beta_v=m->applied_voltage.beta_v;
    s->qualified_s=m->sensorless.qualified_s;s->loss_s=m->sensorless.loss_s;
    s->reference_valid=m->config.feedback.source==FOC_FEEDBACK_ENCODER_WITH_OBSERVER &&
        m->aligned && encoder_fresh(m) && o->valid;
    if (s->reference_valid) {
        float error=o->angle_rad-wrap_angle(m->telemetry.mechanical_angle_rad*m->config.pole_pairs-
                                           m->electrical_offset_rad);
        if (error>FOC_PI) error-=FOC_TWO_PI;
        if (error<-FOC_PI) error+=FOC_TWO_PI;
        s->reference_angle_error_rad=error;
        s->reference_speed_error_rad_s=o->speed_rad_s-
            m->telemetry.mechanical_speed_rad_s*m->config.pole_pairs;
    }
}

/* ============================ 目标设定 ============================ */

static bool set_target(foc_motor_t *m, foc_mode_t mode, float target)
{
    if (m == NULL || !m->initialized || m->faults != FOC_FAULT_NONE ||
        !finite_float(target))
    {
        return false;
    }
    if (m->config.feedback.source == FOC_FEEDBACK_SENSORLESS) {
        if (mode != FOC_MODE_CURRENT && mode != FOC_MODE_SPEED) return false;
        if (m->sensorless_active) {
            if (mode != m->mode) return false;
            if (mode == FOC_MODE_SPEED) {
                if (target == 0.0f) { foc_stop(m); return true; }
                if (target * (float)m->sensorless.direction <= 0.0f ||
                    fabsf(target)*m->config.pole_pairs < m->config.feedback.minimum_speed_rad_s) return false;
            } else if (m->sensorless.phase != FOC_SENSORLESS_CLOSED &&
                       target*(float)m->sensorless.direction<=0.0f) return false;
        }
    }
    if (m->mode != mode)
    {
        bool shared_speed_loop=m->state==FOC_RUNNING &&
            (m->mode==FOC_MODE_SPEED || m->mode==FOC_MODE_POSITION) &&
            (mode==FOC_MODE_SPEED || mode==FOC_MODE_POSITION);
        /* SPEED 与 POSITION 共享正在运行的速度环，保留其负载补偿，
         * 避免仅切换目标来源就丢失保持电流。其余切换丢弃闲置外环的
         * 陈旧状态；新目标本身仍可产生正常控制瞬态，不添加隐式轨迹。 */
        if (!shared_speed_loop)
        {
            foc_ctrl_reset(&m->speed_ctrl);
            m->telemetry.q_target_a = 0.0f;
            m->speed_count = 0U;
        }
        foc_ctrl_reset(&m->position_ctrl);
        /* 共享速度环的积分/观测器仍按完整外环 dt 更新；保留分频相位，
         * 不能因换目标来源在相邻电流拍提前执行一次完整 dt。 */
        /* 内环始终保留。离开位置模式不再发布旧位置目标/误差。 */
        m->telemetry.position_target_rad = 0.0f;
        m->telemetry.position_error_rad = 0.0f;
    }
    m->mode = mode;
    m->target = target;
    if (mode != FOC_MODE_IMPEDANCE) clear_impedance_target(m);
    if (mode != FOC_MODE_CURRENT_IMPEDANCE) clear_current_impedance_target(m);
    return true;
}

bool foc_set_current(foc_motor_t *m, float q_current_a)
{
    if (m == NULL || !m->initialized || !finite_float(q_current_a))
    {
        return false;
    }
    return set_target(m, FOC_MODE_CURRENT,
        clamp(q_current_a, -m->config.current_limit_a, m->config.current_limit_a));
}

bool foc_set_torque(foc_motor_t *m, float torque_nm)
{
    float maximum;

    if (m == NULL || !m->initialized ||
        m->config.torque_constant_nm_per_a <= 0.0f || !finite_float(torque_nm))
    {
        return false;
    }
    maximum = m->config.current_limit_a * m->config.torque_constant_nm_per_a;
    return set_target(m, FOC_MODE_TORQUE, clamp(torque_nm, -maximum, maximum));
}

bool foc_set_speed(foc_motor_t *m, float speed_rad_s)
{
    if (m == NULL || !m->initialized || !finite_float(speed_rad_s))
    {
        return false;
    }
    return set_target(m, FOC_MODE_SPEED,
        clamp(speed_rad_s, -m->config.speed_limit_rad_s, m->config.speed_limit_rad_s));
}

bool foc_set_position(foc_motor_t *m, float position_rad)
{
    bool accepted;

    if (m == NULL || !m->initialized || !finite_float(position_rad))
    {
        return false;
    }
    accepted = set_target(m, FOC_MODE_POSITION, wrap_angle(position_rad));
    if (accepted)
    {
        m->telemetry.position_target_rad = m->target;
    }
    return accepted;
}

bool foc_impedance_target_valid(const foc_config_t *c,
                                const foc_impedance_target_t *t)
{
    return c != NULL && t != NULL && foc_config_valid(c) &&
        (c->feedback.source == FOC_FEEDBACK_ENCODER ||
         c->feedback.source == FOC_FEEDBACK_ENCODER_WITH_OBSERVER) &&
        c->torque_constant_nm_per_a > 0.0f &&
        finite_float(t->position_rad) && finite_float(t->velocity_rad_s) &&
        finite_float(t->torque_ff_nm) &&
        in_range(t->stiffness_nm_rad, 0.0f, 10000.0f) &&
        in_range(t->damping_nm_s_rad, 0.0f, 10000.0f) &&
        finite_float(t->velocity_limit_rad_s) && t->velocity_limit_rad_s > 0.0f &&
        t->velocity_limit_rad_s <= c->speed_limit_rad_s &&
        finite_float(t->torque_limit_nm) && t->torque_limit_nm > 0.0f &&
        t->torque_limit_nm <= c->torque_constant_nm_per_a * c->current_limit_a &&
        fabsf(t->velocity_rad_s) <= t->velocity_limit_rad_s &&
        fabsf(t->torque_ff_nm) <= t->torque_limit_nm;
}

bool foc_set_impedance(foc_motor_t *m, const foc_impedance_target_t *t)
{
    foc_impedance_target_t candidate;
    if (m == NULL || !m->initialized || m->faults != FOC_FAULT_NONE ||
        (m->state != FOC_STOPPED && m->state != FOC_RUNNING) ||
        !foc_impedance_target_valid(&m->config, t)) return false;
    /* 先完整快照再归一化，兼容 t 指向 motor 自身命令；任何拒绝都无副作用。
     * 此函数仍须由调用者与 ISR 串行，不将结构复制当成硬件原子操作。 */
    candidate = *t;
    candidate.position_rad = wrap_angle(candidate.position_rad);
    if (!set_target(m, FOC_MODE_IMPEDANCE, candidate.position_rad)) return false;
    m->impedance_target = candidate;
    m->impedance_target_valid = true;
    m->telemetry.position_target_rad = candidate.position_rad;
    return true;
}

bool foc_current_impedance_target_valid(const foc_config_t *c,
                                        const foc_current_impedance_target_t *t)
{
    return c != NULL && t != NULL && foc_config_valid(c) &&
        (c->feedback.source == FOC_FEEDBACK_ENCODER ||
         c->feedback.source == FOC_FEEDBACK_ENCODER_WITH_OBSERVER) &&
        finite_float(t->position_rad) && finite_float(t->velocity_rad_s) &&
        finite_float(t->current_ff_a) &&
        in_range(t->stiffness_a_rad, 0.0f, 10000.0f) &&
        in_range(t->damping_a_s_rad, 0.0f, 10000.0f) &&
        finite_float(t->velocity_limit_rad_s) && t->velocity_limit_rad_s > 0.0f &&
        t->velocity_limit_rad_s <= c->speed_limit_rad_s &&
        finite_float(t->current_limit_a) && t->current_limit_a > 0.0f &&
        t->current_limit_a <= c->current_limit_a &&
        fabsf(t->velocity_rad_s) <= t->velocity_limit_rad_s &&
        fabsf(t->current_ff_a) <= t->current_limit_a;
}

bool foc_set_current_impedance(foc_motor_t *m,
                               const foc_current_impedance_target_t *t)
{
    foc_current_impedance_target_t candidate;
    bool continuing;
    if (m == NULL || !m->initialized || m->faults != FOC_FAULT_NONE ||
        (m->state != FOC_STOPPED && m->state != FOC_RUNNING) ||
        !foc_current_impedance_target_valid(&m->config, t)) return false;
    /* Snapshot before mode transition also supports a pointer to the motor's
     * own target. The caller must serialize this with the control ISR. */
    candidate = *t;
    candidate.position_rad = wrap_angle(candidate.position_rad);
    continuing = m->mode == FOC_MODE_CURRENT_IMPEDANCE && m->current_impedance_target_valid;
    if (!set_target(m, FOC_MODE_CURRENT_IMPEDANCE, candidate.position_rad)) return false;
    if (!continuing) m->current_impedance_integral_rad_s = 0.0f;
    m->current_impedance_target = candidate;
    m->current_impedance_target_valid = true;
    m->telemetry.position_target_rad = candidate.position_rad;
    return true;
}

/* ============================ 编码器输入 ============================ */

bool foc_update_encoder(foc_motor_t *m, float raw_angle_rad, float raw_speed_rad_s)
{
    if (m == NULL || !m->initialized)
    {
        return false;
    }
    if (!finite_float(raw_angle_rad) ||
        !in_range(raw_speed_rad_s, -100000.0f, 100000.0f))
    {
        m->encoder_valid = false;
        if (m->config.feedback.source != FOC_FEEDBACK_SENSORLESS &&
            (m->state == FOC_RUNNING || m->state == FOC_ALIGNING))
        {
            foc_latch_fault(m, FOC_FAULT_ENCODER);
        }
        return false;
    }
    m->encoder_angle_rad = wrap_angle(raw_angle_rad * (float)m->config.encoder_direction);
    m->encoder_speed_rad_s = raw_speed_rad_s * (float)m->config.encoder_direction;
    m->encoder_age_ticks = 0U;
    m->encoder_valid = true;
    m->encoder_updated = true;
    return true;
}

/* 每 tick 维护编码器年龄；失联时用速度预测角度（新鲜窗口内）。 */
static void update_encoder(foc_motor_t *m)
{
    if (!m->encoder_updated && m->encoder_age_ticks < UINT32_MAX)
    {
        ++m->encoder_age_ticks;
    }
    m->encoder_updated = false;
    if (encoder_fresh(m))
    {
        float prediction_s = (float)m->encoder_age_ticks * m->config.current_period_s;

        m->telemetry.mechanical_angle_rad = wrap_angle(m->encoder_angle_rad +
            m->encoder_speed_rad_s * prediction_s);
        m->telemetry.mechanical_speed_rad_s = m->encoder_speed_rad_s;
        if (!m->position_initialized)
        {
            m->continuous_position_rad = m->telemetry.mechanical_angle_rad;
            m->position_initialized = true;
        }
        else
        {
            float delta = m->telemetry.mechanical_angle_rad - m->previous_position_rad;
            if (delta > FOC_PI) delta -= FOC_TWO_PI;
            if (delta < -FOC_PI) delta += FOC_TWO_PI;
            m->continuous_position_rad += delta;
        }
        m->previous_position_rad = m->telemetry.mechanical_angle_rad;
    }
}

/* ============================ 电流采样与保护 ============================ */

/* 零偏校准：静止时平均 B/C 相 ADC，结果必须在满量程 10%~90% 窗口内。 */
static void calibrate_step(foc_motor_t *m, const foc_sample_t *s)
{
    m->calibration_sum_b += s->phase_b_adc;
    m->calibration_sum_c += s->phase_c_adc;
    ++m->calibration_count;
    if (m->calibration_count >= m->config.calibration_samples)
    {
        float minimum = (float)m->config.adc_max_count * 0.1f;
        float maximum = (float)m->config.adc_max_count * 0.9f;

        m->offset_b = (float)m->calibration_sum_b / (float)m->calibration_count;
        m->offset_c = (float)m->calibration_sum_c / (float)m->calibration_count;
        if (!in_range(m->offset_b, minimum, maximum) ||
            !in_range(m->offset_c, minimum, maximum))
        {
            foc_latch_fault(m, FOC_FAULT_ADC);
            return;
        }
        m->current_calibrated = true;
        m->telemetry.phase_a_a = 0.0f;
        m->telemetry.phase_b_a = 0.0f;
        m->telemetry.phase_c_a = 0.0f;
        if (m->sensorless_active) {
            m->state=FOC_RUNNING;
            m->sensorless.phase=FOC_SENSORLESS_ALIGN;
            m->sensorless.phase_time_s=0.0f;
        } else foc_stop(m);
    }
}

/* 原始码减零偏换算成安培；过流用未滤波值判断（滤波藏不住尖峰）。 */
static bool update_currents(foc_motor_t *m, const foc_sample_t *s)
{
    float b = ((float)s->phase_b_adc - m->offset_b) * m->config.current_amp_per_count;
    float c = ((float)s->phase_c_adc - m->offset_c) * m->config.current_amp_per_count;
    float alpha = m->config.current_filter_alpha;

    if (fabsf(b) > m->config.overcurrent_a || fabsf(c) > m->config.overcurrent_a ||
        fabsf(b + c) > m->config.overcurrent_a)
    {
        foc_latch_fault(m, FOC_FAULT_OVERCURRENT);
        return false;
    }
    m->telemetry.phase_b_a += alpha * (b - m->telemetry.phase_b_a);
    m->telemetry.phase_c_a += alpha * (c - m->telemetry.phase_c_a);
    m->telemetry.phase_a_a = -m->telemetry.phase_b_a - m->telemetry.phase_c_a;
    return true;
}

/* ============================ 级联外环 ============================ */

/* 位置环：位置误差(最短弧) → 目标转速。单圈绝对编码器只能走最短弧，
 * 把折算后的目标一起喂给控制器，保证任何算法都看到折算误差。 */
static float position_step(foc_motor_t *m)
{
    float error = m->target - m->telemetry.mechanical_angle_rad;
    float maximum = m->config.speed_limit_rad_s;
    float dt = m->config.current_period_s * (float)m->config.speed_divider;

    if (error > FOC_PI)
    {
        error -= FOC_TWO_PI;
    }
    if (error < -FOC_PI)
    {
        error += FOC_TWO_PI;
    }
    m->telemetry.position_error_rad = error;
    /* 目标角每周期刷新：reset_controllers()（启动/停止）会清零该遥测，
     * 若只在 foc_set_position() 里赋值，"先设目标再启动"会让遥测永久为 0，
     * 而 position_error 每周期重算，出现目标=0、误差非零的自相矛盾读数。 */
    m->telemetry.position_target_rad = m->target;
    return foc_ctrl_step(&m->position_ctrl, &m->config.position_loop, dt,
                         m->continuous_position_rad + error,
                         m->continuous_position_rad,
                         -maximum, maximum);
}

/* 速度环：转速误差 → q 轴电流给定。 */
static float speed_step(foc_motor_t *m, float target_speed)
{
    float maximum = m->config.current_limit_a;
    float dt = m->config.current_period_s * (float)m->config.speed_divider;

    return foc_ctrl_step(&m->speed_ctrl, &m->config.speed_loop, dt, target_speed,
                         m->telemetry.mechanical_speed_rad_s,
                         -maximum, maximum);
}

/* 阻抗模式直接按每个电流拍求合成力矩，绕过位置/速度级联和分频器。
 * Kp/Kd 是机械阻抗参数，与可选 PID/LADRC/SMC 外环参数无关。 */
static bool impedance_current_target(foc_motor_t *m)
{
    const foc_impedance_target_t *t = &m->impedance_target;
    float kt = m->config.torque_constant_nm_per_a;
    float speed = m->telemetry.mechanical_speed_rad_s;
    float error, torque, maximum;
    if (!m->impedance_target_valid || !finite_float(kt) || kt <= 0.0f)
    {
        foc_latch_fault(m, FOC_FAULT_CONFIG);
        return false;
    }
    error = t->position_rad - m->telemetry.mechanical_angle_rad;
    if (error > FOC_PI) error -= FOC_TWO_PI;
    if (error < -FOC_PI) error += FOC_TWO_PI;
    torque = t->stiffness_nm_rad * error +
        t->damping_nm_s_rad * (t->velocity_rad_s - speed) + t->torque_ff_nm;
    /* 溢出不能通过限幅变成满电流；先检查再限制。 */
    if (!finite_float(torque) || !finite_float(error))
    {
        foc_latch_fault(m, FOC_FAULT_NUMERIC);
        return false;
    }
    maximum = m->config.current_limit_a * kt;
    if (t->torque_limit_nm < maximum) maximum = t->torque_limit_nm;
    torque = clamp(torque, -maximum, maximum);
    /* 对称的助力速度包络：达到边界即禁止继续同向加速，制动力矩保留。
     * 惯量、外力、反馈延迟仍可能导致实际超速，不能视为硬件超速保护。 */
    if ((speed >= t->velocity_limit_rad_s && torque > 0.0f) ||
        (speed <= -t->velocity_limit_rad_s && torque < 0.0f)) torque = 0.0f;
    m->telemetry.position_target_rad = t->position_rad;
    m->telemetry.position_error_rad = error;
    m->telemetry.q_target_a = torque / kt;
    return true;
}

/* Current-unit impedance is independent of Kt and of all outer controllers.
 * Like Nm impedance it executes every current tick and retains braking above
 * the drive velocity envelope. This envelope cannot guarantee no overspeed. */
static bool current_impedance_current_target(foc_motor_t *m)
{
    const foc_current_impedance_target_t *t = &m->current_impedance_target;
    float speed = m->telemetry.mechanical_speed_rad_s;
    float ki = m->config.current_impedance_ki_a_s_rad;
    float error, current, maximum;
    if (!m->current_impedance_target_valid)
    {
        foc_latch_fault(m, FOC_FAULT_CONFIG);
        return false;
    }
    error = t->position_rad - m->telemetry.mechanical_angle_rad;
    if (error > FOC_PI) error -= FOC_TWO_PI;
    if (error < -FOC_PI) error += FOC_TWO_PI;
    maximum = m->config.current_limit_a;
    if (t->current_limit_a < maximum) maximum = t->current_limit_a;
    if (!finite_float(error)) goto numeric_fault;
    if (ki == 0.0f) {
        m->current_impedance_integral_rad_s = 0.0f;
        current = t->stiffness_a_rad * error +
            t->damping_a_s_rad * (t->velocity_rad_s - speed) + t->current_ff_a;
        if (!finite_float(current)) goto numeric_fault;
        current = clamp(current, -maximum, maximum);
    } else {
        float previous = m->current_impedance_integral_rad_s;
        float candidate = previous + error * m->config.current_period_s;
        float integral_a = ki * candidate;
        float proportional = t->stiffness_a_rad * error;
        float damping = t->damping_a_s_rad * (t->velocity_rad_s - speed);
        float raw = proportional + integral_a + damping + t->current_ff_a;
        if (!finite_float(previous) || !finite_float(candidate) ||
            !finite_float(integral_a) || !finite_float(raw)) goto numeric_fault;
        current = clamp(raw, -maximum, maximum);
        /* 仅拒绝继续推入当前有效约束的积分，允许反向误差解除饱和。 */
        if ((error > 0.0f && (raw > maximum ||
                (speed >= t->velocity_limit_rad_s && current > 0.0f))) ||
            (error < 0.0f && (raw < -maximum ||
                (speed <= -t->velocity_limit_rad_s && current < 0.0f)))) {
            integral_a = ki * previous;
            raw = proportional + integral_a + damping + t->current_ff_a;
            if (!finite_float(integral_a) || !finite_float(raw)) goto numeric_fault;
            current = clamp(raw, -maximum, maximum);
        } else {
            m->current_impedance_integral_rad_s = candidate;
        }
    }
    if ((speed >= t->velocity_limit_rad_s && current > 0.0f) ||
        (speed <= -t->velocity_limit_rad_s && current < 0.0f)) current = 0.0f;
    m->telemetry.position_target_rad = t->position_rad;
    m->telemetry.position_error_rad = error;
    m->telemetry.q_target_a = current;
    return true;

numeric_fault:
    foc_latch_fault(m, FOC_FAULT_NUMERIC);
    return false;
}

/* 按模式计算 q 轴电流给定（位置→速度→电流级联）。 */
static void update_current_target(foc_motor_t *m)
{
    if (!finite_float(m->target))
    {
        goto numeric_fault;
    }
    if (m->mode == FOC_MODE_SPEED || m->mode == FOC_MODE_POSITION)
    {
        if (m->speed_count == 0U)   /* 外环按 speed_divider 分频运行 */
        {
            float speed_target = m->target;

            if (m->mode == FOC_MODE_POSITION)
            {
                speed_target = position_step(m);
            }
            if (!finite_float(speed_target))
            {
                goto numeric_fault;
            }
            m->telemetry.q_target_a = speed_step(m, speed_target);
        }
        ++m->speed_count;
        if (m->speed_count >= m->config.speed_divider)
        {
            m->speed_count = 0U;
        }
    }
    else if (m->mode == FOC_MODE_IMPEDANCE)
    {
        if (!impedance_current_target(m)) return;
    }
    else if (m->mode == FOC_MODE_CURRENT_IMPEDANCE)
    {
        if (!current_impedance_current_target(m)) return;
    }
    else if (m->mode == FOC_MODE_TORQUE)
    {
        if (finite_float(m->config.torque_constant_nm_per_a) &&
            m->config.torque_constant_nm_per_a > 0.0f)
        {
            m->telemetry.q_target_a = m->target / m->config.torque_constant_nm_per_a;
        }
        else
        {
            /* 停机状态下 Kt 可能被清零而力矩目标仍在：除零会限幅成满电流。 */
            foc_latch_fault(m, FOC_FAULT_CONFIG);
            m->telemetry.q_target_a = 0.0f;
            return;
        }
    }
    else
    {
        m->telemetry.q_target_a = m->target;
    }
    /* 先验后限幅：Infinity 不允许被限幅成满量程电流。 */
    if (!finite_float(m->telemetry.q_target_a))
    {
        goto numeric_fault;
    }
    m->telemetry.q_target_a = clamp(m->telemetry.q_target_a,
        -m->config.current_limit_a, m->config.current_limit_a);
    return;
numeric_fault:
    foc_latch_fault(m, FOC_FAULT_NUMERIC);
    m->telemetry.q_target_a = 0.0f;
}

/* ============================ FOC 内环 + SVPWM ============================ */

/* 完整内环：Clarke/Park → d/q 电压控制器 → 反 Park → SVPWM 占空比。 */
static bool control_step(foc_motor_t *motor, float theta, float target_d,
                         float target_q, float voltage_limit)
{
    float sine;
    float cosine;
    float alpha = motor->telemetry.phase_a_a;
    float beta = (motor->telemetry.phase_b_a - motor->telemetry.phase_c_a) * INV_SQRT3;
    float requested_d;
    float requested_q;
    float applied_d;
    float applied_q;
    float magnitude_squared;
    float voltage_alpha;
    float voltage_beta;
    float phase_a;
    float phase_b;
    float phase_c;
    float maximum;
    float minimum;
    float midpoint;

    if (motor->port.sincos != NULL)
    {
        motor->port.sincos(theta, &sine, &cosine);
    }
    else
    {
        sine = sinf(theta);
        cosine = cosf(theta);
    }

    /* Clarke 已由 alpha/beta 完成，这里做 Park 变换得到 d/q 电流。 */
    motor->telemetry.electrical_angle_rad = theta;
    motor->telemetry.d_current_a = alpha * cosine + beta * sine;
    motor->telemetry.q_current_a = -alpha * sine + beta * cosine;
    motor->telemetry.torque_nm =
        motor->telemetry.q_current_a * motor->config.torque_constant_nm_per_a;

    /* d/q 各一个控制器实例，共用电流环参数；d 轴目标恒为 0。 */
    requested_d = foc_ctrl_step(&motor->d_ctrl, &motor->config.current_loop,
                                motor->config.current_period_s,
                                target_d, motor->telemetry.d_current_a,
                                -voltage_limit, voltage_limit);
    requested_q = foc_ctrl_step(&motor->q_ctrl, &motor->config.current_loop,
                                motor->config.current_period_s,
                                target_q, motor->telemetry.q_current_a,
                                -voltage_limit, voltage_limit);
    if (!finite_float(requested_d) || !finite_float(requested_q))
    {
        foc_latch_fault(motor, FOC_FAULT_NUMERIC);
        return false;
    }
    applied_d = requested_d;
    applied_q = requested_q;
    magnitude_squared = applied_d * applied_d + applied_q * applied_q;
    if (magnitude_squared > voltage_limit * voltage_limit)
    {
        /* 电压圆限幅：等比缩放；只有开启积分的 PID 才做反算。
         * Ki=0 的 P/PD 以及 LADRC/SMC 不应产生隐藏积分偏置。 */
        float scale = voltage_limit / sqrtf(magnitude_squared);

        applied_d *= scale;
        applied_q *= scale;
        if (motor->config.current_loop.algo == FOC_CTRL_PID &&
            motor->config.current_loop.ki > 0.0f)
        {
            motor->d_ctrl.integral = clamp(motor->d_ctrl.integral +
                                           TRACKING_GAIN * (applied_d - requested_d),
                                           -voltage_limit, voltage_limit);
            motor->q_ctrl.integral = clamp(motor->q_ctrl.integral +
                                           TRACKING_GAIN * (applied_q - requested_q),
                                           -voltage_limit, voltage_limit);
        }
        motor->d_ctrl.u_prev = applied_d;
        motor->q_ctrl.u_prev = applied_q;
        if (motor->telemetry.saturation_count < UINT32_MAX)
        {
            ++motor->telemetry.saturation_count;
        }
    }
    motor->telemetry.d_voltage_v = applied_d;
    motor->telemetry.q_voltage_v = applied_q;

    /* 反 Park：d/q 电压 → α/β 电压。 */
    voltage_alpha = applied_d * cosine - applied_q * sine;
    voltage_beta = applied_d * sine + applied_q * cosine;
    /* SVPWM：α/β 电压 → 三相占空比（母线电压归一化 + 中点注入）。 */
    phase_a = voltage_alpha / motor->telemetry.bus_voltage_v;
    phase_b = (-0.5f * voltage_alpha + SQRT3_OVER_2 * voltage_beta) / motor->telemetry.bus_voltage_v;
    phase_c = (-0.5f * voltage_alpha - SQRT3_OVER_2 * voltage_beta) / motor->telemetry.bus_voltage_v;
    maximum = phase_a;
    minimum = phase_a;
    if (phase_b > maximum)
    {
        maximum = phase_b;
    }
    if (phase_c > maximum)
    {
        maximum = phase_c;
    }
    if (phase_b < minimum)
    {
        minimum = phase_b;
    }
    if (phase_c < minimum)
    {
        minimum = phase_c;
    }
    midpoint = 0.5f * (maximum + minimum);
    motor->telemetry.duty_a = clamp(0.5f + phase_a - midpoint, 0.0f, 1.0f);
    motor->telemetry.duty_b = clamp(0.5f + phase_b - midpoint, 0.0f, 1.0f);
    motor->telemetry.duty_c = clamp(0.5f + phase_c - midpoint, 0.0f, 1.0f);
    if (!finite_float(motor->telemetry.duty_a) ||
        !finite_float(motor->telemetry.duty_b) ||
        !finite_float(motor->telemetry.duty_c))
    {
        foc_latch_fault(motor, FOC_FAULT_NUMERIC);
        return false;
    }
    /* 先提交有效向量再首次使能，避免使能瞬间输出陈旧比较值。 */
    motor->port.set_pwm(motor->port.context, motor->telemetry.duty_a,
                        motor->telemetry.duty_b, motor->telemetry.duty_c);
    if (!motor->output_enabled)
    {
        if (!motor->port.set_enabled(motor->port.context, true))
        {
            foc_latch_fault(motor, FOC_FAULT_DRIVER);
            return false;
        }
        motor->output_enabled = true;
    }
    return true;
}

/* ============================ 电流环节拍 ============================ */

static void feedback_step(foc_motor_t *m, const foc_sample_t *s)
{
    foc_applied_voltage_t v=m->applied_voltage;
    float b=((float)s->phase_b_adc-m->offset_b)*m->config.current_amp_per_count;
    float c=((float)s->phase_c_adc-m->offset_c)*m->config.current_amp_per_count;
    bool fresh=m->voltage_pending && (!m->voltage_have_epoch ||
                (uint32_t)(v.epoch-m->voltage_last_epoch)==1U);
    bool warmup=m->sensorless_active && m->sensorless.phase==FOC_SENSORLESS_ALIGN &&
                m->sensorless.phase_time_s<=3.0f*m->config.current_period_s;
    m->voltage_pending=false;
    if (!fresh || !finite_float(v.alpha_v) || !finite_float(v.beta_v) ||
        (v.state!=FOC_VOLTAGE_VALID && !(v.state==FOC_VOLTAGE_WARMUP && warmup))) {
        v.state=FOC_VOLTAGE_INVALID;
        m->feedback_observer_reason=FOC_SENSORLESS_REASON_VOLTAGE;
        if (m->sensorless_active) {
            foc_sensorless_abort(&m->sensorless, FOC_SENSORLESS_REASON_VOLTAGE);
            foc_latch_fault(m, FOC_FAULT_SENSORLESS);return;
        }
    }
    m->voltage_last_epoch=v.epoch;m->voltage_have_epoch=true;
    /* Stationary alignment does not use the observer. Keep checking the
     * voltage sample sequence and leave the precomputed observer ready for I/f. */
    if (m->sensorless_active && m->sensorless.phase == FOC_SENSORLESS_ALIGN) return;
    foc_observer_step(&m->observer,-b-c,(b-c)*INV_SQRT3,&v);
    if(m->observer.output.numeric_fault)m->feedback_observer_reason=FOC_SENSORLESS_REASON_NUMERIC;
    else if(m->observer.output.valid)m->feedback_observer_reason=FOC_SENSORLESS_REASON_NONE;
    if (m->sensorless_active && m->observer.output.numeric_fault) {
        foc_sensorless_abort(&m->sensorless,FOC_SENSORLESS_REASON_NUMERIC);
        foc_latch_fault(m,FOC_FAULT_SENSORLESS|FOC_FAULT_NUMERIC);
    }
}

void foc_step(foc_motor_t *m, const foc_sample_t *s)
{
    float limit;

    if (m == NULL || !m->initialized)
    {
        return;
    }
    if (m->config.feedback.source != FOC_FEEDBACK_SENSORLESS) update_encoder(m);
    if (m->state == FOC_FAULTED)
    {
        return;
    }
    if (s == NULL)
    {
        foc_latch_fault(m, FOC_FAULT_ADC);
        return;
    }
    m->telemetry.bus_voltage_v = s->bus_voltage_v;
    if (s->driver_fault)
    {
        foc_latch_fault(m, FOC_FAULT_DRIVER);
        return;
    }
    if (m->state == FOC_STOPPED)
    {
        return;
    }
    /* ADC 打到量程端点说明采样链异常，立即锁存。 */
    if (s->phase_b_adc == 0U || s->phase_c_adc == 0U ||
        s->phase_b_adc >= m->config.adc_max_count ||
        s->phase_c_adc >= m->config.adc_max_count)
    {
        foc_latch_fault(m, FOC_FAULT_ADC);
        return;
    }
    if (m->state == FOC_CALIBRATING)
    {
        if (m->sensorless_active) {
            foc_sensorless_step(&m->sensorless,&m->config.feedback,&m->observer.output,
                m->config.current_period_s,false,false,0.0f,0.0f,0.0f);
            if (m->sensorless.phase==FOC_SENSORLESS_FAILED) {
                foc_latch_fault(m,FOC_FAULT_SENSORLESS);return;
            }
        }
        calibrate_step(m, s);
        return;
    }
    if (!in_range(s->bus_voltage_v, m->config.bus_min_v, m->config.bus_max_v))
    {
        foc_latch_fault(m, FOC_FAULT_BUS);
        return;
    }
    if (m->config.feedback.source != FOC_FEEDBACK_SENSORLESS && !encoder_fresh(m))
    {
        foc_latch_fault(m, FOC_FAULT_ENCODER);
        return;
    }
    if (!update_currents(m, s))
    {
        return;
    }
    if (m->config.feedback.source != FOC_FEEDBACK_ENCODER && m->state==FOC_RUNNING) {
        feedback_step(m,s);
        if (m->state==FOC_FAULTED) return;
    }

    /* 可用电压幅值 = 母线/√3 × 调制限制。 */
    limit = s->bus_voltage_v * INV_SQRT3 * m->config.modulation_limit;
    if (m->sensorless_active) {
        foc_sensorless_phase_t previous=m->sensorless.phase;
        float dt=m->config.current_period_s;
        if (previous==FOC_SENSORLESS_ALIGN && m->sensorless.phase_time_s>0.0f) {
            float end=m->config.feedback.align_time_s;
            float elapsed=m->sensorless.phase_time_s;
            if (elapsed>=0.5f*end && elapsed+0.040f>=end) {
                m->sensorless.align_current_sum_a+=m->telemetry.d_current_a;
                ++m->sensorless.align_current_samples;
            }
        }
        float bus_step=m->feedback_previous_bus_v>0.0f?
            fabsf(s->bus_voltage_v-m->feedback_previous_bus_v)/m->feedback_previous_bus_v:0.0f;
        float saturated=(m->applied_voltage.saturated ||
            m->telemetry.saturation_count!=m->feedback_last_saturation_count)?1.0f:0.0f;
        m->feedback_previous_bus_v=s->bus_voltage_v;
        m->feedback_last_saturation_count=m->telemetry.saturation_count;
        m->feedback_saturation_ratio+=clamp(dt/0.02f,0.0f,1.0f)*
            (saturated-m->feedback_saturation_ratio);
        if (previous==FOC_SENSORLESS_CLOSED) {
            m->telemetry.mechanical_speed_rad_s=m->observer.output.speed_rad_s/m->config.pole_pairs;
            m->telemetry.q_target_a=m->feedback_requested_current_a;
            update_current_target(m);
            if (m->state==FOC_FAULTED) return;
            m->feedback_requested_current_a=m->telemetry.q_target_a;
        }
        else if (previous==FOC_SENSORLESS_BLEND) {
            m->telemetry.mechanical_speed_rad_s=m->observer.output.speed_rad_s/m->config.pole_pairs;
            if (m->mode==FOC_MODE_SPEED) {
                if (m->speed_count==0U)
                    m->feedback_requested_current_a=speed_step(m,m->sensorless.forced_speed_rad_s/m->config.pole_pairs);
                ++m->speed_count;
                if (m->speed_count>=m->config.speed_divider) m->speed_count=0U;
            } else {
                float sine, numerator, denominator;
                float rotor=m->observer.output.angle_rad;
                float forced=m->sensorless.forced_angle_rad;
                float control=m->sensorless.control_angle_rad;
                float next_forced=m->sensorless.forced_speed_rad_s*dt;
                if (m->port.sincos!=NULL) {
                    m->port.sincos(rotor-forced-next_forced,&sine,&numerator);
                    m->port.sincos(rotor-control-next_forced,&sine,&denominator);
                } else {
                    numerator=cosf(rotor-forced-next_forced);
                    denominator=cosf(rotor-control-next_forced);
                }
                /* Current mode has no dependency on speed-loop gains. Keep
                 * the I/f rotor-q torque projection as the frame rotates. */
                m->feedback_requested_current_a=clamp((float)m->sensorless.direction*
                    m->config.feedback.if_current_a*numerator/fmaxf(denominator,0.05f),
                    -m->config.current_limit_a,m->config.current_limit_a);
            }
            m->telemetry.q_target_a=m->feedback_requested_current_a;
        }
        else m->telemetry.q_target_a=(float)m->sensorless.direction*m->config.feedback.if_current_a;
        foc_sensorless_step(&m->sensorless,&m->config.feedback,&m->observer.output,dt,
            m->current_calibrated,m->applied_voltage.state==FOC_VOLTAGE_VALID,
            m->feedback_saturation_ratio,bus_step,m->telemetry.q_target_a);
        if (m->sensorless.phase==FOC_SENSORLESS_FAILED) {
            foc_latch_fault(m,FOC_FAULT_SENSORLESS);return;
        }
        if (previous==FOC_SENSORLESS_QUALIFY && m->sensorless.phase==FOC_SENSORLESS_BLEND &&
            m->mode==FOC_MODE_SPEED) {
            float delta=m->observer.output.angle_rad-m->sensorless.forced_angle_rad;
            float iq=m->sensorless.q_target_a*cosf(delta);
            float measurement=m->observer.output.speed_rad_s/m->config.pole_pairs;
            float error=(m->sensorless.forced_speed_rad_s-m->observer.output.speed_rad_s)/m->config.pole_pairs;
            foc_ctrl_reset(&m->speed_ctrl);m->speed_count=0U;
            m->speed_ctrl.integral=iq-m->config.speed_loop.kp*error;
            m->speed_ctrl.z1=measurement;
            m->speed_ctrl.z2=m->config.speed_loop.wc*error-m->config.speed_loop.b0*iq;
            m->speed_ctrl.u_prev=iq;m->speed_ctrl.prev_meas=measurement;
            m->speed_ctrl.measurement_initialized=true;m->feedback_requested_current_a=iq;
        }
        if (previous==FOC_SENSORLESS_ALIGN && m->sensorless.phase==FOC_SENSORLESS_IF) {
            float sign=(float)m->sensorless.direction;
            float ramp_cap=m->config.feedback.current_slew_a_s*m->config.feedback.align_time_s;
            float expected=fminf(m->config.feedback.align_current_a,ramp_cap);
            uint32_t samples=m->sensorless.align_current_samples;
            float mean_current=samples?m->sensorless.align_current_sum_a/(float)samples:m->telemetry.d_current_a;
            /* Mirror the encoder alignment rule: a d current that never
             * reached half of what the ramp requested means the voltage
             * limit starved the loop or the rotor cannot follow. Fail now
             * with ALIGNMENT instead of coasting into a later TIMEOUT. */
            if (!finite_float(mean_current) || mean_current < 0.5f*expected) {
                foc_sensorless_abort(&m->sensorless,FOC_SENSORLESS_REASON_ALIGNMENT);
                foc_latch_fault(m,FOC_FAULT_SENSORLESS);
                return;
            }
            m->q_ctrl=m->d_ctrl;
            m->q_ctrl.integral*=sign;m->q_ctrl.prev_meas*=sign;
            m->q_ctrl.z1*=sign;m->q_ctrl.z2*=sign;m->q_ctrl.u_prev*=sign;
            foc_ctrl_reset(&m->d_ctrl);
            /* The observer was initialized by START outside the ISR and has
             * not consumed alignment samples. Its next input starts I/f. */
        }
        if (m->sensorless.phase==FOC_SENSORLESS_ALIGN && limit>m->config.feedback.align_voltage_v)
            limit=m->config.feedback.align_voltage_v;
        m->telemetry.mechanical_angle_rad=m->sensorless.relative_angle_rad/m->config.pole_pairs;
        m->telemetry.mechanical_speed_rad_s=m->observer.output.speed_rad_s/m->config.pole_pairs;
        m->telemetry.q_target_a=m->sensorless.q_target_a;
        /* LESO must see the current actually released by the slew limiter. */
        if (m->sensorless.phase==FOC_SENSORLESS_BLEND || m->mode==FOC_MODE_SPEED)
            m->speed_ctrl.u_prev=m->sensorless.q_target_a;
        (void)control_step(m,m->sensorless.control_angle_rad,m->sensorless.d_target_a,
                            m->sensorless.q_target_a,limit);
        return;
    }
    if (m->state == FOC_ALIGNING)
    {
        /* 对齐：θ=0 注入 d 轴电流，前 1/4 时间斜坡上升。 */
        uint32_t ramp_ticks = m->config.alignment_ticks / 4U;
        float ramp;

        if (ramp_ticks == 0U)
        {
            ramp_ticks = 1U;
        }
        ramp = clamp((float)(m->alignment_count + 1U) / (float)ramp_ticks, 0.0f, 1.0f);
        if (limit > m->config.alignment_voltage_v)
        {
            limit = m->config.alignment_voltage_v;
        }
        if (!control_step(m, 0.0f, m->config.alignment_current_a * ramp, 0.0f, limit))
        {
            return;
        }
        ++m->alignment_count;
        if (m->alignment_count >= m->config.alignment_ticks)
        {
            /* d 轴电流确实建立才算对齐成功；电压限幅饿死环路时转子没跟上，
             * 记下的零位是错的——拒绝而不是带病接受。 */
            if (fabsf(m->telemetry.d_current_a) <
                0.5f * m->config.alignment_current_a)
            {
                foc_latch_fault(m, FOC_FAULT_CONFIG);
                return;
            }
            m->electrical_offset_rad =
                wrap_angle(m->telemetry.mechanical_angle_rad *
                           (float)m->config.pole_pairs);
            m->aligned = true;
            foc_stop(m);
        }
    }
    else if (m->state == FOC_RUNNING)
    {
        /* 运行：机械角×极对数-零位 = 电角度，然后走完整内环。 */
        float theta = wrap_angle(m->telemetry.mechanical_angle_rad *
                                 (float)m->config.pole_pairs -
                                 m->electrical_offset_rad);

        update_current_target(m);
        /* 目标更新可能已锁存故障（Kt 被清、外环发散），
         * 此时 control_step 会重新使能桥——必须直接返回。 */
        if (m->state != FOC_RUNNING)
        {
            return;
        }
        (void)control_step(m, theta, 0.0f, m->telemetry.q_target_a, limit);
    }
}

bool foc_runtime_loop_active(const foc_motor_t *m, uint8_t loop)
{
    if(m==NULL || !m->initialized || m->state!=FOC_RUNNING ||
       !m->output_enabled || m->faults!=FOC_FAULT_NONE || loop>2U) return false;
    if(loop==0U) return true;
    if(loop==1U) return m->mode==FOC_MODE_SPEED || m->mode==FOC_MODE_POSITION;
    return m->mode==FOC_MODE_POSITION;
}

bool foc_prepare_runtime_gains(const foc_config_t *c, uint8_t loop,
    foc_ctrl_algo_t algorithm, const float values[3], foc_ctrl_cfg_t *out)
{
    foc_ctrl_cfg_t candidate;
    float dt;
    if(c==NULL || values==NULL || out==NULL || loop>2U) return false;
    candidate=loop==0U?c->current_loop:(loop==1U?c->speed_loop:c->position_loop);
    if(candidate.algo!=algorithm) return false;
    if(algorithm==FOC_CTRL_PID) {
        if(!in_range(values[0],0.0f,1000.0f) || !in_range(values[1],0.0f,1000.0f) ||
           !in_range(values[2],0.0f,1000000.0f)) return false;
        if(loop==0U && values[0]==0.0f && values[1]==0.0f) return false;
        candidate.kp=values[0];candidate.ki=values[1];candidate.kd=values[2];
    } else if(algorithm==FOC_CTRL_LADRC) {
        if(!in_range(values[0],0.0001f,1000000.0f) || !in_range(values[1],0.1f,100000.0f) ||
           !in_range(values[2],0.1f,100000.0f)) return false;
        candidate.b0=values[0];candidate.wc=values[1];candidate.wo=values[2];
    } else if(algorithm==FOC_CTRL_SMC) {
        if(!in_range(values[0],0.0f,1000.0f) || !in_range(values[1],0.0f,1000000.0f) ||
           !in_range(values[2],0.0001f,1000000.0f)) return false;
        if(loop==0U && values[0]==0.0f && values[1]==0.0f) return false;
        candidate.kp=values[0];candidate.k_switch=values[1];candidate.phi=values[2];
    } else return false;
    dt=c->current_period_s*(loop==0U?1.0f:(float)c->speed_divider);
    if(!finite_float(dt) || dt<=0.0f || !loop_period_valid(&candidate,dt)) return false;
    *out=candidate;
    return true;
}

bool foc_apply_runtime_gains(foc_motor_t *m, uint8_t loop,
    foc_ctrl_algo_t algorithm, const float values[3])
{
    foc_ctrl_cfg_t candidate;
    if(m==NULL || !m->initialized || m->faults!=FOC_FAULT_NONE ||
       (m->state!=FOC_STOPPED && m->state!=FOC_RUNNING) ||
       (m->state==FOC_STOPPED && m->output_enabled)) return false;
    if(m->state==FOC_RUNNING && (!foc_runtime_loop_active(m,loop) ||
       m->config.feedback.source==FOC_FEEDBACK_SENSORLESS)) return false;
    if(!foc_prepare_runtime_gains(&m->config,loop,algorithm,values,&candidate)) return false;
    if(loop==0U) m->config.current_loop=candidate;
    else if(loop==1U) m->config.speed_loop=candidate;
    else m->config.position_loop=candidate;
    return true;
}

bool foc_apply_config(foc_motor_t *m, const foc_config_t *c)
{
    foc_config_t candidate;
    if (m == NULL || c == NULL || !m->initialized ||
        m->state != FOC_STOPPED || m->output_enabled ||
        m->faults != FOC_FAULT_NONE)
    {
        return false;
    }
    candidate = *c;
    if (!foc_config_valid(&candidate)) return false;
    if (candidate.pole_pairs != m->config.pole_pairs ||
        candidate.encoder_direction != m->config.encoder_direction)
    {
        m->aligned = false;
    }
    if (candidate.encoder_direction != m->config.encoder_direction)
    {
        m->encoder_valid = false;
        m->encoder_updated = false;
    }
    if (candidate.current_amp_per_count != m->config.current_amp_per_count ||
        candidate.adc_max_count != m->config.adc_max_count)
    {
        m->current_calibrated = false;
    }
    m->config = candidate;
    memset(&m->observer,0,sizeof(m->observer));
    memset(&m->sensorless,0,sizeof(m->sensorless));
    m->voltage_pending=false;m->voltage_have_epoch=false;
    m->target = 0.0f;
    clear_impedance_targets(m);
    reset_controllers(m);
    return true;
}
