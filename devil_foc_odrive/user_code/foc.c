#include "foc.h"

#include <math.h>
#include <string.h>

#define FOC_MIN_BUS_VOLTAGE       (1.0f)
#define FOC_TRACKING_GAIN         (0.20f)

static float wrap_electrical_angle(float angle)
{
    angle = fmodf(angle, USER_CODE_TWO_PI);
    if (angle < 0.0f)
    {
        angle += USER_CODE_TWO_PI;
    }
    return angle;
}

static void reset_current_controllers(FOC *foc)
{
    pid_reset(&foc->ctrl.current_i_d_pid);
    pid_reset(&foc->ctrl.current_i_q_pid);
    foc->u_d = 0.0f;
    foc->u_q = 0.0f;
}

static void write_safe_pwm(FOC *foc)
{
    foc->t_cm_a = 0U;
    foc->t_cm_b = 0U;
    foc->t_cm_c = 0U;
    if (foc->config.set_pwm != NULL)
    {
        foc->config.set_pwm(foc->config.pwm_context, 0U, 0U, 0U);
    }
    foc->output_active = false;
}

static bool set_gate_enabled(FOC *foc, bool enabled)
{
    bool success = true;

    if (foc->config.set_output_enabled != NULL)
    {
        success = foc->config.set_output_enabled(foc->config.pwm_context,
                                                 enabled);
    }
    foc->gate_enabled = enabled && success;
    return success;
}

static void raise_fault(FOC *foc, uint32_t fault)
{
    foc->fault_flags |= fault;
    foc->state = FOC_FAULT;
    reset_current_controllers(foc);
    write_safe_pwm(foc);
    (void)set_gate_enabled(foc, false);
}

static void update_encoder_cache(FOC *foc)
{
    ENCODER_SNAPSHOT snapshot;

    /* 编码器任务约 1 kHz 更新一次数据；20 kHz 电流环只读取无锁快照，
     * 避免在高频 ISR 内访问 SPI。快照未更新时累计其陈旧周期数。 */
    if (encoder_try_snapshot(&foc->encoder, &snapshot))
    {
        if (snapshot.sequence != foc->encoder_cache.sequence)
        {
            foc->encoder_cache = snapshot;
            foc->encoder_age_ticks = 0U;
            foc->encoder_valid = true;
        }
        else if (foc->encoder_age_ticks < UINT32_MAX)
        {
            foc->encoder_age_ticks++;
        }
    }
    else if (foc->encoder_age_ticks < UINT32_MAX)
    {
        foc->encoder_age_ticks++;
    }

    if (foc->encoder_valid)
    {
        /* 用最近速度对机械角做短时线性预测，减小 1 kHz 采样造成的阶梯角度。 */
        float prediction_time = (float)foc->encoder_age_ticks *
                                foc->config.control_period_s;
        foc->motor.position = foc->encoder_cache.position +
                              foc->encoder_cache.speed * prediction_time;
        foc->motor.position_total = foc->encoder_cache.position_total +
                                    foc->encoder_cache.speed * prediction_time;
        foc->motor.speed = foc->encoder_cache.speed;
        foc->motor.turns = foc->encoder_cache.turns;
    }
}

static bool encoder_is_fresh(const FOC *foc)
{
    return foc->encoder_valid &&
           (foc->encoder_age_ticks <= foc->config.encoder_timeout_ticks);
}

static void update_current_measurements(FOC *foc, uint16_t phase_b_adc,
                                        uint16_t phase_c_adc)
{
    /* 板上仅同步采样 B、C 两相；减去上电零偏并换算为安培后做一阶滤波。
     * 三相星形连接满足 ia + ib + ic = 0，因此 A 相由另外两相重构。 */
    float i_b_raw = ((float)phase_b_adc -
                     foc->current_calibration.i_b_adc_zero) *
                    foc->config.current_amp_per_count;
    float i_c_raw = ((float)phase_c_adc -
                     foc->current_calibration.i_c_adc_zero) *
                    foc->config.current_amp_per_count;
    float alpha = foc->config.current_filter_alpha;

    foc->motor.i_b += alpha * (i_b_raw - foc->motor.i_b);
    foc->motor.i_c += alpha * (i_c_raw - foc->motor.i_c);
    foc->motor.i_a = -(foc->motor.i_b + foc->motor.i_c);
}

static bool current_is_safe(const FOC *foc)
{
    float maximum = fabsf(foc->motor.i_a);
    if (fabsf(foc->motor.i_b) > maximum)
    {
        maximum = fabsf(foc->motor.i_b);
    }
    if (fabsf(foc->motor.i_c) > maximum)
    {
        maximum = fabsf(foc->motor.i_c);
    }
    return maximum <= foc->config.over_current_limit_a;
}

static void clarke_transform(FOC *foc)
{
    foc->i_alpha = foc->motor.i_a;
    foc->i_beta = (foc->motor.i_b - foc->motor.i_c) * FOC_SQRT3_OVER_3;
}

static void park_transform(FOC *foc, float cosine, float sine)
{
    foc->i_d = foc->i_alpha * cosine + foc->i_beta * sine;
    foc->i_q = -foc->i_alpha * sine + foc->i_beta * cosine;
}

static void inverse_park_transform(FOC *foc, float cosine, float sine)
{
    foc->u_alpha = foc->u_d * cosine - foc->u_q * sine;
    foc->u_beta = foc->u_d * sine + foc->u_q * cosine;
}

static void svpwm_output(FOC *foc)
{
    /* 将 alpha/beta 电压投影为三相归一化电压，再注入零序偏置。
     * 最大值和最小值中心化可充分利用母线电压，并保持占空比在 [0, 1]。 */
    float phase_a = foc->u_alpha / foc->u_dc;
    float phase_b = (-0.5f * foc->u_alpha +
                     FOC_SQRT3_OVER_2 * foc->u_beta) / foc->u_dc;
    float phase_c = (-0.5f * foc->u_alpha -
                     FOC_SQRT3_OVER_2 * foc->u_beta) / foc->u_dc;
    float maximum = fmaxf(phase_a, fmaxf(phase_b, phase_c));
    float minimum = fminf(phase_a, fminf(phase_b, phase_c));
    float offset = -0.5f * (maximum + minimum);
    float duty_a = limited(0.5f + phase_a + offset, 1.0f, 0.0f);
    float duty_b = limited(0.5f + phase_b + offset, 1.0f, 0.0f);
    float duty_c = limited(0.5f + phase_c + offset, 1.0f, 0.0f);

    foc->t_cm_a = (uint16_t)(duty_a * (float)foc->pwm_max_cnt + 0.5f);
    foc->t_cm_b = (uint16_t)(duty_b * (float)foc->pwm_max_cnt + 0.5f);
    foc->t_cm_c = (uint16_t)(duty_c * (float)foc->pwm_max_cnt + 0.5f);
    foc->config.set_pwm(foc->config.pwm_context, foc->t_cm_a,
                        foc->t_cm_b, foc->t_cm_c);
    foc->output_active = true;
}

static void limit_voltage_vector(FOC *foc)
{
    /* SVPWM 线性调制区的电压矢量上限为 Vbus/sqrt(3)，再乘调制度留裕量。
     * 超限时 d/q 两轴同比例缩放，以保持请求电压矢量的方向不变。 */
    float voltage_limit = foc->u_dc * FOC_SQRT3_OVER_3 *
                          foc->config.modulation_limit;
    float magnitude_squared = foc->u_d * foc->u_d + foc->u_q * foc->u_q;

    if (magnitude_squared > voltage_limit * voltage_limit)
    {
        float scale = voltage_limit / sqrtf(magnitude_squared);
        float applied_d = foc->u_d * scale;
        float applied_q = foc->u_q * scale;

        /* 把“请求值与实际施加值”的差回跟到积分器，抑制电压饱和后的积分累积。 */
        foc->ctrl.current_i_d_pid.i_out += FOC_TRACKING_GAIN *
            (applied_d - foc->u_d);
        foc->ctrl.current_i_q_pid.i_out += FOC_TRACKING_GAIN *
            (applied_q - foc->u_q);
        foc->ctrl.current_i_d_pid.i_out = limited(
            foc->ctrl.current_i_d_pid.i_out,
            foc->ctrl.current_i_d_pid.i_limited,
            -foc->ctrl.current_i_d_pid.i_limited);
        foc->ctrl.current_i_q_pid.i_out = limited(
            foc->ctrl.current_i_q_pid.i_out,
            foc->ctrl.current_i_q_pid.i_limited,
            -foc->ctrl.current_i_q_pid.i_limited);

        foc->u_d = applied_d;
        foc->u_q = applied_q;
        foc->saturation_count++;
    }
}

static void output_voltage_vector(FOC *foc, float cosine, float sine)
{
    limit_voltage_vector(foc);
    inverse_park_transform(foc, cosine, sine);
    svpwm_output(foc);
}

static void run_current_control(FOC *foc)
{
    float mechanical_position;
    float cosine;
    float sine;

    if (!encoder_is_fresh(foc))
    {
        raise_fault(foc, FOC_FAULT_ENCODER);
        return;
    }
    if (!current_is_safe(foc))
    {
        raise_fault(foc, FOC_FAULT_OVERCURRENT);
        return;
    }

    /* 控制链路：机械角 -> 电角度 -> Clarke/Park -> d/q 电流 PI
     * -> 电压矢量限幅 -> 逆 Park -> SVPWM。 */
    mechanical_position = foc->motor.position - foc->motor.position_zero;
    foc->theta = wrap_electrical_angle((float)foc->dir *
                                       (float)foc->motor.pole_pairs *
                                       mechanical_position);
    cosine = arm_cos_f32(foc->theta);
    sine = arm_sin_f32(foc->theta);
    clarke_transform(foc);
    park_transform(foc, cosine, sine);

    foc->u_d = pid_calculate(&foc->ctrl.current_i_d_pid,
                             foc->ctrl.expect_i_d, foc->i_d,
                             foc->config.control_period_s);
    foc->u_q = pid_calculate(&foc->ctrl.current_i_q_pid,
                             foc->ctrl.expect_i_q, foc->i_q,
                             foc->config.control_period_s);
    output_voltage_vector(foc, cosine, sine);
}

static void run_current_calibration(FOC *foc, uint16_t phase_b_adc,
                                    uint16_t phase_c_adc)
{
    FOC_CURRENT_CALIBRATION *calibration = &foc->current_calibration;

    /* 电机无输出时累计 ADC 原始值，取平均作为 B/C 两路电流零偏。 */
    calibration->i_b_adc_sum += phase_b_adc;
    calibration->i_c_adc_sum += phase_c_adc;
    calibration->index++;

    if (calibration->index >= foc->config.current_calibration_samples)
    {
        calibration->i_b_adc_zero = (float)calibration->i_b_adc_sum /
                                    (float)calibration->index;
        calibration->i_c_adc_zero = (float)calibration->i_c_adc_sum /
                                    (float)calibration->index;
        calibration->valid = true;
        foc->motor.i_a = 0.0f;
        foc->motor.i_b = 0.0f;
        foc->motor.i_c = 0.0f;
        foc->alignment_counter = 0U;
        if (foc->config.alignment_samples > 0U)
        {
            foc->state = FOC_ALIGN;
        }
        else
        {
            foc->state = FOC_STOP;
            write_safe_pwm(foc);
            (void)set_gate_enabled(foc, false);
        }
    }
}

static void run_alignment(FOC *foc)
{
    uint32_t ramp_samples;
    float ramp;

    if (!encoder_is_fresh(foc))
    {
        raise_fault(foc, FOC_FAULT_ENCODER);
        return;
    }
    if (!current_is_safe(foc))
    {
        raise_fault(foc, FOC_FAULT_OVERCURRENT);
        return;
    }

    /* 前 1/4 对齐时间将 d 轴电压平滑升至目标值，降低转子突然跳动。
     * 此时固定电角度为 0，结束后把稳定的机械角记录为零位。 */
    ramp_samples = foc->config.alignment_samples / 4U;
    if (ramp_samples == 0U)
    {
        ramp_samples = 1U;
    }
    ramp = limited((float)foc->alignment_counter / (float)ramp_samples,
                   1.0f, 0.0f);

    foc->theta = 0.0f;
    foc->u_d = foc->config.alignment_voltage_v * ramp;
    foc->u_q = 0.0f;
    output_voltage_vector(foc, 1.0f, 0.0f);
    foc->alignment_counter++;

    if (foc->alignment_counter >= foc->config.alignment_samples)
    {
        foc->motor.position_zero = foc->motor.position;
        foc->state = FOC_STOP;
        reset_current_controllers(foc);
        write_safe_pwm(foc);
        (void)set_gate_enabled(foc, false);
    }
}

void foc_config_default(FOC_CONFIG *config)
{
    if (config == NULL)
    {
        return;
    }

    memset(config, 0, sizeof(*config));
    config->pwm_period_counts = 4000U;   /* 当前 TIM1 ARR 默认值 */
    config->control_period_s = 0.00005f; /* 50 us，即 20 kHz 电流环 */
    config->bus_voltage_v = 12.0f;       /* 默认直流母线电压 */
    config->modulation_limit = 0.95f;    /* 预留 5% 调制裕量 */
    /* 3.3 V ADC / 4095 / 10 mohm 采样电阻 / 20 V/V 放大增益。 */
    config->current_amp_per_count = 3.3f / 4095.0f / 0.01f / 20.0f;
    config->current_filter_alpha = 0.20f; /* 电流一阶低通滤波系数 */
    config->over_current_limit_a = 7.5f;  /* 软件相过流阈值 */
    config->current_calibration_samples = 20000U; /* 20 kHz 下校准 1 s */
    config->alignment_voltage_v = 1.0f;   /* 对齐 d 轴电压 */
    config->alignment_samples = 10000U;   /* 20 kHz 下对齐 0.5 s */
    config->encoder_timeout_ticks = 100U; /* 20 kHz 下超时 5 ms */
    config->current_kp = 0.5f;            /* d/q 轴比例增益 */
    config->current_ki = 60.0f;           /* d/q 轴积分增益 */
    config->current_integral_limit_v = 2.0f; /* 积分项最大绝对值 2 V */
    config->pole_pairs = 7U;              /* 电机极对数 */
    config->direction = DIR_CCW;          /* 编码器与相序映射方向 */
    config->phase_resistance_ohm = 4.0f;  /* 电机相电阻参数 */
}

bool foc_init(FOC *foc, const FOC_CONFIG *config)
{
    if ((foc == NULL) || (config == NULL) || (config->set_pwm == NULL) ||
        (config->set_output_enabled == NULL) ||
        (config->pwm_period_counts == 0U) ||
        (config->control_period_s <= 0.0f) ||
        (config->bus_voltage_v < FOC_MIN_BUS_VOLTAGE) ||
        (config->modulation_limit <= 0.0f) ||
        (config->modulation_limit > 1.0f) ||
        (config->current_amp_per_count <= 0.0f) ||
        (config->current_filter_alpha <= 0.0f) ||
        (config->current_filter_alpha > 1.0f) ||
        (config->over_current_limit_a <= 0.0f) ||
        (config->encoder_timeout_ticks == 0U) ||
        (config->pole_pairs == 0U) ||
        ((config->direction != DIR_CW) && (config->direction != DIR_CCW)) ||
        (config->current_calibration_samples == 0U))
    {
        if (foc != NULL)
        {
            memset(foc, 0, sizeof(*foc));
            foc->fault_flags = FOC_FAULT_BAD_CONFIG;
            foc->state = FOC_FAULT;
        }
        return false;
    }

    memset(foc, 0, sizeof(*foc));
    foc->config = *config;
    foc->u_dc = config->bus_voltage_v;
    foc->pwm_max_cnt = config->pwm_period_counts;
    foc->dir = config->direction;
    motor_param_init(&foc->motor, config->pole_pairs,
                     config->phase_resistance_ohm);
    encoder_init(&foc->encoder, 0.001f, 100.0f);
    pid_init(&foc->ctrl.current_i_d_pid, config->current_kp,
             config->current_ki, 0.0f, config->current_integral_limit_v);
    pid_init(&foc->ctrl.current_i_q_pid, config->current_kp,
             config->current_ki, 0.0f, config->current_integral_limit_v);
    foc->state = FOC_CAL;
    write_safe_pwm(foc);
    if (!set_gate_enabled(foc, true))
    {
        foc->fault_flags = FOC_FAULT_BAD_CONFIG;
        foc->state = FOC_FAULT;
        return false;
    }
    return true;
}

void motor_param_init(BLDC_MOTOR *motor, uint8_t pole_pairs,
                      float phase_resistance_ohm)
{
    if (motor != NULL)
    {
        motor->pole_pairs = pole_pairs;
        motor->phase_resistance_ohm = phase_resistance_ohm;
    }
}

void foc_process_current_sample(FOC *foc, uint16_t phase_b_adc,
                                uint16_t phase_c_adc)
{
    if ((foc == NULL) || (foc->config.set_pwm == NULL))
    {
        return;
    }

    foc->control_tick++;
    update_encoder_cache(foc);

    switch (foc->state)
    {
        case FOC_CAL:
            run_current_calibration(foc, phase_b_adc, phase_c_adc);
            break;

        case FOC_ALIGN:
            update_current_measurements(foc, phase_b_adc, phase_c_adc);
            run_alignment(foc);
            break;

        case FOC_RUN:
            update_current_measurements(foc, phase_b_adc, phase_c_adc);
            run_current_control(foc);
            break;

        case FOC_STOP:
        case FOC_FAULT:
        case FOC_UNINITIALIZED:
        default:
            if (foc->output_active)
            {
                write_safe_pwm(foc);
            }
            break;
    }
}

bool foc_start(FOC *foc)
{
    if ((foc == NULL) || (foc->state != FOC_STOP) ||
        !foc->current_calibration.valid || !encoder_is_fresh(foc) ||
        (foc->fault_flags != FOC_FAULT_NONE))
    {
        return false;
    }

    reset_current_controllers(foc);
    if (!set_gate_enabled(foc, true))
    {
        raise_fault(foc, FOC_FAULT_BAD_CONFIG);
        return false;
    }
    foc->state = FOC_RUN;
    return true;
}

void foc_stop(FOC *foc)
{
    if (foc == NULL)
    {
        return;
    }
    foc->state = FOC_STOP;
    reset_current_controllers(foc);
    write_safe_pwm(foc);
    (void)set_gate_enabled(foc, false);
}

bool foc_start_calibration(FOC *foc)
{
    if ((foc == NULL) || ((foc->state != FOC_STOP) &&
                          (foc->state != FOC_FAULT)))
    {
        return false;
    }

    foc->state = FOC_STOP;
    foc->fault_flags = FOC_FAULT_NONE;
    memset(&foc->current_calibration, 0,
           sizeof(foc->current_calibration));
    foc->alignment_counter = 0U;
    reset_current_controllers(foc);
    write_safe_pwm(foc);
    if (!set_gate_enabled(foc, true))
    {
        raise_fault(foc, FOC_FAULT_BAD_CONFIG);
        return false;
    }
    foc->state = FOC_CAL;
    return true;
}

bool foc_clear_fault(FOC *foc)
{
    if ((foc == NULL) || (foc->state != FOC_FAULT))
    {
        return false;
    }

    {
        bool calibration_required = !foc->current_calibration.valid;

        foc->fault_flags = FOC_FAULT_NONE;
        foc->state = FOC_STOP;
        reset_current_controllers(foc);
        write_safe_pwm(foc);
        if (calibration_required)
        {
            if (!set_gate_enabled(foc, true))
            {
                raise_fault(foc, FOC_FAULT_BAD_CONFIG);
                return false;
            }
            foc->state = FOC_CAL;
        }
        else
        {
            (void)set_gate_enabled(foc, false);
        }
    }
    return true;
}

bool foc_set_direction(FOC *foc, FOC_DIRECTION direction)
{
    if ((foc == NULL) || (foc->state == FOC_RUN) ||
        ((direction != DIR_CW) && (direction != DIR_CCW)))
    {
        return false;
    }
    foc->dir = direction;
    return true;
}

void foc_set_current_targets(FOC *foc, float i_d, float i_q)
{
    float target_limit;

    if (foc == NULL)
    {
        return;
    }

    target_limit = foc->config.over_current_limit_a * 0.8f;
    foc->ctrl.expect_i_d = limited(i_d, target_limit, -target_limit);
    foc->ctrl.expect_i_q = limited(i_q, target_limit, -target_limit);
}

bool foc_set_bus_voltage(FOC *foc, float bus_voltage_v)
{
    if ((foc == NULL) || !isfinite(bus_voltage_v) ||
        (bus_voltage_v < FOC_MIN_BUS_VOLTAGE))
    {
        if (foc != NULL)
        {
            raise_fault(foc, FOC_FAULT_BUS_VOLTAGE);
        }
        return false;
    }
    foc->u_dc = bus_voltage_v;
    return true;
}

FOC_STATE foc_get_state(const FOC *foc)
{
    return (foc == NULL) ? FOC_UNINITIALIZED : foc->state;
}
