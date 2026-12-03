/*
 * motor_board.c —— MKS ODrive Mini 与 ODrive v3.6 的 foc_lib 板级适配。
 *
 * 职责（对应 SimpleFOC 的 driver/sensor/inline current sense 组合）:
 *   1. 硬件绑定: TIM1(/TIM8) PWM、ADC 注入采样、AS5047 SPI、DRV8301 门控；
 *   2. 调度桥接: 20kHz ADC ISR 调 foc_step，1kHz 任务经邮箱下发命令；
 *   3. 安全兜底: 母线窗口、软件过流、nFAULT、共享急停与板级故障锁存；
 *   4. 参数存储: 50 项协议参数 (0x0101~0x0132) ↔ 算法配置/诊断/板级共享配置；
 *   5. 辨识流程: 开环极对数/电角度辨识（替代手工 align 的自动标定）。
 *
 * 移植到其它驱动板: 保持 mailbox/param/diag 接口，重写硬件初始化与
 * ISR 里的采样/换算部分即可，foc_lib 与上位机协议完全复用。
 */
#include "motor_board.h"
#include "motor_devices.h"
#include "motor_jobs.h"
#include "motor_impedance.h"
#include "motor_current_impedance.h"
#include "motor_runtime_gains.h"
#include "motor_config_store.h"
#include "motor_flash.h"
#include "motor_tuning.h"
#include "motor_feedback.h"
#include "motor_feedback_adapter.h"
#include "motor_pwm_feedback.h"
#include "motor_protocol.h"
#include "adc.h"
#include "spi.h"
#include "tim.h"
#include <math.h>
#include <float.h>
#include <string.h>

foc_motor_t g_motors[BOARD_MOTOR_COUNT];
volatile uint32_t g_current_isr_max_cycles;
volatile uint32_t g_current_sample_count;
volatile motor_axis_timing_t g_axis_timing[BOARD_MOTOR_COUNT];
volatile motor_axis_fault_snapshot_t g_axis_first_fault[BOARD_MOTOR_COUNT];
/* Worst ISR time excluding cycles that executed a mailbox command; the
 * command path is a one-shot cost, the periodic path must stay bounded. */
volatile uint32_t g_isr_max_cycles_steady;
static volatile bool isr_command_ran;
/* Latched reason for the shared emergency stop; see motor_board.h codes. */
volatile uint32_t g_board_fault_reason;
volatile uint32_t g_board_first_fault_reason;
volatile uint32_t g_board_first_fault_sample;
/* SWD-only snapshot of the first failed deadline. Slots are stage, axis,
 * sample CNT, write CNT, final CNT, sample age in CPU cycles, and direction. */
volatile uint32_t g_board_deadline_trace[7];
/* Shared driver-fault snapshot; failed SPI reads can leave cached fields stale. */
volatile uint16_t g_driver_fault_status1;
volatile uint16_t g_driver_fault_status2;

static void board_fault_set(uint32_t reason)
{
    if (!g_board_fault_reason) {
        g_board_first_fault_sample = g_current_sample_count;
        g_board_first_fault_reason = reason;
    }
    g_board_fault_reason |= reason;
    motor_board_emergency_stop();
}

static motor_encoder_t encoders[BOARD_MOTOR_COUNT];
static motor_driver_t drivers[BOARD_MOTOR_COUNT];
static TIM_TypeDef *const pwm_timers[BOARD_MOTOR_COUNT] = {
    TIM1
#if BOARD_MOTOR_COUNT > 1
    , TIM8
#endif
};
static volatile uint16_t regular_adc[BOARD_REGULAR_ADC_COUNT];
static volatile bool bus_ready;
static volatile bool board_fault;
static volatile bool board_ready;
static volatile uint32_t last_adc_tick;
static volatile uint32_t last_bus_tick;
static uint16_t current_adc[BOARD_MOTOR_COUNT][2];
/* 速度反馈一阶滤波系数 α（协议 0x0131，全轴共用）。越小越平滑但滞后越大。
 * 板级服务以 1 kHz 由编码器差分测速，差分噪声会直接进入速度环，故必须滤波。 */
static float speed_filter_alpha = 0.2f;
static uint8_t adc_ready_mask;
static uint8_t adc_desync_streak;
static uint32_t adc_pair_cycle, adc_last_cycle;
static bool adc_cycle_valid;

typedef struct {
    volatile bool encoder_pending;
    float angle;
    float speed;
    volatile bool command_pending;
    motor_command_t command;
    float value;
    bool command_ok;
    uint32_t command_count;
} motor_mailbox_t;
static motor_mailbox_t mailboxes[BOARD_MOTOR_COUNT];
/* One global pending update serializes the global config revision. Receipts
 * are retained per axis/loop, including cancellation, for read-only recovery. */
static motor_runtime_gains_status_t gain_receipts[BOARD_MOTOR_COUNT][3];
static volatile bool gain_pending;
static uint8_t gain_motor, gain_loop;
static uint32_t gain_queued_tick;
static void runtime_gains_apply(void);
static void runtime_gains_cancel(uint8_t reason);
/* Retain the original command body even after STOP invalidates the live
 * target: a delayed duplicate may report status, but must never reapply it. */
static struct {
    uint32_t request_id, revision;
    foc_impedance_target_t target;
} impedance_receipts[BOARD_MOTOR_COUNT];
static struct {
    uint32_t request_id, revision;
    foc_current_impedance_target_t target;
} current_impedance_receipts[BOARD_MOTOR_COUNT];

/* Legacy DIAG mirrors the unified tuning engine; numeric values stay stable. */
typedef struct {
    volatile uint8_t state, reason;
    volatile float result_pp, result_offset;
} ident_state_t;
static ident_state_t ident;
static bool legacy_ident_start(void);
static void tuning_isr_step(void);
static motor_job_status_t active_job;
static uint32_t config_revision = 1U;
static volatile bool maintenance;
static uint32_t board_boot_nonce;
static uint32_t job_started_tick, job_lease_tick, job_expected_revision;
static uint8_t job_preset, job_flags;
static bool job_irreversible;
static void job_abort(uint8_t reason);
static void board_job_service(void);
static void config_boot_load(void);
static bool service_seen[BOARD_MOTOR_COUNT];
static struct {
    float angle, speed;
    uint32_t cycle, rejected_reads, rejected_jumps;
} encoder_service[BOARD_MOTOR_COUNT];
static motor_tuning_t tuning;
static bool tuning_started, identify_only;
static uint32_t tuning_encoder_us;
static uint32_t tuning_clock_cycle, tuning_clock_us, tuning_clock_remainder;
static uint32_t tuning_cycles_per_us, tuning_wait_encoder_us;
static float tuning_open_voltage;
static uint32_t tuning_saturation_count;
/* Accepted ADC batches may be dropped during an overrun. Their count is not
 * elapsed time: use DWT deltas (including wrap) for tuning deadlines/trajectory.
 * The board runs at an integer MHz; reject an invalid clock before starting. */
static bool tuning_clock_reset(void)
{
    uint32_t hz=HAL_RCC_GetHCLKFreq();
    if(hz<1000000U || hz%1000000U!=0U) return false;
    tuning_cycles_per_us=hz/1000000U;
    tuning_clock_cycle=DWT->CYCCNT;
    tuning_clock_us=0U; tuning_clock_remainder=0U; tuning_wait_encoder_us=0U;
    return true;
}
static uint32_t tuning_now_us(void)
{
    uint32_t cycle=DWT->CYCCNT, delta=cycle-tuning_clock_cycle;
    uint32_t remainder=delta%tuning_cycles_per_us+tuning_clock_remainder;
    tuning_clock_cycle=cycle;
    tuning_clock_us+=delta/tuning_cycles_per_us+remainder/tuning_cycles_per_us;
    tuning_clock_remainder=remainder%tuning_cycles_per_us;
    return tuning_clock_us;
}
static motor_pwm_feedback_t pwm_feedback[BOARD_MOTOR_COUNT];
static uint8_t pwm_voltage_state[BOARD_MOTOR_COUNT];
static motor_pwm_voltage_t pwm_voltage[BOARD_MOTOR_COUNT];
/* Snapshot all axes before any mailbox/FOC work. A CNT/DIR snapshot taken
 * only inside write_pwm cannot detect a whole-period computation overrun. */
static struct {
    uint32_t cycle, counter;
    bool down, active;
} pwm_sample_window[BOARD_MOTOR_COUNT];
static struct {
    motor_feedback_config_t candidate;
    motor_feedback_receipt_t receipt;
    uint32_t last_request_tick;
    bool active;
} feedback_transaction;

enum { ELECTRICAL_IDLE, ELECTRICAL_RUN, ELECTRICAL_DONE, ELECTRICAL_ABORTED };
enum { ELECTRICAL_STOP = 1, ELECTRICAL_CURRENT, ELECTRICAL_SAMPLE, ELECTRICAL_TIMEOUT, ELECTRICAL_BOARD };
static struct {
    motor_electrical_status_t status;
    uint32_t start_tick, last_cycle;
    uint16_t tick;
    uint8_t point;
    float mean_phase_peak_a;
} electrical;

/* Frequency bins have an integer number of samples at both ADC rates. */
static const uint16_t ELECTRICAL_PERIODS[MOTOR_ELECTRICAL_POINTS] =
    {BOARD_CONTROL_HZ/1000U, BOARD_CONTROL_HZ/200U, BOARD_CONTROL_HZ/25U};
static const float ELECTRICAL_AMPLITUDES[] = {0.08f, 0.30f, 0.0f};

static bool electrical_running(void)
{ return electrical.status.state == ELECTRICAL_RUN; }

static void electrical_finish(uint8_t reason)
{
    foc_motor_t *m = &g_motors[electrical.status.motor];
    TIM_TypeDef *timer = pwm_timers[electrical.status.motor];
    timer->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
    m->output_enabled = false;
    m->state = FOC_STOPPED;
    m->telemetry.duty_a = m->telemetry.duty_b = m->telemetry.duty_c = 0.0f;
    motor_pwm_feedback_reset(&pwm_feedback[electrical.status.motor]);
    electrical.status.reason = reason;
    electrical.status.state = reason ? ELECTRICAL_ABORTED : ELECTRICAL_DONE;
}

/* Caller holds board lock. Only receipt publication changes on expiry. */
static bool feedback_busy(void)
{
    if (feedback_transaction.active && HAL_GetTick()-feedback_transaction.last_request_tick>=5000U) {
        feedback_transaction.active=false;
        feedback_transaction.receipt.state=MOTOR_FB_TXN_EXPIRED;
        feedback_transaction.receipt.reason=MOTOR_FB_REASON_EXPIRED;
    }
    return feedback_transaction.active;
}

static bool job_busy(void)
{
    return active_job.state == MOTOR_JOB_RUNNING ||
           active_job.state == MOTOR_JOB_CANCELLING;
}

/* Caller holds the board lock. A queued START is just as exclusive as a
 * running axis; global parameters and profiles always inspect every axis. */
static bool configuration_hardware_idle(void)
{
    uint32_t i;
    if (!board_ready || board_fault || maintenance || job_busy() || gain_pending || electrical_running() ||
        ident.state == MOTOR_IDENT_RUNNING) return false;
    for (i = 0U; i < BOARD_MOTOR_COUNT; ++i)
        if (g_motors[i].state != FOC_STOPPED || g_motors[i].output_enabled ||
            g_motors[i].faults != 0U || mailboxes[i].command_pending ||
            (pwm_timers[i]->BDTR & (TIM_BDTR_MOE|TIM_BDTR_AOE)) != 0U) return false;
    return true;
}

static bool configuration_idle(void)
{ return !feedback_busy() && configuration_hardware_idle(); }

/* A second axis may start after its peer has finished sensorless handover.
 * Shared configuration and calibration still require stopped, quiet axes. */
static bool sensorless_start_ready(uint8_t motor)
{
    uint32_t axis;
    uint32_t now = HAL_GetTick();
    if (!board_ready || board_fault || maintenance || job_busy() || gain_pending || electrical_running() ||
        ident.state == MOTOR_IDENT_RUNNING || feedback_busy() || !bus_ready ||
        now - last_adc_tick > 2U || now - last_bus_tick > 2U) return false;
    for (axis = 0U; axis < BOARD_MOTOR_COUNT; ++axis) {
        const foc_motor_t *m = &g_motors[axis];
        uint32_t enables = pwm_timers[axis]->BDTR & (TIM_BDTR_MOE | TIM_BDTR_AOE);
        if (m->faults || mailboxes[axis].command_pending) return false;
        if (m->state == FOC_STOPPED && !m->output_enabled && !enables) continue;
        if (axis == motor || !g_motors[motor].current_calibrated ||
            m->state != FOC_RUNNING || !m->output_enabled || !(enables & TIM_BDTR_MOE) ||
            !m->sensorless_active || m->sensorless.phase != FOC_SENSORLESS_CLOSED ||
            !m->observer.output.valid || pwm_voltage_state[axis] != MOTOR_PWM_VALID) return false;
    }
    return true;
}

static bool board_finite(float value)
{
    return value == value && value <= FLT_MAX && value >= -FLT_MAX;
}

static bool ident_bus_valid(float bus)
{
    return board_finite(bus) && bus > 0.0f &&
        bus >= g_motors[0].config.bus_min_v &&
        bus <= g_motors[0].config.bus_max_v;
}

static uint32_t lock(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return mask;
}

static void unlock(uint32_t mask)
{
    __DMB();
    __set_PRIMASK(mask);
}

static bool bridge_active(void)
{
    uint32_t i;
    for (i = 0U; i < BOARD_MOTOR_COUNT; ++i)
        if (g_motors[i].output_enabled ||
            (pwm_timers[i]->BDTR & (TIM_BDTR_MOE | TIM_BDTR_AOE))) return true;
    return false;
}

static void runtime_gains_cancel(uint8_t reason)
{
    uint32_t mask=lock();
    if(gain_pending) {
        motor_runtime_gains_status_t *r=&gain_receipts[gain_motor][gain_loop];
        r->request_state=MOTOR_GAIN_CANCELLED;r->reason=reason;
        gain_pending=false;
    }
    unlock(mask);
}

void motor_board_emergency_stop(void)
{
    uint32_t i;
    bool already_latched = board_fault;
    /* Shared gate shutdown takes precedence over any pending motor command. */
    board_fault = true;
    TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
#if BOARD_MOTOR_COUNT == 2U
    TIM8->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
#endif
    HAL_GPIO_WritePin(DRV8301_EN_GATE_GPIO_Port, DRV8301_EN_GATE_Pin,
                      GPIO_PIN_RESET);
    if (already_latched) return;
    if (electrical_running()) electrical_finish(ELECTRICAL_BOARD);
    runtime_gains_cancel(MOTOR_REASON_DRIVER);
    for(i=0U;i<BOARD_MOTOR_COUNT;++i) {
        /* ADC may have stopped: invalidate runtime intent at the gate trip,
         * before the core can consume the board fault on a later sample. */
        g_motors[i].current_impedance_target_valid=false;
        g_motors[i].current_impedance_integral_rad_s=0.0f;
        memset(&g_motors[i].current_impedance_target,0,sizeof(g_motors[i].current_impedance_target));
        g_motors[i].impedance_target_valid=false;
        memset(&g_motors[i].impedance_target,0,sizeof(g_motors[i].impedance_target));
        motor_pwm_feedback_reset(&pwm_feedback[i]);
        pwm_voltage_state[i]=MOTOR_PWM_INVALID;
    }
}

static float bound_duty(float value)
{
    if (value < 0.15f) return 0.15f;
    if (value > 0.85f) return 0.85f;
    return value;
}

static void record_pwm_deadline(uint32_t stage, uint32_t axis, uint32_t before,
                                uint32_t direction, const TIM_TypeDef *timer)
{
    if (g_board_fault_reason) return;
    g_board_deadline_trace[0] = stage;
    g_board_deadline_trace[1] = axis;
    g_board_deadline_trace[2] = pwm_sample_window[axis].counter;
    g_board_deadline_trace[3] = before;
    g_board_deadline_trace[4] = timer->CNT;
    g_board_deadline_trace[5] = DWT->CYCCNT-pwm_sample_window[axis].cycle;
    g_board_deadline_trace[6] = (pwm_sample_window[axis].down ? 1U : 0U) |
        ((direction&TIM_CR1_DIR) ? 2U : 0U) | ((timer->CR1&TIM_CR1_DIR) ? 4U : 0U);
}

static void write_pwm(void *context, float a, float b, float c)
{
    TIM_TypeDef *timer = (TIM_TypeDef *)context;
    uint32_t started_cycle=DWT->CYCCNT;
    uint32_t axis, before=timer->CNT, direction=timer->CR1;
    uint16_t ccr[3];
    bool observe=false;
    bool energized_write = !(a==0.0f && b==0.0f && c==0.0f);
    ccr[0]=(uint16_t)(bound_duty(a)*BOARD_PWM_PERIOD_TICKS);
    ccr[1]=(uint16_t)(bound_duty(b)*BOARD_PWM_PERIOD_TICKS);
    ccr[2]=(uint16_t)(bound_duty(c)*BOARD_PWM_PERIOD_TICKS);
    for(axis=0U;axis<BOARD_MOTOR_COUNT;++axis) if(pwm_timers[axis]==timer) break;
    if(axis<BOARD_MOTOR_COUNT)
        observe=(electrical_running() && electrical.status.motor == axis) ||
            (g_motors[axis].config.feedback.source!=FOC_FEEDBACK_ENCODER &&
            energized_write &&
            (g_motors[axis].state==FOC_RUNNING || g_motors[axis].state==FOC_ALIGNING) &&
            !(job_busy() && active_job.kind==MOTOR_JOB_TUNE));
    /* All three preload writes must finish in this descending half-cycle,
     * ahead of the bottom update, including command-bearing ISR iterations. */
    if(energized_write && (axis>=BOARD_MOTOR_COUNT || !pwm_sample_window[axis].active ||
        !motor_pwm_feedback_write_window(BOARD_PWM_PERIOD_TICKS,pwm_sample_window[axis].counter,before,
        pwm_sample_window[axis].down,(direction&TIM_CR1_DIR)!=0U,336U,
        started_cycle-pwm_sample_window[axis].cycle))) {
        if(axis<BOARD_MOTOR_COUNT) record_pwm_deadline(1U,axis,before,direction,timer);
        board_fault_set(BOARD_FAULT_BIT_DEADLINE); return;
    }
    timer->CCR1=ccr[0]; timer->CCR2=ccr[1]; timer->CCR3=ccr[2];
    if(energized_write && (!motor_pwm_feedback_write_window(BOARD_PWM_PERIOD_TICKS,before,timer->CNT,
        (direction&TIM_CR1_DIR)!=0U,(timer->CR1&TIM_CR1_DIR)!=0U,336U,DWT->CYCCNT-started_cycle) ||
        !motor_pwm_feedback_write_window(BOARD_PWM_PERIOD_TICKS,pwm_sample_window[axis].counter,timer->CNT,
        pwm_sample_window[axis].down,(timer->CR1&TIM_CR1_DIR)!=0U,336U,
        DWT->CYCCNT-pwm_sample_window[axis].cycle))) {
        record_pwm_deadline(2U,axis,before,direction,timer);
        board_fault_set(BOARD_FAULT_BIT_DEADLINE);
        return;
    }
    if(energized_write) {
        uint32_t remaining=timer->CNT;
        if(pwm_sample_window[axis].counter<g_axis_timing[axis].min_sample_ticks)
            g_axis_timing[axis].min_sample_ticks=pwm_sample_window[axis].counter;
        if(remaining<g_axis_timing[axis].min_write_ticks)
            g_axis_timing[axis].min_write_ticks=remaining;
    }
    if(observe && !motor_pwm_feedback_commit(&pwm_feedback[axis],ccr,BOARD_PWM_PERIOD_TICKS,
        a<0.15f || a>0.85f || b<0.15f || b>0.85f || c<0.15f || c>0.85f)) {
        board_fault_set(BOARD_FAULT_BIT_SAMPLE);
    }
}

/* First-quadrant sine table, sin(k*pi/128) for k=0..64. Linear interpolation
 * keeps the FOC step inside its IRQ budget: libm sinf/cosf cost more than the
 * rest of the transform chain together on this 168 MHz core. */
static const float board_sin_table[65] = {
    0.00000000f, 0.02454123f, 0.04906767f, 0.07356456f,
    0.09801714f, 0.12241068f, 0.14673047f, 0.17096189f,
    0.19509032f, 0.21910124f, 0.24298018f, 0.26671276f,
    0.29028468f, 0.31368174f, 0.33688985f, 0.35989504f,
    0.38268343f, 0.40524131f, 0.42755509f, 0.44961133f,
    0.47139674f, 0.49289819f, 0.51410274f, 0.53499762f,
    0.55557023f, 0.57580819f, 0.59569930f, 0.61523159f,
    0.63439328f, 0.65317284f, 0.67155895f, 0.68954054f,
    0.70710678f, 0.72424708f, 0.74095113f, 0.75720885f,
    0.77301045f, 0.78834643f, 0.80320753f, 0.81758481f,
    0.83146961f, 0.84485357f, 0.85772861f, 0.87008699f,
    0.88192126f, 0.89322430f, 0.90398929f, 0.91420976f,
    0.92387953f, 0.93299280f, 0.94154407f, 0.94952818f,
    0.95694034f, 0.96377607f, 0.97003125f, 0.97570213f,
    0.98078528f, 0.98527764f, 0.98917651f, 0.99247953f,
    0.99518473f, 0.99729046f, 0.99879546f, 0.99969882f,
    1.00000000f
};

/* sin(pi/2 * x) for x in [0, 1] with linear interpolation. */
static float board_sin_quadrant(float x)
{
    float scaled = x * 64.0f;
    uint32_t index = (uint32_t)scaled;
    float frac;

    if (index >= 64U)
    {
        return board_sin_table[64];
    }
    frac = scaled - (float)index;
    return board_sin_table[index] +
           (board_sin_table[index + 1U] - board_sin_table[index]) * frac;
}

/* Fast sin/cos pair used by the current-loop ISR (~40 cycles instead of
 * four libm calls). Angle is reduced modulo 2*pi by float scaling. */
static void board_sincos(float angle_rad, float *sine, float *cosine)
{
    const float one_over_two_pi = 0.15915494309189535f;
    float turns = angle_rad * one_over_two_pi;
    int32_t whole = (int32_t)turns;
    float frac = turns - (float)whole;
    float quadrant_f;
    uint32_t quadrant;
    float local;
    float s;
    float c;

    if (frac < 0.0f)
    {
        frac += 1.0f;
    }
    quadrant_f = frac * 4.0f;
    quadrant = (uint32_t)quadrant_f;
    local = quadrant_f - (float)quadrant;
    if ((quadrant & 1U) == 0U)
    {
        s = local;
        c = 1.0f - local;
    }
    else
    {
        s = 1.0f - local;
        c = local;
    }
    s = board_sin_quadrant(s);
    c = board_sin_quadrant(c);
    switch (quadrant)
    {
        case 0U:  *sine = s;  *cosine = c;  break;
        case 1U:  *sine = s;  *cosine = -c; break;
        case 2U:  *sine = -s; *cosine = -c; break;
        default:  *sine = -s; *cosine = c;  break;
    }
}

static bool enable_pwm(void *context, bool enabled)
{
    TIM_TypeDef *timer = (TIM_TypeDef *)context;
    if (!enabled) {
        uint32_t i;
        timer->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
        for(i=0U;i<BOARD_MOTOR_COUNT;++i) if(pwm_timers[i]==timer) {
            motor_pwm_feedback_reset(&pwm_feedback[i]);
            pwm_voltage_state[i]=MOTOR_PWM_WARMUP;
        }
        return true;
    }
    if (!board_ready || board_fault || !bus_ready) return false;
#if BOARD_NFAULT_MONITOR
    if (HAL_GPIO_ReadPin(DRV8301_NFAULT_GPIO_Port, DRV8301_NFAULT_Pin)
            == GPIO_PIN_RESET) return false;
#endif
    /* Enable at the next update, together with the new CCR preload values. */
    timer->BDTR |= TIM_BDTR_AOE;
    return true;
}

uint8_t motor_board_electrical_start(uint32_t boot, uint32_t revision, uint32_t request,
    uint8_t motor, uint8_t level, motor_electrical_status_t *status)
{
    uint32_t mask = lock();
    uint32_t now = HAL_GetTick();
    uint8_t code = MOTOR_JOB_OK;
    if (!boot || boot != board_boot_nonce) code = MOTOR_JOB_SESSION;
    else if (motor >= BOARD_MOTOR_COUNT) code = MOTOR_JOB_BAD_MOTOR;
    else if (!status || !request || level >= sizeof(ELECTRICAL_AMPLITUDES)/sizeof(ELECTRICAL_AMPLITUDES[0]) ||
             request < electrical.status.request) code = MOTOR_JOB_BAD_VALUE;
    else if (request == electrical.status.request) {
        if (motor != electrical.status.motor || level != electrical.status.level) code = MOTOR_JOB_BAD_VALUE;
    } else if (revision != config_revision) code = MOTOR_JOB_REVISION;
    else if (!configuration_idle() || !bus_ready || now-last_adc_tick > 2U ||
             now-last_bus_tick > 2U || !g_current_isr_max_cycles || !g_motors[motor].current_calibrated)
        code = MOTOR_JOB_BUSY;
    else {
        unsigned point;
        memset(&electrical, 0, sizeof(electrical));
        electrical.status.boot = boot;
        electrical.status.request = request;
        electrical.status.motor = motor;
        electrical.status.state = ELECTRICAL_RUN;
        electrical.status.level = level;
        electrical.start_tick = now;
        electrical.last_cycle = DWT->CYCCNT;
        motor_pwm_feedback_reset(&pwm_feedback[motor]);
        for (point=0U; point<MOTOR_ELECTRICAL_POINTS; ++point)
            electrical.status.points[point].hz = (uint16_t)(BOARD_CONTROL_HZ/ELECTRICAL_PERIODS[point]);
        g_motors[motor].state = FOC_ALIGNING;
    }
    if (code == MOTOR_JOB_OK) *status = electrical.status;
    unlock(mask);
    return code;
}

uint8_t motor_board_electrical_status(uint32_t boot, motor_electrical_status_t *status)
{
    uint32_t mask = lock();
    uint8_t code = MOTOR_JOB_OK;
    if (!status) code = MOTOR_JOB_BAD_VALUE;
    else if (!boot || boot != board_boot_nonce) code = MOTOR_JOB_SESSION;
    else { *status = electrical.status; status->boot = boot; }
    unlock(mask);
    return code;
}

static void electrical_step(void)
{
    uint8_t axis = electrical.status.motor;
    foc_motor_t *m = &g_motors[axis];
    TIM_TypeDef *timer = pwm_timers[axis];
    motor_electrical_point_t *point = &electrical.status.points[electrical.point];
    uint16_t period = ELECTRICAL_PERIODS[electrical.point];
    uint32_t cycle = pwm_sample_window[axis].cycle;
    float bus = (float)regular_adc[BOARD_BUS_ADC_INDEX] * (BOARD_ADC_REFERENCE_V * BOARD_BUS_DIVIDER / 4095.0f);
    float direct_limit = fminf(1.35f, m->config.overcurrent_a);
    float phase_limit = fminf(2.0f, m->config.overcurrent_a);
    float b = ((float)current_adc[axis][0] - m->offset_b) * m->config.current_amp_per_count;
    float c = ((float)current_adc[axis][1] - m->offset_c) * m->config.current_amp_per_count;
    float a = -(b+c);
    float peak = fmaxf(fabsf(a), fmaxf(fabsf(b), fabsf(c)));
    float sine, cosine, duty;
    uint8_t applied;

    if (HAL_GetTick()-electrical.start_tick >= 1500U) { electrical_finish(ELECTRICAL_TIMEOUT); return; }
    if (board_fault || !bus_ready || !board_finite(bus) || bus < 10.0f || bus > 14.5f ||
        bus < m->config.bus_min_v || bus > m->config.bus_max_v) {
        electrical_finish(ELECTRICAL_BOARD); return;
    }
    if (cycle == electrical.last_cycle || current_adc[axis][0] == 0U || current_adc[axis][1] == 0U ||
        current_adc[axis][0] >= m->config.adc_max_count || current_adc[axis][1] >= m->config.adc_max_count) {
        electrical_finish(ELECTRICAL_SAMPLE); return;
    }
    electrical.last_cycle = cycle;
    if (peak > point->phase_peak_a) {
        point->phase_peak_a = peak;
        point->peak_tick = electrical.tick;
        point->peak_b_a = b;
        point->peak_c_a = c;
    }
    electrical.mean_phase_peak_a += (100.0f * BOARD_CURRENT_PERIOD_S) * (peak-electrical.mean_phase_peak_a);
    if (!board_finite(peak) || fabsf(b) > direct_limit || fabsf(c) > direct_limit ||
        peak > phase_limit || electrical.mean_phase_peak_a > fminf(0.85f, m->config.current_limit_a)) {
        electrical_finish(ELECTRICAL_CURRENT); return;
    }

    applied = motor_pwm_feedback_sample(&pwm_feedback[axis], (timer->BDTR & TIM_BDTR_MOE)!=0U,
        bus, g_current_sample_count, cycle, BOARD_PWM_PERIOD_TICKS, &pwm_voltage[axis]);
    if (m->output_enabled && applied == MOTOR_PWM_INVALID) { electrical_finish(ELECTRICAL_SAMPLE); return; }
    board_sincos(FOC_TWO_PI * (float)(electrical.tick % period) / (float)period, &sine, &cosine);
    if (electrical.tick >= 4U*period) {
        if (applied != MOTOR_PWM_VALID) { electrical_finish(ELECTRICAL_SAMPLE); return; }
        ++point->samples;
        point->voltage_cos += pwm_voltage[axis].alpha_v * cosine;
        point->voltage_sin += pwm_voltage[axis].alpha_v * sine;
        point->current_cos += a * cosine;
        point->current_sin += a * sine;
    }
    duty = ELECTRICAL_AMPLITUDES[electrical.status.level] * sine / bus;
    write_pwm(timer, 0.5f+duty, 0.5f-duty*0.5f, 0.5f-duty*0.5f);
    if (board_fault) return;
    if (!m->output_enabled) {
        if (!enable_pwm(timer, true)) { electrical_finish(ELECTRICAL_BOARD); return; }
        m->output_enabled = true;
    }
    if (++electrical.tick == 24U*period) {
        electrical.tick = 0U;
        if (++electrical.point == MOTOR_ELECTRICAL_POINTS) electrical_finish(0U);
    }
}

static void prepare_pwm(TIM_TypeDef *timer)
{
    timer->CR1 &= ~TIM_CR1_CEN;
    timer->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
    timer->CCR1 = BOARD_PWM_PERIOD_TICKS / 2U;
    timer->CCR2 = BOARD_PWM_PERIOD_TICKS / 2U;
    timer->CCR3 = BOARD_PWM_PERIOD_TICKS / 2U;
    timer->EGR = TIM_EGR_UG;
    timer->CNT = 0U;
    timer->SR = 0U;
    timer->CCER |= TIM_CCER_CC1E | TIM_CCER_CC1NE |
                   TIM_CCER_CC2E | TIM_CCER_CC2NE |
                   TIM_CCER_CC3E | TIM_CCER_CC3NE;
}

static void board_default_config(uint32_t axis, foc_config_t *config)
{
    foc_default_config(config);
    config->current_period_s = BOARD_CURRENT_PERIOD_S;
    config->pole_pairs = axis == 0U ? BOARD_M0_POLE_PAIRS : BOARD_M1_POLE_PAIRS;
    config->encoder_direction = axis == 0U ? BOARD_M0_ENCODER_DIRECTION : BOARD_M1_ENCODER_DIRECTION;
    config->torque_constant_nm_per_a = axis == 0U ? BOARD_M0_TORQUE_CONSTANT : BOARD_M1_TORQUE_CONSTANT;
    config->current_amp_per_count = BOARD_ADC_REFERENCE_V / (4095.0f * BOARD_SHUNT_OHM * BOARD_CURRENT_GAIN);
    config->bus_min_v = BOARD_BUS_MIN_V; config->bus_max_v = BOARD_BUS_MAX_V;
    config->current_limit_a = BOARD_CURRENT_LIMIT_A; config->overcurrent_a = BOARD_OVERCURRENT_A;
    config->modulation_limit = BOARD_MODULATION_LIMIT;
    config->speed_divider = BOARD_CONTROL_HZ/1000U;
    config->encoder_timeout_ticks = BOARD_CONTROL_HZ/200U;
    config->calibration_samples = BOARD_CONTROL_HZ/2U;
    config->alignment_ticks = BOARD_CONTROL_HZ/2U; config->alignment_current_a = 0.5f;
    config->alignment_voltage_v = 1.0f;
#if BOARD_MOTOR_COUNT == 2U
    /* 2026-11-30: short, unloaded, individual-axis bench settings only. */
    config->speed_loop.kp = 0.20f;
    config->speed_loop.ki = 0.12f;
    config->position_loop.kp = 20.0f;
    config->position_loop.ki = 0.0f;
    config->speed_limit_rad_s = 20.0f;
#endif
}

bool motor_board_init(void)
{
    uint32_t i;
    foc_config_t config;
    foc_port_t port;
    board_ready = false;
    adc_ready_mask = adc_desync_streak = 0U;
    adc_cycle_valid = false;
    memset(service_seen, 0, sizeof(service_seen));
    memset(encoder_service, 0, sizeof(encoder_service));
    memset(&electrical, 0, sizeof(electrical));
    memset(&feedback_transaction,0,sizeof(feedback_transaction));
    memset(impedance_receipts,0,sizeof(impedance_receipts));
    memset(current_impedance_receipts,0,sizeof(current_impedance_receipts));
    memset(gain_receipts,0,sizeof(gain_receipts));gain_pending=false;
    if(!motor_pwm_feedback_aperture_ok(BOARD_PWM_PERIOD_TICKS,BOARD_PWM_TRIGGER_TICKS,
        (uint16_t)(0.85f*BOARD_PWM_PERIOD_TICKS),8U,15U,12U,3U,2U)) return false;
    board_fault = false;
    g_board_fault_reason = g_board_first_fault_reason = g_board_first_fault_sample = 0U;
    bus_ready = false;
    prepare_pwm(TIM1);
#if BOARD_MOTOR_COUNT == 2U
    prepare_pwm(TIM8);
#endif
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    for (i = 0U; i < BOARD_MOTOR_COUNT; ++i) {
        g_axis_timing[i].max_cycles=g_axis_timing[i].max_steady_cycles=0U;
        g_axis_timing[i].min_sample_ticks=g_axis_timing[i].min_write_ticks=UINT32_MAX;
        g_axis_first_fault[i].faults=0U;
        board_default_config(i, &config);
        memset(&port, 0, sizeof(port));
        port.context = pwm_timers[i];
        port.set_pwm = write_pwm;
        port.set_enabled = enable_pwm;
        port.sincos = board_sincos;
        if (!foc_init(&g_motors[i], &config, &port)) return false;
    }
    /* No sampling or output has started yet. Loading never restores a target
     * or current offset, and invalid records retain these compiled defaults. */
    config_boot_load();
    board_boot_nonce = motor_flash_boot_id();
    if (!motor_encoder_init(&encoders[0], &hspi3, BOARD_ENCODER_0_CS_PORT, BOARD_ENCODER_0_CS_PIN) ||
        !motor_driver_init(&drivers[0], &hspi3, DRV8301_CS_GPIO_Port, DRV8301_CS_Pin)) return false;
#if BOARD_MOTOR_COUNT > 1
    if (!motor_encoder_init(&encoders[1], &hspi3, BOARD_ENCODER_1_CS_PORT, BOARD_ENCODER_1_CS_PIN) ||
        !motor_driver_init(&drivers[1], &hspi3, DRV8301_2_CS_GPIO_Port, DRV8301_2_CS_Pin)) return false;
#endif

    /* Both bridges remain disabled by MOE while the shared gate is powered. */
    HAL_GPIO_WritePin(DRV8301_EN_GATE_GPIO_Port, DRV8301_EN_GATE_Pin, GPIO_PIN_SET);
    HAL_Delay(20U);
    if (!motor_driver_configure(&drivers[0])) {
        board_fault_set(BOARD_FAULT_BIT_INIT | BOARD_FAULT_BIT_DRIVER);
        return false;
    }
#if BOARD_MOTOR_COUNT > 1
    if (!motor_driver_configure(&drivers[1])) {
        board_fault_set(BOARD_FAULT_BIT_INIT | BOARD_FAULT_BIT_DRIVER);
        return false;
    }
#endif
    if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)regular_adc, BOARD_REGULAR_ADC_COUNT) != HAL_OK) {
        board_fault_set(BOARD_FAULT_BIT_INIT | BOARD_FAULT_BIT_ADC);
        return false;
    }
    __HAL_DMA_DISABLE_IT(hadc2.DMA_Handle, DMA_IT_HT);
    /* Start the carrier with outputs disabled. On v3.6, TIM1 starts TIM8. */
    TIM1->CR1 |= TIM_CR1_CEN;
#if BOARD_MOTOR_COUNT == 2U
    for (i = 0U; i < 1000U && (TIM8->CR1 & TIM_CR1_CEN) == 0U; ++i) __NOP();
    if ((TIM8->CR1 & TIM_CR1_CEN) == 0U) {
        board_fault_set(BOARD_FAULT_BIT_INIT);
        return false;
    }
    /* TIM8 now free-runs at the same clock and period. */
    TIM8->SMCR &= ~TIM_SMCR_SMS;
#endif
    /* Keep TRGO quiet until both current ADCs are armed. */
    MODIFY_REG(TIM1->CR2, TIM_CR2_MMS, TIM_TRGO_RESET);
    if (HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK ||
        HAL_ADCEx_InjectedStart_IT(&hadc3) != HAL_OK) {
        board_fault_set(BOARD_FAULT_BIT_INIT | BOARD_FAULT_BIT_ADC);
        return false;
    }
    last_adc_tick = HAL_GetTick();
    last_bus_tick = last_adc_tick;
    board_ready = true;
    MODIFY_REG(TIM1->CR2, TIM_CR2_MMS, TIM_TRGO_OC4REF);
    return true;
}

bool motor_board_command(uint8_t motor, motor_command_t command, float value)
{
    uint32_t mask;
    if (motor >= BOARD_MOTOR_COUNT || command > MOTOR_COMMAND_POSITION ||
        value != value || value > 1.0e6f || value < -1.0e6f) return false;
    mask = lock();
    if (electrical_running()) {
        if (command == MOTOR_COMMAND_STOP) {
            electrical_finish(ELECTRICAL_STOP);
            ++mailboxes[motor].command_count;
            mailboxes[motor].command_ok = true;
        }
        unlock(mask);
        return command == MOTOR_COMMAND_STOP;
    }
    if(command==MOTOR_COMMAND_STOP) runtime_gains_cancel(MOTOR_REASON_CANCEL);
    if(command==MOTOR_COMMAND_STOP && feedback_busy()) {
        feedback_transaction.active=false;
        feedback_transaction.receipt.state=MOTOR_FB_TXN_ABORTED;
        feedback_transaction.receipt.reason=MOTOR_FB_REASON_STOP;
    }
    if (command == MOTOR_COMMAND_STOP && job_busy()) {
        job_abort(MOTOR_REASON_CANCEL);
        ++mailboxes[motor].command_count;
        mailboxes[motor].command_ok = true;
        unlock(mask);
        return true;
    }
    if (!board_ready || board_fault || maintenance || job_busy() || feedback_busy() || gain_pending || ident.state == MOTOR_IDENT_RUNNING ||
        (mailboxes[motor].command_pending && command!=MOTOR_COMMAND_STOP)) {
        unlock(mask);
        return false;
    }
    if(g_motors[motor].config.feedback.source==FOC_FEEDBACK_SENSORLESS &&
        (command==MOTOR_COMMAND_START || command==MOTOR_COMMAND_ALIGN ||
         command==MOTOR_COMMAND_TORQUE || command==MOTOR_COMMAND_POSITION)) {
        unlock(mask);return false;
    }
    /* STOP replaces a queued target/START before the next ADC control step. */
    mailboxes[motor].command = command;
    mailboxes[motor].value = value;
    mailboxes[motor].command_pending = true;
    unlock(mask);
    return true;
}

static bool execute_command(foc_motor_t *motor, motor_command_t command, float value)
{
    switch (command) {
    case MOTOR_COMMAND_STOP: foc_stop(motor); return true;
    case MOTOR_COMMAND_CALIBRATE: return foc_calibrate_current(motor);
    case MOTOR_COMMAND_ALIGN: return foc_align(motor);
    case MOTOR_COMMAND_START: return foc_start(motor);
    case MOTOR_COMMAND_CLEAR: return foc_clear_fault(motor);
    case MOTOR_COMMAND_CURRENT: return foc_set_current(motor, value);
    case MOTOR_COMMAND_TORQUE: return foc_set_torque(motor, value);
    case MOTOR_COMMAND_SPEED: return foc_set_speed(motor, value);
    case MOTOR_COMMAND_POSITION: return foc_set_position(motor, value);
    default: return false;
    }
}

bool motor_board_status(uint8_t motor, motor_status_t *status)
{
    uint32_t mask;
    if (motor >= BOARD_MOTOR_COUNT || status == NULL) return false;
    mask = lock();
    status->state = g_motors[motor].state;
    status->mode = g_motors[motor].mode;
    status->faults = g_motors[motor].faults;
    status->calibrated = g_motors[motor].current_calibrated;
    status->aligned = g_motors[motor].aligned;
    status->last_command_ok = mailboxes[motor].command_ok;
    status->command_count = mailboxes[motor].command_count;
    status->telemetry = g_motors[motor].telemetry;
    if (board_fault) {
        /* A stalled ADC must not leave the public snapshot reporting RUNNING. */
        status->state = FOC_FAULTED;
        status->faults |= FOC_FAULT_DRIVER;
        status->aligned = false;
        status->telemetry.duty_a = 0.0f;
        status->telemetry.duty_b = 0.0f;
        status->telemetry.duty_c = 0.0f;
    }
    unlock(mask);
    return true;
}

/* Compatibility action: identification only, using the same protected
 * signed-angle engine as the complete autotune job. */
bool motor_board_identify_start(void) { return legacy_ident_start(); }
uint8_t motor_board_identify_state(float *pole_pairs)
{
    if (pole_pairs != NULL) *pole_pairs = ident.result_pp;
    return ident.state;
}
uint8_t motor_board_identify_reason(void) { return ident.reason; }
float motor_board_identify_offset(void) { return ident.result_offset; }

bool motor_board_set_electrical_offset(uint8_t motor, float offset_rad)
{
    float value;
    if (motor >= BOARD_MOTOR_COUNT || !board_finite(offset_rad)) return false;
    value = fmodf(offset_rad, FOC_TWO_PI);
    if (value < 0.0f) value += FOC_TWO_PI;
    return motor_board_set_parameter(motor, 0x012AU, value);
}
void motor_board_get_current_debug(uint8_t motor, uint16_t *raw_b, uint16_t *raw_c,
                                   float *offset_b, float *offset_c)
{
    if (motor >= BOARD_MOTOR_COUNT) motor = 0U;
    if (raw_b != NULL) *raw_b = current_adc[motor][0];
    if (raw_c != NULL) *raw_c = current_adc[motor][1];
    if (offset_b != NULL) *offset_b = g_motors[motor].offset_b;
    if (offset_c != NULL) *offset_c = g_motors[motor].offset_c;
}

bool motor_board_get_diag(uint8_t motor, motor_diag_t *diag)
{
    uint32_t mask;
    uint8_t ident_state;
    float ident_pp;

    if (motor >= BOARD_MOTOR_COUNT || diag == NULL) return false;
    mask = lock();
    ident_state = motor_board_identify_state(&ident_pp);
    diag->board_fault = g_board_fault_reason;
    diag->isr_max_cycles = g_current_isr_max_cycles;
    diag->isr_max_steady = g_isr_max_cycles_steady;
    diag->sample_count = g_current_sample_count;
    diag->driver_status1 = g_driver_fault_status1;
    diag->driver_status2 = g_driver_fault_status2;
    diag->ident_state = ident_state;
    diag->ident_reason = motor_board_identify_reason();
    diag->ident_pole_pairs = ident_pp;
    diag->ident_offset_rad = motor_board_identify_offset();
    diag->electrical_offset_rad = g_motors[motor].electrical_offset_rad;
    diag->offset_b = g_motors[motor].offset_b;
    diag->offset_c = g_motors[motor].offset_c;
    diag->raw_b = current_adc[motor][0];
    diag->raw_c = current_adc[motor][1];
    unlock(mask);
    return true;
}

/* ==== 参数访问层：数据表 + 通用读写 =========================================
 * 全部 50 个协议参数用两张数据表描述，get/set 走同一份通用代码：
 *   - LOOP_PARAMS   27 项环路参数（电流/速度/位置环 × Kp/Ki/Kd/算法/LADRC/SMC），
 *                   落在 foc_config_t 的三份 foc_ctrl_cfg_t 实例上；
 *   - DIRECT_PARAMS 23 项其余参数，落在配置 / 电机状态 / 采样数组 / 板级共享变量上。
 * 协议 ID 与 motor_protocol.h、上位机 protocol_spec.PARAMS 一一对应，
 * 新增参数 = 在对应表加一行（读、写、范围、交叉约束自动生效）。 */

/* ---- 环路参数表（数据）----
 * 环路下标: 0=电流环 1=速度环 2=位置环。 */
typedef struct {
    uint16_t id;        /* 协议参数 ID */
    uint8_t  loop;      /* 环路下标 */
    size_t   offset;    /* foc_ctrl_cfg_t 内的成员偏移 */
    bool     is_algo;   /* 算法选择（整数枚举 0/1/2），非浮点字段 */
    float    lo, hi;    /* 写入允许范围 */
} loop_param_t;

static const loop_param_t LOOP_PARAMS[] = {
    /* Kp / Ki：PID 比例、积分增益 */
    {0x0101U, 0U, offsetof(foc_ctrl_cfg_t, kp),   false, 0.0f,      1000.0f},
    {0x0102U, 0U, offsetof(foc_ctrl_cfg_t, ki),   false, 0.0f,      1000.0f},
    {0x0103U, 1U, offsetof(foc_ctrl_cfg_t, kp),   false, 0.0f,      1000.0f},
    {0x0104U, 1U, offsetof(foc_ctrl_cfg_t, ki),   false, 0.0f,      1000.0f},
    {0x0111U, 2U, offsetof(foc_ctrl_cfg_t, kp),   false, 0.0f,      1000.0f},
    {0x0112U, 2U, offsetof(foc_ctrl_cfg_t, ki),   false, 0.0f,      1000.0f},
    /* Kd：微分增益（基于测量，0=纯 PI） */
    {0x0113U, 0U, offsetof(foc_ctrl_cfg_t, kd),   false, 0.0f,   1000000.0f},
    {0x0114U, 1U, offsetof(foc_ctrl_cfg_t, kd),   false, 0.0f,   1000000.0f},
    {0x0115U, 2U, offsetof(foc_ctrl_cfg_t, kd),   false, 0.0f,   1000000.0f},
    /* 算法选择：0=PID 1=LADRC 2=SMC，仅停机可切换 */
    {0x0116U, 0U, offsetof(foc_ctrl_cfg_t, algo), true,  0.0f,         2.0f},
    {0x0117U, 1U, offsetof(foc_ctrl_cfg_t, algo), true,  0.0f,         2.0f},
    {0x0118U, 2U, offsetof(foc_ctrl_cfg_t, algo), true,  0.0f,         2.0f},
    /* LADRC：b0 被控增益估计、wc 闭环带宽、wo 观测器带宽。
     * wo 上限与 wc 相同：前向欧拉 LESO 在 wo*dt 接近 2 时发散
     * (dt=50µs 时 wo 超过 ~4e4 就有风险)。 */
    {0x0119U, 0U, offsetof(foc_ctrl_cfg_t, b0),   false, 0.0001f, 1000000.0f},
    {0x011AU, 1U, offsetof(foc_ctrl_cfg_t, b0),   false, 0.0001f, 1000000.0f},
    {0x011BU, 2U, offsetof(foc_ctrl_cfg_t, b0),   false, 0.0001f, 1000000.0f},
    {0x011CU, 0U, offsetof(foc_ctrl_cfg_t, wc),   false, 0.1f,    100000.0f},
    {0x011DU, 1U, offsetof(foc_ctrl_cfg_t, wc),   false, 0.1f,    100000.0f},
    {0x011EU, 2U, offsetof(foc_ctrl_cfg_t, wc),   false, 0.1f,    100000.0f},
    {0x011FU, 0U, offsetof(foc_ctrl_cfg_t, wo),   false, 0.1f,    100000.0f},
    {0x0120U, 1U, offsetof(foc_ctrl_cfg_t, wo),   false, 0.1f,    100000.0f},
    {0x0121U, 2U, offsetof(foc_ctrl_cfg_t, wo),   false, 0.1f,    100000.0f},
    /* SMC：k_switch 切换增益、phi 边界层半宽（消除抖振） */
    {0x0122U, 0U, offsetof(foc_ctrl_cfg_t, k_switch), false, 0.0f,   1000000.0f},
    {0x0123U, 1U, offsetof(foc_ctrl_cfg_t, k_switch), false, 0.0f,   1000000.0f},
    {0x0124U, 2U, offsetof(foc_ctrl_cfg_t, k_switch), false, 0.0f,   1000000.0f},
    {0x0125U, 0U, offsetof(foc_ctrl_cfg_t, phi),  false, 0.0001f, 1000000.0f},
    {0x0126U, 1U, offsetof(foc_ctrl_cfg_t, phi),  false, 0.0001f, 1000000.0f},
    {0x0127U, 2U, offsetof(foc_ctrl_cfg_t, phi),  false, 0.0001f, 1000000.0f},
};

#define LOOP_PARAMS_LEN (sizeof(LOOP_PARAMS) / sizeof(LOOP_PARAMS[0]))

static const loop_param_t *loop_param_find(uint16_t id)
{
    size_t i;
    for (i = 0U; i < LOOP_PARAMS_LEN; ++i)
        if (LOOP_PARAMS[i].id == id)
            return &LOOP_PARAMS[i];
    return NULL;
}

/* ---- 直接参数表（数据）----
 * source 说明字段落在哪个对象上:
 *   SRC_CFG_F   foc_config_t 内 float     SRC_CFG_U8  foc_config_t 内 uint8_t
 *   SRC_CFG_U16 foc_config_t 内 uint16_t  SRC_CFG_U32 foc_config_t 内 uint32_t
 *   SRC_CFG_I8  foc_config_t 内 int8_t    SRC_MTR_F   foc_motor_t 内 float
 *   SRC_ADC     current_adc[motor][idx] 的最新原始码（offset 即数组下标）
 *   SRC_BOARD_F 板级单例 float（如速度滤波系数，全轴共用）
 * flags: P_INT 整数 / P_NONZERO 禁 0 / P_MIN_EXCL 下限开区间 /
 *        P_MAX_EXCL 上限开区间 / P_RO 只读 / P_MARK_ALIGNED 写入后置已对齐
 * partner + relation: 与另一参数（均为本表 CFG_F 源）的交叉约束。 */
typedef enum {
    SRC_CFG_F = 0, SRC_CFG_U8, SRC_CFG_U16, SRC_CFG_U32, SRC_CFG_I8,
    SRC_MTR_F, SRC_ADC, SRC_BOARD_F
} param_source_t;

typedef enum {
    REL_NONE = 0, REL_LE, REL_GE, REL_LT, REL_GT
} param_relation_t;

#define P_INT          0x01U
#define P_NONZERO      0x02U
#define P_MIN_EXCL     0x04U
#define P_MAX_EXCL     0x08U
#define P_RO           0x10U
#define P_MARK_ALIGNED 0x20U

typedef struct {
    uint16_t         id;
    param_source_t   source;
    size_t           offset;     /* SRC_ADC 时为 current_adc 数组下标 */
    float            lo, hi;
    uint8_t          flags;
    uint16_t         partner;    /* 交叉约束对象 ID，0 无 */
    param_relation_t relation;
} direct_param_t;

static const direct_param_t DIRECT_PARAMS[] = {
    /* ---- 保护限制（含交叉约束）---- */
    {0x0105U, SRC_CFG_F,  offsetof(foc_config_t, current_limit_a),   0.0f,      100.0f, P_MIN_EXCL, 0x0106U, REL_LE},
    {0x0106U, SRC_CFG_F,  offsetof(foc_config_t, overcurrent_a),     0.0f,      100.0f, P_MIN_EXCL, 0x0105U, REL_GE},
    {0x0107U, SRC_CFG_F,  offsetof(foc_config_t, speed_limit_rad_s), 0.0f,     2000.0f, P_MIN_EXCL, 0U,      REL_NONE},
    {0x010DU, SRC_CFG_F,  offsetof(foc_config_t, modulation_limit),  0.05f,      0.85f, 0U,         0U,      REL_NONE},
    {0x010EU, SRC_CFG_F,  offsetof(foc_config_t, bus_min_v),         0.1f,       60.0f, 0U,         0x010FU, REL_LT},
    {0x010FU, SRC_CFG_F,  offsetof(foc_config_t, bus_max_v),         0.0f,       60.0f, P_MIN_EXCL, 0x010EU, REL_GT},
    /* ---- 电机参数 ---- */
    {0x0108U, SRC_CFG_F,  offsetof(foc_config_t, torque_constant_nm_per_a), 0.0f, 100.0f, 0U,       0U, REL_NONE},
    {0x0109U, SRC_CFG_U8, offsetof(foc_config_t, pole_pairs),        1.0f,      100.0f, P_INT,      0U, REL_NONE},
    {0x010AU, SRC_CFG_I8, offsetof(foc_config_t, encoder_direction), -1.0f,       1.0f, P_INT | P_NONZERO, 0U, REL_NONE},
    /* ---- 校准与采样 ---- */
    {0x010BU, SRC_CFG_F,  offsetof(foc_config_t, alignment_current_a), 0.0f,     20.0f, P_MIN_EXCL, 0U, REL_NONE},
    {0x010CU, SRC_CFG_F,  offsetof(foc_config_t, alignment_voltage_v), 0.0f,      5.0f, P_MIN_EXCL, 0U, REL_NONE},
    {0x0110U, SRC_CFG_F,  offsetof(foc_config_t, current_filter_alpha), 0.0f,     1.0f, P_MIN_EXCL, 0U, REL_NONE},
    {0x0128U, SRC_CFG_F,  offsetof(foc_config_t, current_amp_per_count), 0.0000001f, 1.0f, P_MIN_EXCL, 0U, REL_NONE},
    {0x0129U, SRC_CFG_U16, offsetof(foc_config_t, speed_divider),     1.0f,      200.0f, P_INT,      0U, REL_NONE},
    {0x012AU, SRC_MTR_F,  offsetof(foc_motor_t, electrical_offset_rad), 0.0f, 6.2831853f, P_MAX_EXCL | P_MARK_ALIGNED, 0U, REL_NONE},
    {0x012FU, SRC_CFG_U32, offsetof(foc_config_t, calibration_samples), 1000.0f, 65535.0f, P_INT,   0U, REL_NONE},
    {0x0130U, SRC_CFG_U32, offsetof(foc_config_t, alignment_ticks),   1000.0f, 100000.0f, P_INT,    0U, REL_NONE},
    /* ---- 实时诊断（只读）---- */
    {0x012BU, SRC_MTR_F, offsetof(foc_motor_t, offset_b), 0.0f, 4095.0f, P_RO, 0U, REL_NONE},
    {0x012CU, SRC_MTR_F, offsetof(foc_motor_t, offset_c), 0.0f, 4095.0f, P_RO, 0U, REL_NONE},
    {0x012DU, SRC_ADC,   0U,                            0.0f, 4095.0f, P_RO, 0U, REL_NONE},
    {0x012EU, SRC_ADC,   1U,                            0.0f, 4095.0f, P_RO, 0U, REL_NONE},
    /* 速度反馈一阶滤波系数：0<α≤1，默认 0.2；调小更平滑但相位滞后增大 */
    {0x0131U, SRC_BOARD_F, 0U,                          0.0f,     1.0f, P_MIN_EXCL, 0U, REL_NONE},
    {MOTOR_PARAM_CURRENT_IMPEDANCE_KI, SRC_CFG_F,
        offsetof(foc_config_t, current_impedance_ki_a_s_rad), 0.0f, 1000.0f, 0U, 0U, REL_NONE},
};

#define DIRECT_PARAMS_LEN (sizeof(DIRECT_PARAMS) / sizeof(DIRECT_PARAMS[0]))

static const direct_param_t *direct_param_find(uint16_t id)
{
    size_t i;
    for (i = 0U; i < DIRECT_PARAMS_LEN; ++i)
        if (DIRECT_PARAMS[i].id == id)
            return &DIRECT_PARAMS[i];
    return NULL;
}

/* 按环路下标取该电机三个环路配置之一的地址。 */
static foc_ctrl_cfg_t *motor_loop_cfg(foc_config_t *config, uint8_t loop)
{
    if (loop == 0U) return &config->current_loop;
    if (loop == 1U) return &config->speed_loop;
    return &config->position_loop;
}

/* ---- 通用读（逻辑）：按 source 取当前值 ---- */
static float direct_param_load_from(const foc_motor_t *m, uint8_t motor,
                                    float filter, const direct_param_t *p)
{
    const void *cfg = &m->config;
    const void *mtr = m;

    switch (p->source)
    {
    case SRC_CFG_F:   return *(const float *)((const char *)cfg + p->offset);
    case SRC_CFG_U8:  return (float)*(const uint8_t *)((const char *)cfg + p->offset);
    case SRC_CFG_U16: return (float)*(const uint16_t *)((const char *)cfg + p->offset);
    case SRC_CFG_U32: return (float)*(const uint32_t *)((const char *)cfg + p->offset);
    case SRC_CFG_I8:  return (float)*(const int8_t *)((const char *)cfg + p->offset);
    case SRC_MTR_F:   return *(const float *)((const char *)mtr + p->offset);
    case SRC_ADC:     return (float)current_adc[motor][p->offset];
    case SRC_BOARD_F: return filter;
    default:          return 0.0f;
    }
}

/* ---- 通用写（逻辑）：范围/整数/交叉约束由表驱动 ---- */
static bool direct_value_valid(const direct_param_t *p, float value)
{
    if (!board_finite(value) || (p->flags & P_RO) != 0U) return false;
    if ((p->flags & P_NONZERO) != 0U && value == 0.0f) return false;
    if ((p->flags & P_MIN_EXCL) != 0U ? !(value > p->lo) : !(value >= p->lo))
        return false;
    if ((p->flags & P_MAX_EXCL) != 0U ? !(value < p->hi) : !(value <= p->hi))
        return false;
    if ((p->flags & P_INT) != 0U && value != (float)(int32_t)value) return false;
    return true;
}

/* Mutates only a staged candidate. Cross-field validation follows after all
 * fields have been decoded, so import ordering cannot affect acceptance. */
static bool direct_param_store(foc_motor_t *m, float *filter,
                               const direct_param_t *p, float value)
{
    void *cfg = &m->config;
    void *mtr = m;
    if (!direct_value_valid(p, value)) return false;
    switch (p->source)
    {
    case SRC_CFG_F:   *(float *)((char *)cfg + p->offset) = value; break;
    case SRC_CFG_U8:  *(uint8_t *)((char *)cfg + p->offset) = (uint8_t)value; break;
    case SRC_CFG_U16: *(uint16_t *)((char *)cfg + p->offset) = (uint16_t)value; break;
    case SRC_CFG_U32: *(uint32_t *)((char *)cfg + p->offset) = (uint32_t)value; break;
    case SRC_CFG_I8:  *(int8_t *)((char *)cfg + p->offset) = (int8_t)value; break;
    case SRC_MTR_F:
        *(float *)((char *)mtr + p->offset) = value;
        if ((p->flags & P_MARK_ALIGNED) != 0U) m->aligned = true;
        break;
    case SRC_ADC:     return false;  /* 原始码只读 */
    case SRC_BOARD_F: *filter = value; break;
    default:          return false;
    }
    return true;
}

static bool parameter_assign(foc_motor_t *m, float *filter, uint16_t id, float value)
{
    const loop_param_t *lp = loop_param_find(id);
    const direct_param_t *dp;
    if (!board_finite(value)) return false;
    if (lp != NULL) {
        foc_ctrl_cfg_t *cfg = motor_loop_cfg(&m->config, lp->loop);
        if (value < lp->lo || value > lp->hi) return false;
        if (lp->is_algo) {
            if (value != 0.0f && value != 1.0f && value != 2.0f) return false;
            cfg->algo = (foc_ctrl_algo_t)value;
        } else *(float *)((char *)cfg + lp->offset) = value;
        return true;
    }
    dp = direct_param_find(id);
    return dp != NULL && direct_param_store(m, filter, dp, value);
}

static bool board_config_valid(const foc_motor_t *m, float filter)
{
    size_t i;
    if (!foc_config_valid(&m->config) || !board_finite(filter) ||
        filter <= 0.0f || filter > 1.0f) return false;
    for (i = 0U; i < LOOP_PARAMS_LEN; ++i) {
        const loop_param_t *p = &LOOP_PARAMS[i];
        const foc_ctrl_cfg_t *l = motor_loop_cfg((foc_config_t *)&m->config, p->loop);
        float v = p->is_algo ? (float)l->algo : *(const float *)((const char *)l + p->offset);
        if (!board_finite(v) || v < p->lo || v > p->hi) return false;
    }
    for (i = 0U; i < DIRECT_PARAMS_LEN; ++i) {
        const direct_param_t *p = &DIRECT_PARAMS[i];
        if ((p->flags & P_RO) == 0U &&
            !direct_value_valid(p, direct_param_load_from(m, 0U, filter, p))) return false;
    }
    return true;
}

static void runtime_gains_values(const foc_ctrl_cfg_t *c,float values[3])
{
    if(c->algo==FOC_CTRL_PID) { values[0]=c->kp;values[1]=c->ki;values[2]=c->kd; }
    else if(c->algo==FOC_CTRL_LADRC) { values[0]=c->b0;values[1]=c->wc;values[2]=c->wo; }
    else { values[0]=c->kp;values[1]=c->k_switch;values[2]=c->phi; }
}

static bool runtime_gains_equal(const float a[3],const float b[3])
{ return a[0]==b[0] && a[1]==b[1] && a[2]==b[2]; }

/* Caller holds lock. All shared axes must be outside calibration/align/fault;
 * another axis's queued operation must not change global revision mid-apply. */
static bool runtime_gains_ready(uint8_t motor,uint8_t loop)
{
    uint32_t i;
    foc_motor_t *m=&g_motors[motor];
    if(!board_ready || board_fault || maintenance || job_busy() || feedback_busy() ||
       ident.state==MOTOR_IDENT_RUNNING || !bus_ready ||
       HAL_GetTick()-last_adc_tick>2U || HAL_GetTick()-last_bus_tick>2U) return false;
    for(i=0;i<BOARD_MOTOR_COUNT;i++) {
        if(!g_motors[i].initialized || g_motors[i].faults!=0U || mailboxes[i].command_pending ||
           (g_motors[i].state!=FOC_STOPPED && g_motors[i].state!=FOC_RUNNING) ||
           (g_motors[i].state==FOC_STOPPED && (g_motors[i].output_enabled ||
            (pwm_timers[i]->BDTR&(TIM_BDTR_MOE|TIM_BDTR_AOE))!=0U))) return false;
    }
    return m->state==FOC_STOPPED ||
        (m->config.feedback.source!=FOC_FEEDBACK_SENSORLESS && foc_runtime_loop_active(m,loop));
}

static void runtime_gains_snapshot(uint8_t motor,uint8_t loop,motor_runtime_gains_status_t *out)
{
    const foc_ctrl_cfg_t *c=motor_loop_cfg(&g_motors[motor].config,loop);
    *out=gain_receipts[motor][loop];
    out->boot_id=board_boot_nonce;out->current_revision=config_revision;
    out->motor=motor;out->loop=loop;out->current_algo=(uint8_t)c->algo;
    out->flags&=MOTOR_GAIN_UNCHANGED;
    runtime_gains_values(c,out->current_values);
    if(!board_fault && foc_runtime_loop_active(&g_motors[motor],loop)) out->flags|=MOTOR_GAIN_ACTIVE;
    if(out->request_state==MOTOR_GAIN_APPLIED && out->requested_algo==out->current_algo &&
       runtime_gains_equal(out->requested_values,out->current_values)) out->flags|=MOTOR_GAIN_CURRENT_MATCHES;
}

uint8_t motor_board_runtime_gains_get(uint32_t boot,uint32_t request,
    uint8_t motor,uint8_t loop,motor_runtime_gains_status_t *out)
{
    uint32_t mask=lock();uint8_t code=MOTOR_JOB_OK;
    if(boot==0U || boot!=board_boot_nonce) code=MOTOR_JOB_SESSION;
    else if(motor>=BOARD_MOTOR_COUNT) code=MOTOR_JOB_BAD_MOTOR;
    else if(loop>2U || out==NULL) code=MOTOR_JOB_BAD_VALUE;
    else if(request!=0U && request!=gain_receipts[motor][loop].request_id) code=MOTOR_JOB_NOT_FOUND;
    else runtime_gains_snapshot(motor,loop,out);
    unlock(mask);return code;
}

uint8_t motor_board_runtime_gains_set(uint32_t boot,uint32_t request,uint32_t revision,
    uint8_t motor,uint8_t loop,uint8_t algorithm,const float values[3],motor_runtime_gains_status_t *out)
{
    foc_config_t candidate;
    foc_ctrl_cfg_t gains;
    motor_runtime_gains_status_t *r;
    uint32_t mask=lock();uint8_t code=MOTOR_JOB_OK;
    uint32_t axis,index;
    if(boot==0U || boot!=board_boot_nonce) code=MOTOR_JOB_SESSION;
    else if(motor>=BOARD_MOTOR_COUNT) code=MOTOR_JOB_BAD_MOTOR;
    else if(loop>2U || algorithm>2U || request==0U || values==NULL || out==NULL) code=MOTOR_JOB_BAD_VALUE;
    if(code!=MOTOR_JOB_OK) { unlock(mask);return code; }
    for(axis=0U;axis<BOARD_MOTOR_COUNT;axis++) for(index=0U;index<3U;index++) {
        r=&gain_receipts[axis][index];
        if(r->request_id==request) {
            if(axis!=motor || index!=loop || r->expected_revision!=revision ||
               r->requested_algo!=algorithm || !runtime_gains_equal(r->requested_values,values)) code=MOTOR_JOB_BAD_VALUE;
            else runtime_gains_snapshot(motor,loop,out);
            unlock(mask);return code;
        }
    }
    if(revision!=config_revision) code=MOTOR_JOB_REVISION;
    else if(gain_pending || !runtime_gains_ready(motor,loop)) code=MOTOR_JOB_BUSY;
    if(code!=MOTOR_JOB_OK) { unlock(mask);return code; }
    candidate=g_motors[motor].config;
    unlock(mask);
    /* Full validation is task work. IRQ publication and commit stay bounded. */
    if(!foc_prepare_runtime_gains(&candidate,loop,(foc_ctrl_algo_t)algorithm,values,&gains)) return MOTOR_JOB_BAD_VALUE;
    *motor_loop_cfg(&candidate,loop)=gains;
    if(!foc_config_valid(&candidate)) return MOTOR_JOB_BAD_VALUE;
    mask=lock();
    if(boot!=board_boot_nonce) code=MOTOR_JOB_SESSION;
    else if(revision!=config_revision) code=MOTOR_JOB_REVISION;
    else if(gain_pending || !runtime_gains_ready(motor,loop)) code=MOTOR_JOB_BUSY;
    else {
        r=&gain_receipts[motor][loop];memset(r,0,sizeof(*r));
        r->request_id=request;r->expected_revision=revision;r->requested_algo=algorithm;
        memcpy(r->requested_values,values,sizeof(r->requested_values));
        r->request_state=MOTOR_GAIN_QUEUED;
        gain_motor=motor;gain_loop=loop;gain_queued_tick=HAL_GetTick();
        gain_pending=true;runtime_gains_snapshot(motor,loop,out);
    }
    unlock(mask);return code;
}

static void runtime_gains_apply(void)
{
    uint32_t mask;
    motor_runtime_gains_status_t *r;
    float current[3];
    bool unchanged;
    if(!gain_pending) return;
    mask=lock();r=&gain_receipts[gain_motor][gain_loop];
    if(HAL_GetTick()-gain_queued_tick>2U) {
        r->request_state=MOTOR_GAIN_CANCELLED;r->reason=MOTOR_REASON_ADC;
    } else if(r->expected_revision!=config_revision) {
        r->request_state=MOTOR_GAIN_REJECTED;r->reason=MOTOR_REASON_REVISION;
    } else if(!runtime_gains_ready(gain_motor,gain_loop)) {
        r->request_state=MOTOR_GAIN_CANCELLED;r->reason=board_fault?MOTOR_REASON_DRIVER:MOTOR_REASON_BUSY;
    } else {
        runtime_gains_values(motor_loop_cfg(&g_motors[gain_motor].config,gain_loop),current);
        unchanged=runtime_gains_equal(current,r->requested_values);
        if(!foc_apply_runtime_gains(&g_motors[gain_motor],gain_loop,
            (foc_ctrl_algo_t)r->requested_algo,r->requested_values)) {
            r->request_state=MOTOR_GAIN_REJECTED;r->reason=MOTOR_REASON_CONFIG;
        } else {
            if(!unchanged) ++config_revision;
            r->flags=unchanged?MOTOR_GAIN_UNCHANGED:0U;
            r->request_state=MOTOR_GAIN_APPLIED;r->applied_revision=config_revision;
            r->applied_sample_count=g_current_sample_count;
        }
    }
    gain_pending=false;
    unlock(mask);
    /* Deliberately does not set isr_command_ran: deadline checks still apply. */
}

/* ==== 参数读写入口（逻辑）==============================================
 * 读取在临界区完成；写入在同一临界区验证状态与参数并同步更新 RAM。
 * 参数不经过命令邮箱；多次 set 不组成事务，失败也不回滚先前成功的写入。 */

bool motor_board_get_parameter(uint8_t motor, uint16_t param_id, float *value)
{
    uint32_t mask;
    const loop_param_t *lp;
    const direct_param_t *dp;

    if (motor >= BOARD_MOTOR_COUNT || value == NULL) return false;
    mask = lock();
    lp = loop_param_find(param_id);
    if (lp != NULL)
    {
        const foc_ctrl_cfg_t *loop_cfg =
            motor_loop_cfg((foc_config_t *)&g_motors[motor].config, lp->loop);
        *value = lp->is_algo ? (float)loop_cfg->algo
                             : *(const float *)((const char *)loop_cfg + lp->offset);
        unlock(mask);
        return true;
    }
    dp = direct_param_find(param_id);
    if (dp != NULL)
    {
        *value = direct_param_load_from(&g_motors[motor], motor, speed_filter_alpha, dp);
        unlock(mask);
        return true;
    }
    unlock(mask);
    return false;
}

bool motor_board_set_parameter(uint8_t motor, uint16_t param_id, float value)
{
    uint32_t mask;
    foc_motor_t candidate;
    float filter;
    bool changed;

    if (motor >= BOARD_MOTOR_COUNT) return false;
    if (value != value || value > 1.0e6f || value < -1.0e6f) return false;
    mask = lock();
    if (!configuration_idle()) {
        unlock(mask);
        return false;
    }
    candidate = g_motors[motor];
    filter = speed_filter_alpha;
    if (!parameter_assign(&candidate, &filter, param_id, value) ||
        !board_config_valid(&candidate, filter)) { unlock(mask); return false; }
    changed = memcmp(&candidate.config, &g_motors[motor].config, sizeof(candidate.config)) != 0 ||
        candidate.aligned != g_motors[motor].aligned ||
        candidate.electrical_offset_rad != g_motors[motor].electrical_offset_rad || filter != speed_filter_alpha;
    if (!foc_apply_config(&g_motors[motor], &candidate.config)) { unlock(mask); return false; }
    if (param_id == 0x012AU) {
        g_motors[motor].electrical_offset_rad = candidate.electrical_offset_rad;
        g_motors[motor].aligned = true;
    }
    speed_filter_alpha = filter;
    if (changed) ++config_revision;
    unlock(mask);
    return true;
}

/* Canonical persistence payload: version/axes/ID count/global filter, then
 * per-axis validity + reserved bytes + ordered ID/f32 pairs. No ABI padding,
 * ADC offsets, controller state or command mailbox is serialized. */
#define CONFIG_LEGACY_ID_COUNT 44U
#define CONFIG_ID_COUNT 45U
#define CONFIG_PARAM_LENGTH(count) (8U + (4U + 6U * (count)) * BOARD_MOTOR_COUNT)
#define CONFIG_FEEDBACK_LENGTH (MOTOR_FEEDBACK_BLOCK_SIZE * BOARD_MOTOR_COUNT)
#define CONFIG_PAYLOAD_LENGTH (CONFIG_PARAM_LENGTH(CONFIG_ID_COUNT) + CONFIG_FEEDBACK_LENGTH)
typedef char config_payload_fits[(CONFIG_PAYLOAD_LENGTH<=MOTOR_CONFIG_STORE_MAX_PAYLOAD)?1:-1];
typedef struct {
    foc_config_t config[BOARD_MOTOR_COUNT];
    float offset[BOARD_MOTOR_COUNT];
    bool aligned[BOARD_MOTOR_COUNT];
    float filter;
} board_config_snapshot_t;

static uint16_t config_get_u16(const uint8_t *p)
{ return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }
static float config_get_float(const uint8_t *p)
{ float v; memcpy(&v, p, 4U); return v; }
static void config_put_float(uint8_t *p, float value)
{
    if (value == 0.0f) value = 0.0f; /* canonical +0, independent of SET history */
    memcpy(p, &value, 4U);
}
static bool persisted_id(uint16_t id)
{
    return id == MOTOR_PARAM_CURRENT_IMPEDANCE_KI ||
        (id >= 0x0101U && id <= 0x0130U && !(id >= 0x012BU && id <= 0x012EU));
}

static uint16_t config_encode_from(const board_config_snapshot_t *snapshot, uint8_t *payload)
{
    uint32_t axis;
    uint16_t id, cursor = 8U;
    foc_motor_t motor;
    memset(&motor, 0, sizeof(motor));
    payload[0] = MOTOR_CONFIG_SCHEMA; payload[1] = BOARD_MOTOR_COUNT;
    payload[2] = CONFIG_ID_COUNT; payload[3] = 0U;
    config_put_float(payload + 4U, snapshot->filter);
    for (axis = 0U; axis < BOARD_MOTOR_COUNT; ++axis) {
        const foc_motor_t *m = &motor;
        motor.config = snapshot->config[axis];
        motor.electrical_offset_rad = snapshot->offset[axis];
        motor.aligned = snapshot->aligned[axis];
        payload[cursor++] = m->aligned ? 1U : 0U;
        payload[cursor++] = 0U; payload[cursor++] = 0U; payload[cursor++] = 0U;
        for (id = 0x0101U; id <= MOTOR_PARAM_CURRENT_IMPEDANCE_KI; ++id) {
            const loop_param_t *lp;
            float value;
            if (!persisted_id(id)) continue;
            lp = loop_param_find(id);
            if (lp != NULL) {
                const foc_ctrl_cfg_t *l = motor_loop_cfg((foc_config_t *)&m->config, lp->loop);
                value = lp->is_algo ? (float)l->algo : *(const float *)((const char *)l + lp->offset);
            } else value = direct_param_load_from(m, (uint8_t)axis, snapshot->filter, direct_param_find(id));
            payload[cursor++] = (uint8_t)id; payload[cursor++] = (uint8_t)(id >> 8);
            config_put_float(payload + cursor, value); cursor += 4U;
        }
    }
    for(axis=0U;axis<BOARD_MOTOR_COUNT;++axis) {
        motor_feedback_config_t feedback;
        motor_feedback_from_foc(&snapshot->config[axis].feedback,&feedback);
        motor_feedback_encode_config(&feedback,payload+cursor);
        cursor+=MOTOR_FEEDBACK_BLOCK_SIZE;
    }
    return cursor;
}

static bool config_decode(const uint8_t *payload, uint16_t length,
                           board_config_snapshot_t *out)
{
    uint32_t axis;
    uint16_t id, cursor = 8U;
    uint16_t id_count, last_id, params_length;
    board_config_snapshot_t staged;
    bool has_feedback;
    if (payload == NULL || out == NULL || length<8U ||
        (payload[0] < 1U || payload[0] > MOTOR_CONFIG_SCHEMA) ||
        payload[1] != BOARD_MOTOR_COUNT) return false;
    has_feedback = payload[0] >= 2U;
    id_count = payload[0] == MOTOR_CONFIG_SCHEMA ? CONFIG_ID_COUNT : CONFIG_LEGACY_ID_COUNT;
    last_id = payload[0] == MOTOR_CONFIG_SCHEMA ? MOTOR_PARAM_CURRENT_IMPEDANCE_KI : 0x0130U;
    params_length = CONFIG_PARAM_LENGTH(id_count);
    if (config_get_u16(payload + 2U) != id_count ||
        length != params_length + (has_feedback ? CONFIG_FEEDBACK_LENGTH : 0U)) return false;
    staged.filter = config_get_float(payload + 4U);
    for (axis = 0U; axis < BOARD_MOTOR_COUNT; ++axis) {
        foc_motor_t candidate = g_motors[axis];
        bool valid;
        /* A v1 record never inherits an active observer from current RAM. */
        foc_feedback_default_config(&candidate.config.feedback);
        candidate.config.current_impedance_ki_a_s_rad = 0.0f;
        if(has_feedback) {
            motor_feedback_config_t feedback;
            if(!motor_feedback_decode_config(payload+params_length+axis*MOTOR_FEEDBACK_BLOCK_SIZE,&feedback) ||
                !motor_feedback_to_foc(&feedback,&candidate.config.feedback)) return false;
        }
        if (payload[cursor] > 1U || payload[cursor+1U] != 0U ||
            payload[cursor+2U] != 0U || payload[cursor+3U] != 0U) return false;
        valid = payload[cursor] != 0U; cursor += 4U;
        for (id = 0x0101U; id <= last_id; ++id) {
            if (!persisted_id(id)) continue;
            if (config_get_u16(payload + cursor) != id ||
                !parameter_assign(&candidate, &staged.filter, id,
                                   config_get_float(payload + cursor + 2U))) return false;
            cursor += 6U;
        }
        if (!board_config_valid(&candidate, staged.filter)) return false;
        staged.config[axis] = candidate.config;
        staged.offset[axis] = candidate.electrical_offset_rad;
        staged.aligned[axis] = valid;
    }
    *out = staged;
    return true;
}

static board_config_snapshot_t job_original;
static uint8_t saved_payload[CONFIG_PAYLOAD_LENGTH];
static bool saved_exists, saved_revision_valid;
static uint32_t saved_revision, saved_generation;
static uint8_t boot_load_result = MOTOR_CONFIG_STORE_EMPTY;
static uint8_t last_save_result = MOTOR_CONFIG_STORE_EMPTY;

static void config_snapshot(board_config_snapshot_t *snapshot)
{
    uint32_t i;
    snapshot->filter = speed_filter_alpha;
    for (i = 0U; i < BOARD_MOTOR_COUNT; ++i) {
        snapshot->config[i] = g_motors[i].config;
        snapshot->offset[i] = g_motors[i].electrical_offset_rad;
        snapshot->aligned[i] = g_motors[i].aligned;
    }
}

/* Call with stable configuration ownership or a short lock around snapshot.
 * Byte encoding itself must never keep interrupts masked. */
static uint16_t config_encode(uint8_t *payload)
{
    board_config_snapshot_t snapshot;
    config_snapshot(&snapshot);
    return config_encode_from(&snapshot, payload);
}

/* The caller owns the job and holds the short board lock. Restoring a
 * known-good snapshot is allowed with a newly latched fault, which is kept. */
static void config_restore(const board_config_snapshot_t *snapshot, bool recalibrate)
{
    uint32_t i;
    for (i = 0U; i < BOARD_MOTOR_COUNT; ++i) {
        foc_motor_t *m = &g_motors[i];
        foc_stop(m);
        m->config = snapshot->config[i];
        m->electrical_offset_rad = snapshot->offset[i];
        m->aligned = snapshot->aligned[i];
        m->encoder_valid = false;
        m->encoder_updated = false;
        mailboxes[i].command_pending = false;
        mailboxes[i].encoder_pending = false;
        service_seen[i] = false;
        if (recalibrate) m->current_calibrated = false;
    }
    speed_filter_alpha = snapshot->filter;
}

/* Sensorless configuration has one task-owned candidate. Only its short
 * receipt/state publication uses PRIMASK; CRC and complete validation do not. */
static uint8_t feedback_identity(uint32_t boot,uint32_t txn)
{
    if(board_boot_nonce==0U || boot!=board_boot_nonce) return MOTOR_JOB_SESSION;
    if(txn==0U || txn!=feedback_transaction.receipt.txn_id) return MOTOR_JOB_NOT_FOUND;
    return MOTOR_JOB_OK;
}

static void feedback_receipt(motor_feedback_receipt_t *out)
{
    uint32_t crc=feedback_transaction.receipt.txn_id!=0U?
        motor_feedback_config_crc(&feedback_transaction.candidate):0U;
    uint32_t mask=lock();
    feedback_transaction.receipt.candidate_crc=crc;
    feedback_transaction.receipt.current_revision=config_revision;
    *out=feedback_transaction.receipt;
    out->boot_id=board_boot_nonce; out->schema=MOTOR_FEEDBACK_SCHEMA;
    unlock(mask);
}

uint8_t motor_board_feedback_begin(uint32_t boot,uint32_t txn,uint32_t revision,
    uint8_t motor,uint8_t schema,motor_feedback_receipt_t *out)
{
    uint32_t mask=lock();
    uint8_t code=MOTOR_JOB_OK;
    (void)feedback_busy();
    if(out==NULL || txn==0U || schema!=MOTOR_FEEDBACK_SCHEMA) code=MOTOR_JOB_BAD_VALUE;
    else if(board_boot_nonce==0U || boot!=board_boot_nonce) code=MOTOR_JOB_SESSION;
    else if(motor>=BOARD_MOTOR_COUNT) code=MOTOR_JOB_BAD_MOTOR;
    else if(txn==feedback_transaction.receipt.txn_id) {
        if(motor!=feedback_transaction.receipt.motor || revision!=feedback_transaction.receipt.base_revision)
            code=MOTOR_JOB_BAD_VALUE;
    } else if(revision!=config_revision) code=MOTOR_JOB_REVISION;
    else if(!configuration_idle()) code=MOTOR_JOB_BUSY;
    else {
        memset(&feedback_transaction.receipt,0,sizeof(feedback_transaction.receipt));
        motor_feedback_from_foc(&g_motors[motor].config.feedback,&feedback_transaction.candidate);
        feedback_transaction.receipt.boot_id=boot;
        feedback_transaction.receipt.txn_id=txn;
        feedback_transaction.receipt.base_revision=revision;
        feedback_transaction.receipt.motor=motor;
        feedback_transaction.receipt.schema=schema;
        feedback_transaction.receipt.state=MOTOR_FB_TXN_STAGING;
        feedback_transaction.last_request_tick=HAL_GetTick();
        feedback_transaction.active=true;
    }
    unlock(mask);
    if(code==MOTOR_JOB_OK) feedback_receipt(out);
    return code;
}

uint8_t motor_board_feedback_field(uint32_t boot,uint32_t txn,uint16_t field,
    uint32_t bits,motor_feedback_receipt_t *out)
{
    float value;
    uint32_t mask=lock();
    uint8_t code=feedback_identity(boot,txn);
    if(out==NULL) code=MOTOR_JOB_BAD_VALUE;
    else if(code==MOTOR_JOB_OK && !feedback_busy()) code=MOTOR_JOB_TOO_LATE;
    if(code==MOTOR_JOB_OK) {
        if(field==MOTOR_FB_FIELD_SOURCE) {
            if(bits>2U) code=MOTOR_JOB_BAD_VALUE;
            else feedback_transaction.candidate.source=(uint8_t)bits;
        } else if(field==MOTOR_FB_FIELD_OBSERVER) {
            if(bits>1U) code=MOTOR_JOB_BAD_VALUE;
            else feedback_transaction.candidate.observer=(uint8_t)bits;
        } else if(field<MOTOR_FB_FIELD_RS || field>MOTOR_FB_FIELD_BUS_CHANGE_MAX) code=MOTOR_JOB_BAD_VALUE;
        else {
            memcpy(&value,&bits,4U);
            if(!board_finite(value)) code=MOTOR_JOB_BAD_VALUE;
            else feedback_transaction.candidate.values[field-MOTOR_FB_FIELD_RS]=value==0.0f?0.0f:value;
        }
        if(code==MOTOR_JOB_OK) {
            feedback_transaction.receipt.received_bitmap|=(uint64_t)1U<<(field-1U);
            feedback_transaction.receipt.reason=MOTOR_FB_REASON_NONE;
            feedback_transaction.last_request_tick=HAL_GetTick();
        }
    }
    unlock(mask);
    if(code==MOTOR_JOB_OK) feedback_receipt(out);
    return code;
}

uint8_t motor_board_feedback_query(uint32_t boot,uint32_t txn,motor_feedback_receipt_t *out)
{
    uint32_t mask=lock();
    uint8_t code=board_boot_nonce==0U || boot!=board_boot_nonce?MOTOR_JOB_SESSION:MOTOR_JOB_OK;
    (void)feedback_busy();
    if(out==NULL) code=MOTOR_JOB_BAD_VALUE;
    else if(code==MOTOR_JOB_OK && txn!=0U) {
        code=feedback_identity(boot,txn);
        if(code==MOTOR_JOB_OK && feedback_transaction.active)
            feedback_transaction.last_request_tick=HAL_GetTick();
    }
    unlock(mask);
    if(code==MOTOR_JOB_OK) feedback_receipt(out);
    return code;
}

uint8_t motor_board_feedback_finish(uint32_t boot,uint32_t txn,uint8_t op,
    uint32_t crc,motor_feedback_receipt_t *out)
{
    foc_config_t candidate;
    motor_feedback_config_t previous;
    uint32_t mask=lock(), base=feedback_transaction.receipt.base_revision;
    uint8_t axis=feedback_transaction.receipt.motor,code=feedback_identity(boot,txn);
    if(out==NULL || op>MOTOR_FB_FINISH_COMMIT) code=MOTOR_JOB_BAD_VALUE;
    else if(code==MOTOR_JOB_OK && !feedback_busy()) code=MOTOR_JOB_TOO_LATE;
    if(code!=MOTOR_JOB_OK) { unlock(mask); return code; }
    if(op==MOTOR_FB_FINISH_ABORT) {
        feedback_transaction.active=false;
        feedback_transaction.receipt.state=MOTOR_FB_TXN_ABORTED;
        feedback_transaction.receipt.reason=MOTOR_FB_REASON_NONE;
        unlock(mask); feedback_receipt(out); return MOTOR_JOB_OK;
    }
    candidate=g_motors[axis].config;
    unlock(mask);
    /* No flash or live object mutation occurs during candidate validation. */
    if(motor_feedback_config_crc(&feedback_transaction.candidate)!=crc) {
        feedback_transaction.receipt.reason=MOTOR_FB_REASON_CRC;
        return MOTOR_JOB_BAD_VALUE;
    }
    if(!motor_feedback_to_foc(&feedback_transaction.candidate,&candidate.feedback) ||
        !foc_config_valid(&candidate)) {
        feedback_transaction.receipt.reason=MOTOR_FB_REASON_CONFIG;
        return MOTOR_JOB_BAD_VALUE;
    }
    mask=lock();
    if(!feedback_busy()) code=MOTOR_JOB_TOO_LATE;
    else if(base!=config_revision) {
        feedback_transaction.active=false;
        feedback_transaction.receipt.state=MOTOR_FB_TXN_REJECTED;
        feedback_transaction.receipt.reason=MOTOR_FB_REASON_REVISION;
        code=MOTOR_JOB_REVISION;
    } else if(!configuration_hardware_idle()) {
        feedback_transaction.receipt.reason=MOTOR_FB_REASON_BUSY;
        code=MOTOR_JOB_BUSY;
    } else {
        bool changed;
        motor_feedback_from_foc(&g_motors[axis].config.feedback,&previous);
        changed=previous.source!=feedback_transaction.candidate.source ||
            previous.observer!=feedback_transaction.candidate.observer ||
            memcmp(previous.values,feedback_transaction.candidate.values,sizeof(previous.values))!=0;
        if(!foc_apply_config(&g_motors[axis],&candidate)) code=MOTOR_JOB_BUSY;
        else {
            if(changed) ++config_revision;
            feedback_transaction.active=false;
            feedback_transaction.receipt.state=changed?MOTOR_FB_TXN_APPLIED:MOTOR_FB_TXN_UNCHANGED;
            feedback_transaction.receipt.reason=MOTOR_FB_REASON_NONE;
            motor_pwm_feedback_reset(&pwm_feedback[axis]);
            pwm_voltage_state[axis]=MOTOR_PWM_WARMUP;
            service_seen[axis]=false; mailboxes[axis].encoder_pending=false;
        }
    }
    /* Invalid CRC/model requests cannot keep a staged transaction alive. */
    if(feedback_transaction.active && (code==MOTOR_JOB_OK || code==MOTOR_JOB_BUSY))
        feedback_transaction.last_request_tick=HAL_GetTick();
    unlock(mask);
    if(code==MOTOR_JOB_OK) feedback_receipt(out);
    return code;
}

uint8_t motor_board_feedback_read(uint32_t boot,uint32_t revision,uint8_t motor,
    uint8_t page,motor_feedback_page_t *out)
{
    motor_feedback_config_t config;
    uint8_t block[MOTOR_FEEDBACK_BLOCK_SIZE],code=MOTOR_JOB_OK;
    uint32_t mask=lock();
    if(out==NULL || page>=MOTOR_FEEDBACK_PAGE_COUNT) code=MOTOR_JOB_BAD_VALUE;
    else if(boot==0U || boot!=board_boot_nonce) code=MOTOR_JOB_SESSION;
    else if(motor>=BOARD_MOTOR_COUNT) code=MOTOR_JOB_BAD_MOTOR;
    else if(revision!=config_revision) code=MOTOR_JOB_REVISION;
    else motor_feedback_from_foc(&g_motors[motor].config.feedback,&config);
    unlock(mask);
    if(code!=MOTOR_JOB_OK) return code;
    motor_feedback_encode_config(&config,block);
    memset(out,0,sizeof(*out));
    out->boot_id=boot;out->revision=revision;out->motor=motor;out->schema=MOTOR_FEEDBACK_SCHEMA;
    out->page=page;out->pages=MOTOR_FEEDBACK_PAGE_COUNT;
    out->length=page==0U?MOTOR_FEEDBACK_PAGE_SIZE:MOTOR_FEEDBACK_BLOCK_SIZE-MOTOR_FEEDBACK_PAGE_SIZE;
    memcpy(out->data,block+page*MOTOR_FEEDBACK_PAGE_SIZE,out->length);
    return MOTOR_JOB_OK;
}

uint8_t motor_board_feedback_status(uint32_t boot,uint8_t motor,motor_feedback_status_t *out)
{
    static const uint8_t reasons[]={MOTOR_FB_FAILURE_NONE,MOTOR_FB_FAILURE_STOP,MOTOR_FB_FAILURE_MODEL,
        MOTOR_FB_FAILURE_TIMING,MOTOR_FB_FAILURE_NUMERIC,MOTOR_FB_FAILURE_TIMEOUT,
        MOTOR_FB_FAILURE_HANDOVER,MOTOR_FB_FAILURE_UNLOCK,MOTOR_FB_FAILURE_INPUT,
        MOTOR_FB_FAILURE_PROTECTION,MOTOR_FB_FAILURE_DIRECTION,MOTOR_FB_FAILURE_SPEED};
    foc_feedback_status_t s;
    foc_motor_t *m;
    uint32_t mask=lock(),i;
    if(out==NULL) { unlock(mask);return MOTOR_JOB_BAD_VALUE; }
    if(boot==0U || boot!=board_boot_nonce) { unlock(mask);return MOTOR_JOB_SESSION; }
    if(motor>=BOARD_MOTOR_COUNT) { unlock(mask);return MOTOR_JOB_BAD_MOTOR; }
    m=&g_motors[motor];foc_get_feedback_status(m,&s);
    memset(out,0,sizeof(*out));
    out->boot_id=boot;out->revision=config_revision;out->run_id=s.run_sequence;
    out->motor=motor;out->source=(uint8_t)s.source;out->observer=(uint8_t)s.observer;
    out->phase=(uint8_t)s.phase;out->mode=(uint8_t)m->mode;
    out->reason=(unsigned)s.reason<sizeof(reasons)?reasons[s.reason]:MOTOR_FB_FAILURE_PROTECTION;
    out->source_mask=7U;out->observer_mask=3U;
    out->elapsed_ms=(uint32_t)(m->sensorless.elapsed_s*1000.0f);
    out->locked_ms=s.locked?(uint32_t)(m->sensorless.phase_time_s*1000.0f):0U;
    if(s.valid) out->flags|=MOTOR_FB_VALID_ESTIMATE;
    if(s.locked) out->flags|=MOTOR_FB_VALID_LOCKED;
    if(s.relative_position) out->flags|=MOTOR_FB_VALID_RELATIVE;
    if(m->sensorless_active) out->flags|=MOTOR_FB_ACTIVE;
    if(m->current_calibrated) out->flags|=MOTOR_FB_CALIBRATED;
    if(pwm_voltage_state[motor]==MOTOR_PWM_VALID && m->output_enabled) out->flags|=MOTOR_FB_VALID_VOLTAGE;
    out->values[0]=s.angle_rad;out->values[1]=s.speed_rad_s;
    out->values[2]=s.bemf_v;out->values[3]=s.flux_wb;
    out->values[4]=s.phase_error_rad;out->values[5]=s.residual_a;
    out->values[6]=s.applied_alpha_v;out->values[7]=s.applied_beta_v;
    if(s.source!=FOC_FEEDBACK_SENSORLESS && m->aligned && m->encoder_valid &&
        m->encoder_age_ticks<=m->config.encoder_timeout_ticks) {
        float reference=fmodf(m->telemetry.mechanical_angle_rad*m->config.pole_pairs-m->electrical_offset_rad,FOC_TWO_PI);
        out->values[8]=reference<0.0f?reference+FOC_TWO_PI:reference;
        out->values[9]=m->telemetry.mechanical_speed_rad_s*m->config.pole_pairs;
        out->flags|=MOTOR_FB_VALID_REFERENCE;
    }
    if(s.reference_valid) {
        out->flags|=MOTOR_FB_VALID_COMPARE;
        out->values[10]=s.reference_angle_error_rad;out->values[11]=s.reference_speed_error_rad_s;
    }
    if(s.relative_position) out->values[12]=m->telemetry.mechanical_angle_rad;
    /* Internal-only diagnostics: never serialized on the 0x8C wire response.
     * Both come from the same locked snapshot, so the pair is coherent even
     * while the drive frame is rotating; zero unless a run is active. */
    if(m->sensorless_active) {
        float handover=s.angle_rad-m->sensorless.control_angle_rad;
        if(handover>FOC_PI) handover-=FOC_TWO_PI;
        if(handover<-FOC_PI) handover+=FOC_TWO_PI;
        out->values[13]=m->sensorless.control_angle_rad;
        out->values[14]=handover;
    }
    if(board_fault) {
        out->flags&=MOTOR_FB_CALIBRATED|MOTOR_FB_VALID_RELATIVE;
        out->reason=(g_board_fault_reason&BOARD_FAULT_BIT_DEADLINE)?MOTOR_FB_FAILURE_TIMING:MOTOR_FB_FAILURE_PROTECTION;
        if(m->sensorless_active) out->phase=MOTOR_FB_PHASE_FAILED;
    }
    unlock(mask);
    for(i=0U;i<13U;++i) if(!board_finite(out->values[i])) out->values[i]=0.0f;
    return MOTOR_JOB_OK;
}

bool motor_board_feedback_telemetry(uint8_t motor,motor_feedback_telemetry_t *out)
{
    /* Telemetry channels 18..25 mirror status values 0..7; 26/27 mirror the
     * internal startup diagnostics 13/14. Estimate channels need a valid
     * estimate, voltage channels a valid applied-voltage window, and the
     * startup channels an active sensorless run. */
    static const uint8_t source_index[MOTOR_FEEDBACK_TELEM_COUNT]=
        {0U,1U,2U,3U,4U,5U,6U,7U,13U,14U};
    motor_feedback_status_t status;
    uint32_t i;
    if(out==NULL || motor_board_feedback_status(board_boot_nonce,motor,&status)!=MOTOR_JOB_OK) return false;
    for(i=0U;i<MOTOR_FEEDBACK_TELEM_COUNT;++i) {
        uint32_t gate=i<6U?MOTOR_FB_VALID_ESTIMATE:
            (i<8U?MOTOR_FB_VALID_VOLTAGE:MOTOR_FB_ACTIVE);
        out->values[i]=(status.flags&gate)!=0U && board_finite(status.values[source_index[i]])?
            status.values[source_index[i]]:NAN;
    }
    return true;
}

uint8_t motor_board_sensorless_start(uint32_t boot,uint32_t revision,uint8_t motor,
    uint8_t mode,float target,uint8_t flags,motor_feedback_status_t *out)
{
    foc_motor_t candidate;
    uint32_t mask=lock();
    uint8_t code=MOTOR_JOB_OK;
    if(out==NULL || flags>3U || (mode!=FOC_MODE_CURRENT && mode!=FOC_MODE_SPEED)) code=MOTOR_JOB_BAD_VALUE;
    else if(boot==0U || boot!=board_boot_nonce) code=MOTOR_JOB_SESSION;
    else if(motor>=BOARD_MOTOR_COUNT) code=MOTOR_JOB_BAD_MOTOR;
    else if(revision!=config_revision) code=MOTOR_JOB_REVISION;
    else if(!sensorless_start_ready(motor)) code=MOTOR_JOB_BUSY;
    else candidate=g_motors[motor];
    unlock(mask);
    if(code!=MOTOR_JOB_OK) return code;
    /* Precompute observer constants outside PRIMASK on a stopped value copy.
     * This API never enables PWM until a later accepted ADC sample. */
    if(!foc_start_sensorless(&candidate,(foc_mode_t)mode,target,
        (flags&MOTOR_FB_START_REVERSE)?-1:1,(flags&MOTOR_FB_START_CALIBRATE)!=0U)) return MOTOR_JOB_BAD_VALUE;
    mask=lock();
    if(revision!=config_revision) code=MOTOR_JOB_REVISION;
    else if(!sensorless_start_ready(motor))
        code=MOTOR_JOB_BUSY;
    else {
        g_motors[motor]=candidate;
        motor_pwm_feedback_reset(&pwm_feedback[motor]);pwm_voltage_state[motor]=MOTOR_PWM_WARMUP;
        ++mailboxes[motor].command_count;mailboxes[motor].command_ok=true;
    }
    unlock(mask);
    return code==MOTOR_JOB_OK?motor_board_feedback_status(boot,motor,out):code;
}

/* Caller holds the board lock. Runtime fields describe the latest accepted
 * ADC update and may precede a just-applied target by one control step. */
static void impedance_snapshot(uint8_t motor, motor_impedance_status_t *out)
{
    const foc_motor_t *m=&g_motors[motor];
    bool valid=!board_fault && m->faults==0U && m->impedance_target_valid &&
        m->mode==FOC_MODE_IMPEDANCE;
    memset(out,0,sizeof(*out));
    out->boot_id=board_boot_nonce; out->revision=config_revision;
    out->last_request_id=impedance_receipts[motor].request_id;
    out->motor=motor; out->mode=(uint8_t)m->mode;
    out->state=board_fault?(uint8_t)FOC_FAULTED:(uint8_t)m->state;
    if(m->current_calibrated) out->flags|=MOTOR_IMPEDANCE_CALIBRATED;
    if(!board_fault && m->aligned) out->flags|=MOTOR_IMPEDANCE_ALIGNED;
    if(valid) {
        out->flags|=MOTOR_IMPEDANCE_TARGET_VALID;
        out->target=m->impedance_target;
        if(m->state==FOC_RUNNING) {
            out->flags|=MOTOR_IMPEDANCE_ACTIVE;
            out->position_error_rad=m->telemetry.position_error_rad;
            out->q_target_a=m->telemetry.q_target_a;
            out->torque_command_nm=out->q_target_a*m->config.torque_constant_nm_per_a;
            out->speed_rad_s=m->telemetry.mechanical_speed_rad_s;
        }
    }
}

static bool impedance_same_target(const foc_impedance_target_t *a,
                                  const foc_impedance_target_t *b)
{
    return a->position_rad==b->position_rad && a->velocity_rad_s==b->velocity_rad_s &&
        a->torque_ff_nm==b->torque_ff_nm && a->stiffness_nm_rad==b->stiffness_nm_rad &&
        a->damping_nm_s_rad==b->damping_nm_s_rad &&
        a->velocity_limit_rad_s==b->velocity_limit_rad_s && a->torque_limit_nm==b->torque_limit_nm;
}

uint8_t motor_board_impedance_set(uint32_t boot,uint32_t request,uint32_t revision,
    uint8_t motor,const foc_impedance_target_t *target,motor_impedance_status_t *out)
{
    uint32_t mask=lock();
    uint8_t code=MOTOR_JOB_OK;
    if(boot==0U || boot!=board_boot_nonce) code=MOTOR_JOB_SESSION;
    else if(motor>=BOARD_MOTOR_COUNT) code=MOTOR_JOB_BAD_MOTOR;
    else if(out==NULL || target==NULL || request==0U) code=MOTOR_JOB_BAD_VALUE;
    else if(impedance_receipts[motor].request_id==request) {
        if(impedance_receipts[motor].revision!=revision ||
           !impedance_same_target(&impedance_receipts[motor].target,target)) code=MOTOR_JOB_BAD_VALUE;
        /* Successful receipt is immutable across STOP and configuration
         * changes. Return current validity instead of reviving old motion. */
    } else if(revision!=config_revision) code=MOTOR_JOB_REVISION;
    else if(!board_ready || board_fault || maintenance || job_busy() || feedback_busy() || gain_pending || electrical_running() ||
        ident.state==MOTOR_IDENT_RUNNING || mailboxes[motor].command_pending ||
        g_motors[motor].faults!=0U ||
        (g_motors[motor].state!=FOC_STOPPED && g_motors[motor].state!=FOC_RUNNING)) code=MOTOR_JOB_BUSY;
    else if(g_motors[motor].state==FOC_RUNNING &&
        (!bus_ready || HAL_GetTick()-last_adc_tick>2U || HAL_GetTick()-last_bus_tick>2U)) code=MOTOR_JOB_BUSY;
    else if(!foc_set_impedance(&g_motors[motor],target)) code=MOTOR_JOB_BAD_VALUE;
    else {
        impedance_receipts[motor].request_id=request;
        impedance_receipts[motor].revision=revision;
        impedance_receipts[motor].target=*target;
        ++mailboxes[motor].command_count; mailboxes[motor].command_ok=true;
    }
    if(code==MOTOR_JOB_OK) impedance_snapshot(motor,out);
    unlock(mask);
    return code;
}

uint8_t motor_board_impedance_get(uint32_t boot,uint8_t motor,motor_impedance_status_t *out)
{
    uint32_t mask=lock();
    uint8_t code=MOTOR_JOB_OK;
    if(boot==0U || boot!=board_boot_nonce) code=MOTOR_JOB_SESSION;
    else if(motor>=BOARD_MOTOR_COUNT) code=MOTOR_JOB_BAD_MOTOR;
    else if(out==NULL) code=MOTOR_JOB_BAD_VALUE;
    else impedance_snapshot(motor,out);
    unlock(mask);
    return code;
}

static void current_impedance_snapshot(uint8_t motor, motor_current_impedance_status_t *out)
{
    const foc_motor_t *m=&g_motors[motor];
    bool valid=!board_fault && m->faults==0U && m->current_impedance_target_valid &&
        m->mode==FOC_MODE_CURRENT_IMPEDANCE;
    memset(out,0,sizeof(*out));
    out->boot_id=board_boot_nonce; out->revision=config_revision;
    out->last_request_id=current_impedance_receipts[motor].request_id;
    out->motor=motor; out->mode=(uint8_t)m->mode;
    out->state=board_fault?(uint8_t)FOC_FAULTED:(uint8_t)m->state;
    if(m->current_calibrated) out->flags|=MOTOR_CURRENT_IMPEDANCE_CALIBRATED;
    if(!board_fault && m->aligned) out->flags|=MOTOR_CURRENT_IMPEDANCE_ALIGNED;
    if(valid) {
        out->flags|=MOTOR_CURRENT_IMPEDANCE_TARGET_VALID;
        out->target=m->current_impedance_target;
        if(m->state==FOC_RUNNING) {
            out->flags|=MOTOR_CURRENT_IMPEDANCE_ACTIVE;
            out->position_error_rad=m->telemetry.position_error_rad;
            out->q_target_a=m->telemetry.q_target_a;
            out->current_command_a=out->q_target_a;
            out->speed_rad_s=m->telemetry.mechanical_speed_rad_s;
        }
    }
}

static bool current_impedance_same_target(const foc_current_impedance_target_t *a,
                                  const foc_current_impedance_target_t *b)
{
    /* Compare field bits, never structure padding or numeric +/-zero equality. */
    return memcmp(&a->position_rad,&b->position_rad,sizeof(float))==0 &&
        memcmp(&a->velocity_rad_s,&b->velocity_rad_s,sizeof(float))==0 &&
        memcmp(&a->current_ff_a,&b->current_ff_a,sizeof(float))==0 &&
        memcmp(&a->stiffness_a_rad,&b->stiffness_a_rad,sizeof(float))==0 &&
        memcmp(&a->damping_a_s_rad,&b->damping_a_s_rad,sizeof(float))==0 &&
        memcmp(&a->velocity_limit_rad_s,&b->velocity_limit_rad_s,sizeof(float))==0 &&
        memcmp(&a->current_limit_a,&b->current_limit_a,sizeof(float))==0;
}

uint8_t motor_board_current_impedance_set(uint32_t boot,uint32_t request,uint32_t revision,
    uint8_t motor,const foc_current_impedance_target_t *target,motor_current_impedance_status_t *out)
{
    uint32_t mask=lock();
    uint8_t code=MOTOR_JOB_OK;
    if(boot==0U || boot!=board_boot_nonce) code=MOTOR_JOB_SESSION;
    else if(motor>=BOARD_MOTOR_COUNT) code=MOTOR_JOB_BAD_MOTOR;
    else if(out==NULL || target==NULL || request==0U) code=MOTOR_JOB_BAD_VALUE;
    else if(current_impedance_receipts[motor].request_id==request) {
        if(current_impedance_receipts[motor].revision!=revision ||
           !current_impedance_same_target(&current_impedance_receipts[motor].target,target)) code=MOTOR_JOB_BAD_VALUE;
        /* Successful receipt is immutable across STOP and configuration
         * changes. Return current validity instead of reviving old motion. */
    } else if(revision!=config_revision) code=MOTOR_JOB_REVISION;
    else if(!board_ready || board_fault || maintenance || job_busy() || feedback_busy() || gain_pending || electrical_running() ||
        ident.state==MOTOR_IDENT_RUNNING || mailboxes[motor].command_pending ||
        g_motors[motor].faults!=0U ||
        (g_motors[motor].state!=FOC_STOPPED && g_motors[motor].state!=FOC_RUNNING)) code=MOTOR_JOB_BUSY;
    else if(g_motors[motor].state==FOC_RUNNING &&
        (!bus_ready || HAL_GetTick()-last_adc_tick>2U || HAL_GetTick()-last_bus_tick>2U)) code=MOTOR_JOB_BUSY;
    else if(!foc_set_current_impedance(&g_motors[motor],target)) code=MOTOR_JOB_BAD_VALUE;
    else {
        current_impedance_receipts[motor].request_id=request;
        current_impedance_receipts[motor].revision=revision;
        current_impedance_receipts[motor].target=*target;
        ++mailboxes[motor].command_count; mailboxes[motor].command_ok=true;
    }
    if(code==MOTOR_JOB_OK) current_impedance_snapshot(motor,out);
    unlock(mask);
    return code;
}

uint8_t motor_board_current_impedance_get(uint32_t boot,uint8_t motor,motor_current_impedance_status_t *out)
{
    uint32_t mask=lock();
    uint8_t code=MOTOR_JOB_OK;
    if(boot==0U || boot!=board_boot_nonce) code=MOTOR_JOB_SESSION;
    else if(motor>=BOARD_MOTOR_COUNT) code=MOTOR_JOB_BAD_MOTOR;
    else if(out==NULL) code=MOTOR_JOB_BAD_VALUE;
    else current_impedance_snapshot(motor,out);
    unlock(mask);
    return code;
}

static uint8_t job_identity(uint32_t boot_id, uint32_t request_id)
{
    if (board_boot_nonce == 0U || boot_id != board_boot_nonce) return MOTOR_JOB_SESSION;
    if (active_job.request_id == 0U || request_id != active_job.request_id) return MOTOR_JOB_NOT_FOUND;
    return MOTOR_JOB_OK;
}

uint32_t motor_board_boot_id(void) { return board_boot_nonce; }
uint32_t motor_board_capabilities(void)
{
    return board_boot_nonce == 0U ? 0U : MOTOR_CAP_AUTOTUNE | MOTOR_CAP_FLASH |
        MOTOR_CAP_PROFILES | MOTOR_CAP_CANCEL | MOTOR_CAP_DEDUP |
        MOTOR_CAP_FEEDBACK_CONFIG | MOTOR_CAP_OBSERVER_SMO | MOTOR_CAP_OBSERVER_FLUX | MOTOR_CAP_SENSORLESS |
        MOTOR_CAP_IMPEDANCE | MOTOR_CAP_TRANSPORT_STATS | MOTOR_CAP_RUNTIME_GAINS | MOTOR_CAP_CURRENT_IMPEDANCE;
}

void motor_board_config_status(motor_config_status_t *status)
{
    board_config_snapshot_t snapshot;
    uint8_t current[CONFIG_PAYLOAD_LENGTH], saved[CONFIG_PAYLOAD_LENGTH];
    bool exists;
    uint32_t mask;
    if (status == NULL) return;
    mask = lock();
    if (job_busy() && active_job.kind == MOTOR_JOB_TUNE && !job_irreversible)
        snapshot = job_original; /* Report committed RAM, not scan candidates. */
    else config_snapshot(&snapshot);
    exists = saved_exists;
    memcpy(saved, saved_payload, sizeof(saved));
    status->boot_id = board_boot_nonce;
    status->schema = MOTOR_CONFIG_SCHEMA;
    status->ram_revision = config_revision;
    status->saved_revision = saved_revision;
    status->generation = saved_generation;
    status->flags = (saved_revision_valid ? 2U : 0U) | (exists ? 4U : 0U);
    status->boot_load_result = boot_load_result;
    status->last_save_result = last_save_result;
    status->busy = (job_busy() || feedback_busy() || gain_pending || electrical_running()) ? 1U : 0U;
    unlock(mask);
    (void)config_encode_from(&snapshot, current);
    if (!exists || memcmp(current, saved, sizeof(current)) != 0) status->flags |= 1U;
}

uint8_t motor_board_job_start(uint32_t boot_id, uint32_t request_id,
    uint32_t expected_revision, uint8_t kind, uint8_t motor,
    uint8_t preset, uint8_t flags)
{
    uint32_t mask = lock();
    uint8_t result = MOTOR_JOB_OK;
    if (board_boot_nonce == 0U || boot_id != board_boot_nonce) result = MOTOR_JOB_SESSION;
    else if (request_id == 0U || kind < MOTOR_JOB_TUNE || kind > MOTOR_JOB_DEFAULTS ||
             preset != 0U || flags > 1U || (kind != MOTOR_JOB_TUNE && flags != 0U)) result = MOTOR_JOB_BAD_VALUE;
    else if (motor != 0U) result = MOTOR_JOB_BAD_MOTOR;
    else if (active_job.request_id == request_id) {
        result = active_job.kind == kind && active_job.motor == motor &&
            job_preset == preset && job_flags == flags && job_expected_revision == expected_revision ?
            MOTOR_JOB_OK : MOTOR_JOB_BAD_VALUE;
        unlock(mask);
        return result;
    } else if (expected_revision != config_revision) result = MOTOR_JOB_REVISION;
    else if (!configuration_idle()) result = MOTOR_JOB_BUSY;
    else if (kind == MOTOR_JOB_TUNE && (g_motors[0].config.feedback.source==FOC_FEEDBACK_SENSORLESS || !bus_ready ||
             !g_motors[0].encoder_valid || g_motors[0].encoder_age_ticks > g_motors[0].config.encoder_timeout_ticks ||
             !ident_bus_valid((float)regular_adc[BOARD_BUS_ADC_INDEX] * (BOARD_ADC_REFERENCE_V * BOARD_BUS_DIVIDER / 4095.0f)))) result = MOTOR_JOB_BAD_VALUE;
    if (result == MOTOR_JOB_OK) {
        if(kind==MOTOR_JOB_TUNE && !tuning_clock_reset()) { unlock(mask);return MOTOR_JOB_BAD_VALUE; }
        config_snapshot(&job_original);
        memset(&active_job, 0, sizeof(active_job));
        active_job.boot_id = boot_id;
        active_job.request_id = request_id;
        active_job.kind = kind;
        active_job.motor = motor;
        active_job.state = MOTOR_JOB_RUNNING;
        active_job.stage = MOTOR_STAGE_PRECHECK;
        active_job.candidate_index = 255U;
        active_job.candidate_total = kind == MOTOR_JOB_TUNE ? MOTOR_JOB_CANDIDATES : 0U;
        active_job.ram_revision = config_revision;
        job_started_tick = HAL_GetTick(); job_lease_tick = job_started_tick;
        job_expected_revision = expected_revision; job_preset = preset; job_flags = flags;
        job_irreversible = false;
        tuning_started = false; identify_only = false;
        memset(&tuning, 0, sizeof(tuning));
        if (kind == MOTOR_JOB_TUNE) {
            ident.state = MOTOR_IDENT_RUNNING; ident.reason = MOTOR_IDENT_REASON_NONE;
            ident.result_pp = 0.0f; ident.result_offset = 0.0f;
        }
    }
    unlock(mask);
    return result;
}

uint8_t motor_board_job_get(uint32_t boot_id, uint32_t request_id, motor_job_status_t *status)
{
    uint32_t mask = lock();
    uint8_t result;
    if (status == NULL) { unlock(mask); return MOTOR_JOB_BAD_VALUE; }
    result = board_boot_nonce == 0U || boot_id != board_boot_nonce ? MOTOR_JOB_SESSION :
        request_id == 0U ? MOTOR_JOB_OK : job_identity(boot_id, request_id);
    if (result == MOTOR_JOB_OK) {
        if (request_id != 0U) job_lease_tick = HAL_GetTick();
        *status = active_job;
        status->boot_id = board_boot_nonce;
        status->ram_revision = config_revision;
        if (job_busy()) status->elapsed_ms = HAL_GetTick() - job_started_tick;
    }
    unlock(mask);
    return result;
}

static void job_finish(uint8_t state, uint8_t reason)
{
    active_job.elapsed_ms = HAL_GetTick() - job_started_tick;
    active_job.reason = reason;
    active_job.ram_revision = config_revision;
    active_job.progress = state == MOTOR_JOB_SUCCEEDED ? 100U : active_job.progress;
    active_job.state = state; /* publish terminal state last */
}

static void job_abort(uint8_t reason)
{
    uint32_t i;
    for (i = 0U; i < BOARD_MOTOR_COUNT; ++i) foc_stop(&g_motors[i]);
    if (!job_busy() || job_irreversible) return;
    if (active_job.kind == MOTOR_JOB_TUNE) {
        if (tuning_started && tuning.status.state == MOTOR_TUNING_RUNNING)
            motor_tuning_cancel(&tuning, reason == MOTOR_REASON_HOST_TIMEOUT ?
                MOTOR_TUNING_HOST_TIMEOUT : MOTOR_TUNING_USER_CANCEL);
        ident.state = MOTOR_IDENT_ABORTED;
        ident.reason = reason == MOTOR_REASON_BUS ? MOTOR_IDENT_REASON_BUS :
            reason == MOTOR_REASON_OVERCURRENT ? MOTOR_IDENT_REASON_OVERCURRENT :
            reason == MOTOR_REASON_CANCEL ? MOTOR_IDENT_REASON_STOP :
            reason == MOTOR_REASON_NO_FOLLOW ? MOTOR_IDENT_REASON_NO_FOLLOW : MOTOR_IDENT_REASON_ENABLE;
    }
    config_restore(&job_original, false);
    active_job.result_flags |= MOTOR_RESULT_RESTORED;
    job_finish(reason == MOTOR_REASON_CANCEL || reason == MOTOR_REASON_HOST_TIMEOUT ?
               MOTOR_JOB_CANCELLED : MOTOR_JOB_FAILED, reason);
}

uint8_t motor_board_job_cancel(uint32_t boot_id, uint32_t request_id)
{
    uint32_t mask = lock();
    uint8_t result = job_identity(boot_id, request_id);
    if (result == MOTOR_JOB_OK) {
        if (job_irreversible) result = MOTOR_JOB_TOO_LATE;
        else if (job_busy()) job_abort(MOTOR_REASON_CANCEL);
    }
    unlock(mask);
    return result;
}

uint8_t motor_board_apply_algorithms(uint32_t boot_id, uint32_t expected_revision,
    uint8_t motor, uint8_t current, uint8_t speed, uint8_t position)
{
    uint32_t mask = lock();
    foc_motor_t candidate;
    uint8_t result = MOTOR_JOB_OK;
    if (board_boot_nonce == 0U || boot_id != board_boot_nonce) result = MOTOR_JOB_SESSION;
    else if (motor >= BOARD_MOTOR_COUNT) result = MOTOR_JOB_BAD_MOTOR;
    else if (expected_revision != config_revision) result = MOTOR_JOB_REVISION;
    else if (!configuration_idle()) result = MOTOR_JOB_BUSY;
    else if (current > 2U || speed > 2U || position > 2U) result = MOTOR_JOB_BAD_VALUE;
    else {
        candidate = g_motors[motor];
        candidate.config.current_loop.algo = (foc_ctrl_algo_t)current;
        candidate.config.speed_loop.algo = (foc_ctrl_algo_t)speed;
        candidate.config.position_loop.algo = (foc_ctrl_algo_t)position;
        if (!board_config_valid(&candidate, speed_filter_alpha)) result = MOTOR_JOB_BAD_VALUE;
        else {
            bool changed = memcmp(&candidate.config, &g_motors[motor].config, sizeof(candidate.config)) != 0;
            if (!foc_apply_config(&g_motors[motor], &candidate.config)) result = MOTOR_JOB_BUSY;
            else if (changed) ++config_revision;
        }
    }
    unlock(mask);
    return result;
}

static bool legacy_ident_start(void)
{
    uint32_t mask = lock();
    foc_motor_t *m = &g_motors[0];
    if (!configuration_idle() || m->config.feedback.source==FOC_FEEDBACK_SENSORLESS || !bus_ready || !m->current_calibrated ||
        !m->encoder_valid || m->encoder_age_ticks > m->config.encoder_timeout_ticks ||
        !ident_bus_valid((float)regular_adc[BOARD_BUS_ADC_INDEX] * (BOARD_ADC_REFERENCE_V * BOARD_BUS_DIVIDER / 4095.0f))) {
        unlock(mask); return false;
    }
    if(!tuning_clock_reset()) { unlock(mask);return false; }
    config_snapshot(&job_original);
    memset(&active_job, 0, sizeof(active_job));
    memset(&tuning, 0, sizeof(tuning));
    active_job.boot_id = board_boot_nonce;
    active_job.kind = MOTOR_JOB_TUNE;
    active_job.stage = MOTOR_STAGE_PRECHECK;
    active_job.candidate_index = 255U;
    job_started_tick = HAL_GetTick(); job_lease_tick = job_started_tick;
    job_preset = 0U; job_flags = 0U; job_expected_revision = config_revision;
    job_irreversible = false; tuning_started = false; identify_only = true;
    ident.reason = MOTOR_IDENT_REASON_NONE;
    ident.result_pp = 0.0f; ident.result_offset = 0.0f;
    ident.state = MOTOR_IDENT_RUNNING;
    active_job.state = MOTOR_JOB_RUNNING;
    unlock(mask);
    return true;
}

static uint8_t tuning_reason(motor_tuning_reason_t reason)
{
    static const uint8_t map[] = {MOTOR_REASON_NONE, MOTOR_REASON_VALUE,
        MOTOR_REASON_FEEDBACK, MOTOR_REASON_DRIVER, MOTOR_REASON_OVERCURRENT,
        MOTOR_REASON_SPEED, MOTOR_REASON_TRAVEL, MOTOR_REASON_TIMEOUT,
        MOTOR_REASON_NO_FOLLOW, MOTOR_REASON_ESTIMATE, MOTOR_REASON_SETTLE,
        MOTOR_REASON_SAMPLES, MOTOR_REASON_CONVERGENCE, MOTOR_REASON_RETURN,
        MOTOR_REASON_EDGE, MOTOR_REASON_VERIFY, MOTOR_REASON_CANCEL, MOTOR_REASON_HOST_TIMEOUT};
    return (unsigned)reason < sizeof(map) ? map[reason] : MOTOR_REASON_VALUE;
}

static void tuning_open_output(foc_motor_t *m, const motor_tuning_output_t *out,
                               const motor_tuning_input_t *input)
{
    float s, c, va, vb, vc, hi, lo, mid, peak, cap;
    peak = fabsf(input->phase_current_a[0]);
    if (fabsf(input->phase_current_a[1]) > peak) peak = fabsf(input->phase_current_a[1]);
    if (fabsf(input->phase_current_a[2]) > peak) peak = fabsf(input->phase_current_a[2]);
    /* Bounded current-limited excitation. No minimum voltage floor forces
     * current into a stalled motor; hardware/software trips remain separate. */
    tuning_open_voltage += (peak < out->current_limit_a ? 4.0f : -8.0f) * input->dt_s;
    cap = m->config.modulation_limit * input->bus_voltage_v * 0.577350269f;
    if (cap > out->d_voltage_v) cap = out->d_voltage_v;
    if (tuning_open_voltage > cap) tuning_open_voltage = cap;
    if (tuning_open_voltage < 0.0f) tuning_open_voltage = 0.0f;
    board_sincos(out->d_angle_rad, &s, &c);
    va = tuning_open_voltage * c;
    vb = -0.5f * va + 0.866025404f * tuning_open_voltage * s;
    vc = -0.5f * va - 0.866025404f * tuning_open_voltage * s;
    hi = va > vb ? va : vb; if (vc > hi) hi = vc;
    lo = va < vb ? va : vb; if (vc < lo) lo = vc;
    mid = 0.5f * (hi + lo);
    write_pwm(m->port.context, 0.5f + (va-mid)/input->bus_voltage_v,
        0.5f + (vb-mid)/input->bus_voltage_v, 0.5f + (vc-mid)/input->bus_voltage_v);
    if (!m->output_enabled) {
        if (!enable_pwm(m->port.context, true)) { job_abort(MOTOR_REASON_DRIVER); return; }
        m->output_enabled = true;
    }
    m->telemetry.phase_a_a = input->phase_current_a[0];
    m->telemetry.phase_b_a = input->phase_current_a[1];
    m->telemetry.phase_c_a = input->phase_current_a[2];
    m->telemetry.bus_voltage_v = input->bus_voltage_v;
    m->telemetry.d_voltage_v = tuning_open_voltage; m->telemetry.q_voltage_v = 0.0f;
    /* During identification this dq frame is the commanded excitation frame,
     * because the actual commutation offset has not yet been accepted. */
    m->telemetry.d_current_a = input->phase_current_a[0] * c +
        (input->phase_current_a[1] - input->phase_current_a[2]) * 0.577350269f * s;
    m->telemetry.q_current_a = -input->phase_current_a[0] * s +
        (input->phase_current_a[1] - input->phase_current_a[2]) * 0.577350269f * c;
    m->telemetry.electrical_angle_rad = out->d_angle_rad;
    m->telemetry.mechanical_angle_rad = fmodf(m->config.encoder_direction * input->raw_angle_rad + FOC_TWO_PI, FOC_TWO_PI);
    m->telemetry.mechanical_speed_rad_s = m->config.encoder_direction * input->raw_speed_rad_s;
    m->telemetry.duty_a = (float)((TIM_TypeDef *)m->port.context)->CCR1 / BOARD_PWM_PERIOD_TICKS;
    m->telemetry.duty_b = (float)((TIM_TypeDef *)m->port.context)->CCR2 / BOARD_PWM_PERIOD_TICKS;
    m->telemetry.duty_c = (float)((TIM_TypeDef *)m->port.context)->CCR3 / BOARD_PWM_PERIOD_TICKS;
}

/* One accepted 20kHz ADC batch. The engine consumes fresh encoder events and
 * all raw current samples; SPI, Flash, serialization and USB stay in tasks. */
static void tuning_isr_step(void)
{
    foc_motor_t *m = &g_motors[0];
    motor_mailbox_t *box = &mailboxes[0];
    motor_tuning_input_t input;
    const motor_tuning_output_t *output;
    const motor_tuning_status_t *status;
    foc_sample_t sample;
    bool fresh = box->encoder_pending;
    uint32_t now_us = tuning_now_us();
    sample.phase_b_adc = current_adc[0][0]; sample.phase_c_adc = current_adc[0][1];
    sample.bus_voltage_v = (float)regular_adc[BOARD_BUS_ADC_INDEX] * (BOARD_ADC_REFERENCE_V * BOARD_BUS_DIVIDER / 4095.0f);
    sample.driver_fault = board_fault;
    if (board_fault) { foc_latch_fault(m, FOC_FAULT_DRIVER); job_abort(MOTOR_REASON_DRIVER); return; }
    if (!bus_ready || !ident_bus_valid(sample.bus_voltage_v)) {
        foc_latch_fault(m, FOC_FAULT_BUS); job_abort(MOTOR_REASON_BUS); return;
    }
    if (sample.phase_b_adc == 0U || sample.phase_c_adc == 0U ||
        sample.phase_b_adc >= m->config.adc_max_count || sample.phase_c_adc >= m->config.adc_max_count) {
        foc_latch_fault(m, FOC_FAULT_ADC); job_abort(MOTOR_REASON_ADC); return;
    }
    if (fresh) {
        (void)foc_update_encoder(m, box->angle, box->speed);
        box->encoder_pending = false; tuning_encoder_us = now_us;
    }
    if (m->faults != 0U) {
        job_abort((m->faults & FOC_FAULT_ENCODER) != 0U ? MOTOR_REASON_FEEDBACK : MOTOR_REASON_DRIVER); return;
    }
    if (!m->current_calibrated) {
        active_job.stage = MOTOR_STAGE_CALIBRATE;
        if (m->state == FOC_STOPPED && !foc_calibrate_current(m)) { job_abort(MOTOR_REASON_CONFIG); return; }
        foc_step(m, &sample);
        active_job.progress=(uint8_t)(1U+8U*m->calibration_count/m->config.calibration_samples);
        if(m->current_calibrated) tuning_wait_encoder_us=now_us;
        if (m->faults != 0U) job_abort(MOTOR_REASON_ADC);
        return;
    }
    memset(&input, 0, sizeof(input));
    input.now_us = now_us; input.dt_s = BOARD_CURRENT_PERIOD_S;
    input.encoder_sample_us = tuning_encoder_us; input.encoder_fresh = fresh;
    input.raw_angle_rad = box->angle; input.raw_speed_rad_s = box->speed;
    input.phase_current_a[1] = ((float)sample.phase_b_adc - m->offset_b) * m->config.current_amp_per_count;
    input.phase_current_a[2] = ((float)sample.phase_c_adc - m->offset_c) * m->config.current_amp_per_count;
    input.phase_current_a[0] = -input.phase_current_a[1] - input.phase_current_a[2];
    if (!board_finite(input.phase_current_a[0]) || !board_finite(input.phase_current_a[1]) ||
        !board_finite(input.phase_current_a[2])) {
        foc_latch_fault(m, FOC_FAULT_NUMERIC); job_abort(MOTOR_REASON_NUMERIC); return;
    }
    input.bus_voltage_v = sample.bus_voltage_v;
    input.adc_valid = HAL_GetTick() - last_bus_tick <= 2U;
    input.fault = m->faults != 0U;
    input.host_lease_ok = identify_only || HAL_GetTick() - job_lease_tick <= 2000U;
    input.tracking_valid = m->current_calibrated && m->faults == 0U;
    input.saturated = m->telemetry.saturation_count != tuning_saturation_count;
    tuning_saturation_count = m->telemetry.saturation_count;
    if (!tuning_started) {
        motor_tuning_config_t cfg;
        const foc_config_t *original = &job_original.config[0];
        if (!fresh) {
            uint32_t timeout=(uint32_t)(original->encoder_timeout_ticks*original->current_period_s*1000000.0f);
            if(timeout>10000U) timeout=10000U;
            if(now_us-tuning_wait_encoder_us>timeout) job_abort(MOTOR_REASON_FEEDBACK);
            else { foc_step(m, &sample); if(m->faults) job_abort(MOTOR_REASON_FEEDBACK); }
            return;
        }
        memset(&cfg, 0, sizeof(cfg));
        cfg.motor = 0U; cfg.identify_only = identify_only;
        cfg.original_pole_pairs = original->pole_pairs; cfg.original_direction = original->encoder_direction;
        cfg.original_offset_rad = job_original.offset[0]; cfg.original_offset_valid = job_original.aligned[0];
        cfg.align_current_a = original->alignment_current_a; cfg.align_voltage_v = original->alignment_voltage_v;
        cfg.current_limit_a = original->current_limit_a; cfg.current_trip_a = original->overcurrent_a;
        cfg.speed_limit_rad_s = original->speed_limit_rad_s;
        cfg.bus_min_v = original->bus_min_v; cfg.bus_max_v = original->bus_max_v;
        cfg.modulation_voltage_v = original->modulation_limit * sample.bus_voltage_v * 0.577350269f;
        cfg.encoder_timeout_us = (uint32_t)(original->encoder_timeout_ticks * original->current_period_s * 1000000.0f);
        (void)motor_tuning_start(&tuning, &cfg, &input);
        tuning_started = true; tuning_open_voltage = 0.0f;
    } else motor_tuning_step(&tuning, &input);
    status = motor_tuning_get_status(&tuning);
    {
        static const uint8_t phases[] = {MOTOR_STAGE_PRECHECK, MOTOR_STAGE_IDENTIFY,
            MOTOR_STAGE_HOLD, MOTOR_STAGE_SCAN, MOTOR_STAGE_VERIFY, MOTOR_STAGE_COMMIT};
        unsigned phase = (unsigned)status->phase;
        if (phase < sizeof(phases)) active_job.stage = phases[phase];
    }
    active_job.candidate_index = status->candidate;
    active_job.progress = status->progress_pct;
    if (status->state == MOTOR_TUNING_FAILED || status->state == MOTOR_TUNING_CANCELLED) {
        if (status->reason == MOTOR_TUNING_OVERCURRENT) foc_latch_fault(m, FOC_FAULT_OVERCURRENT);
        else if (status->reason == MOTOR_TUNING_STALE) foc_latch_fault(m, FOC_FAULT_ENCODER);
        else if (status->reason == MOTOR_TUNING_HARDWARE_FAULT) foc_latch_fault(m, FOC_FAULT_DRIVER);
        job_abort(tuning_reason(status->reason)); return;
    }
    if (status->state == MOTOR_TUNING_COMMIT_READY) {
        foc_stop(m);
        active_job.stage = MOTOR_STAGE_COMMIT;
        return; /* Full candidate validation/commit belongs to the service task. */
    }
    output = motor_tuning_get_output(&tuning);
    if (output->mode == MOTOR_TUNING_OPEN_D) tuning_open_output(m, output, &input);
    else if (output->mode == MOTOR_TUNING_CLOSED_POSITION) {
        if (output->reset_controller) {
            foc_config_t cfg = job_original.config[0];
            foc_stop(m);
            cfg.pole_pairs = output->pole_pairs; cfg.encoder_direction = output->direction;
            cfg.current_limit_a = output->current_limit_a; cfg.speed_limit_rad_s = output->speed_limit_rad_s;
            if (cfg.alignment_current_a > cfg.current_limit_a) cfg.alignment_current_a = cfg.current_limit_a;
            /* Tuning exclusively uses the encoder. Suspend the observer and
             * its unused startup limits in this temporary reduced-limit
             * config; commit/abort restores the entire original feedback. */
            foc_feedback_default_config(&cfg.feedback);
            if (!foc_apply_config(m, &cfg)) { job_abort(MOTOR_REASON_CONFIG); return; }
            m->electrical_offset_rad = output->offset_rad; m->aligned = true;
            if (fresh) (void)foc_update_encoder(m, box->angle, box->speed);
        }
        if (!foc_set_position(m, output->position_target_rad)) { job_abort(MOTOR_REASON_CONFIG); return; }
        if (m->state == FOC_STOPPED && m->encoder_valid && !foc_start(m)) { job_abort(MOTOR_REASON_CONFIG); return; }
        foc_step(m, &sample);
        if (m->faults != 0U) job_abort((m->faults & FOC_FAULT_OVERCURRENT) != 0U ? MOTOR_REASON_OVERCURRENT : MOTOR_REASON_DRIVER);
    } else foc_stop(m);
}

static void tuning_commit_result(void)
{
    const motor_tuning_result_t *result = motor_tuning_get_result(&tuning);
    foc_motor_t candidate;
    uint32_t i, mask;
    bool changed;
    memset(&candidate, 0, sizeof(candidate));
    candidate.config = job_original.config[0];
    candidate.config.pole_pairs = result->pole_pairs;
    candidate.config.encoder_direction = result->direction;
    candidate.electrical_offset_rad = result->best_offset_rad;
    candidate.aligned = true;
    if (!board_config_valid(&candidate, job_original.filter)) {
        mask=lock(); job_abort(MOTOR_REASON_CONFIG); unlock(mask); return;
    }
    mask=lock();
    if (!job_busy() || active_job.stage != MOTOR_STAGE_COMMIT) { unlock(mask); return; }
    for (i=0U; i<BOARD_MOTOR_COUNT; ++i) {
        if (board_fault || g_motors[i].faults != 0U || g_motors[i].output_enabled) {
            job_abort(MOTOR_REASON_DRIVER); unlock(mask); return;
        }
    }
    changed = result->pole_pairs != job_original.config[0].pole_pairs ||
        result->direction != job_original.config[0].encoder_direction ||
        result->best_offset_rad != job_original.offset[0] || !job_original.aligned[0];
    config_restore(&job_original, false);
    g_motors[0].config = candidate.config;
    g_motors[0].electrical_offset_rad = result->best_offset_rad;
    g_motors[0].aligned = true;
    if (changed) ++config_revision;
    job_irreversible = true;
    active_job.result_flags |= MOTOR_RESULT_RAM | MOTOR_RESULT_VALID;
    ident.result_pp = result->estimated_pole_pairs; ident.result_offset = result->best_offset_rad;
    ident.reason = MOTOR_IDENT_REASON_NONE; ident.state = MOTOR_IDENT_DONE;
    if ((job_flags & 1U) != 0U) active_job.stage = MOTOR_STAGE_SAVE;
    else job_finish(MOTOR_JOB_SUCCEEDED, MOTOR_REASON_NONE);
    unlock(mask);
}

static float max_metric(float a, float b) { return a > b ? a : b; }
uint8_t motor_board_job_result(uint32_t boot_id, uint32_t request_id, motor_job_result_t *result)
{
    uint32_t mask = lock();
    uint8_t code = job_identity(boot_id, request_id);
    if (result == NULL) code = MOTOR_JOB_BAD_VALUE;
    if (active_job.kind != MOTOR_JOB_TUNE) code = MOTOR_JOB_NOT_FOUND;
    if (code == MOTOR_JOB_OK) {
        const motor_tuning_result_t *r = &tuning.result;
        const motor_tuning_candidate_t *v = &r->verification;
        memset(result, 0, sizeof(*result));
        result->old_pole_pairs = job_original.config[0].pole_pairs;
        result->old_direction = job_original.config[0].encoder_direction;
        result->old_offset = job_original.offset[0]; result->old_valid = job_original.aligned[0] ? 1U : 0U;
        result->pole_pairs = r->pole_pairs; result->direction = r->direction;
        result->offset = r->best_offset_rad; result->estimated_pole_pairs = r->estimated_pole_pairs;
        result->valid = (active_job.result_flags & MOTOR_RESULT_VALID) != 0U;
        result->candidate_count = identify_only ? 0U : MOTOR_JOB_CANDIDATES;
        result->error_rms = max_metric(v->positive.error_rms_rad, v->negative.error_rms_rad);
        result->speed_rms = max_metric(v->positive.speed_rms_rad_s, v->negative.speed_rms_rad_s);
        result->current_rms = max_metric(v->positive.current_rms_a, v->negative.current_rms_a);
        result->peak_current = max_metric(v->positive.peak_current_a, v->negative.peak_current_a);
        result->samples = v->positive.current_samples + v->negative.current_samples;
    }
    unlock(mask); return code;
}

uint8_t motor_board_job_candidate(uint32_t boot_id, uint32_t request_id,
    uint8_t index, motor_job_candidate_t *candidate)
{
    uint32_t mask = lock();
    uint8_t code = job_identity(boot_id, request_id);
    if (candidate == NULL || index >= MOTOR_JOB_CANDIDATES) code = MOTOR_JOB_BAD_VALUE;
    else if (active_job.kind != MOTOR_JOB_TUNE || identify_only) code = MOTOR_JOB_NOT_FOUND;
    if (code == MOTOR_JOB_OK) {
        const motor_tuning_candidate_t *c = &tuning.result.candidates[index];
        memset(candidate, 0, sizeof(*candidate));
        candidate->index = index; candidate->valid = c->valid ? 1U : 0U; candidate->offset = c->offset_rad;
        candidate->samples = c->positive.current_samples + c->negative.current_samples;
        candidate->reason = c->valid || candidate->samples == 0U ? MOTOR_REASON_NONE : MOTOR_REASON_CONVERGENCE;
        candidate->error_rms = max_metric(c->positive.error_rms_rad, c->negative.error_rms_rad);
        candidate->speed_rms = max_metric(c->positive.speed_rms_rad_s, c->negative.speed_rms_rad_s);
        candidate->current_rms = max_metric(c->positive.current_rms_a, c->negative.current_rms_a);
        candidate->peak_current = max_metric(c->positive.peak_current_a, c->negative.peak_current_a);
        candidate->saturation_ratio = max_metric(c->positive.saturation_ratio, c->negative.saturation_ratio);
        candidate->elapsed_ms = (uint32_t)((c->positive.elapsed_s + c->negative.elapsed_s) * 1000.0f);
    }
    unlock(mask); return code;
}

static motor_config_store_t config_store(void)
{
    motor_config_store_t store;
    const float hardware[] = {BOARD_CURRENT_PERIOD_S, BOARD_ADC_REFERENCE_V,
        BOARD_SHUNT_OHM, BOARD_CURRENT_GAIN, BOARD_BUS_DIVIDER};
    const uint8_t *bytes = (const uint8_t *)hardware;
    uint32_t i, signature = 2166136261UL;
    /* FNV-1a fingerprints the compiled analog/timing identity, separate from
     * mutable saved scaling. Changing this identity rejects stale records. */
    for (i = 0U; i < sizeof(hardware); ++i) signature = (signature ^ bytes[i]) * 16777619UL;
    signature = (signature ^ BOARD_PWM_PERIOD_TICKS) * 16777619UL;
    signature = (signature ^ BOARD_PWM_TRIGGER_TICKS) * 16777619UL;
    store.backend = motor_flash_backend();
    store.schema = MOTOR_CONFIG_JOURNAL_SCHEMA;
    store.board_signature = signature;
    store.axis_count = BOARD_MOTOR_COUNT;
    return store;
}

static bool config_payload_valid(void *context, const uint8_t *payload, uint16_t length)
{
    board_config_snapshot_t candidate;
    (void)context;
    return config_decode(payload, length, &candidate);
}

static void config_boot_load(void)
{
    motor_config_store_t store = config_store();
    motor_config_store_info_t info;
    board_config_snapshot_t candidate;
    uint16_t length = 0U;
    motor_config_store_result_t result = motor_config_store_load(&store,
        saved_payload, sizeof(saved_payload), &length, config_payload_valid, NULL, &info);
    saved_exists = false; saved_revision_valid = false;
    config_revision = 1U;
    boot_load_result = (uint8_t)result;
    if (result == MOTOR_CONFIG_STORE_OK && config_decode(saved_payload, length, &candidate)) {
        config_restore(&candidate, true);
        (void)config_encode(saved_payload);
        saved_exists = true; saved_revision_valid = true;
        saved_generation = info.generation; saved_revision = config_revision;
        if (info.fallback) boot_load_result = 9U; /* valid older record, skipped damaged entries */
    }
}

/* Called only by the SPI service task, between transactions. MOE/AOE are
 * disabled; EN_GATE is kept powered so driver configuration is not lost.
 * All HAL waits run with interrupts enabled, outside the short board lock. */
static bool maintenance_enter(void)
{
    uint32_t i, mask = lock();
    bool healthy = !board_fault;
    for (i = 0U; i < BOARD_MOTOR_COUNT; ++i)
        if (g_motors[i].faults != 0U || g_motors[i].state != FOC_STOPPED ||
            g_motors[i].output_enabled) healthy = false;
    maintenance = true;
    job_irreversible = true;
    for (i = 0U; i < BOARD_MOTOR_COUNT; ++i) foc_stop(&g_motors[i]);
    MODIFY_REG(TIM1->CR2, TIM_CR2_MMS, TIM_TRGO_RESET);
    unlock(mask);
    /* Evaluate every stop even if one failed, leaving all sources quiescent. */
    {
        HAL_StatusTypeDef a = HAL_ADCEx_InjectedStop_IT(&hadc1);
        HAL_StatusTypeDef b = HAL_ADCEx_InjectedStop_IT(&hadc3);
        HAL_StatusTypeDef c = HAL_ADC_Stop_DMA(&hadc2);
        return healthy && a == HAL_OK && b == HAL_OK && c == HAL_OK;
    }
}

static bool maintenance_exit(void)
{
    uint32_t i, mask;
    bool ok;
    HAL_StatusTypeDef a = HAL_ADC_Start_DMA(&hadc2, (uint32_t *)regular_adc, BOARD_REGULAR_ADC_COUNT);
    HAL_StatusTypeDef b = HAL_ADCEx_InjectedStart_IT(&hadc1);
    HAL_StatusTypeDef c = HAL_ADCEx_InjectedStart_IT(&hadc3);
    ok = a == HAL_OK && b == HAL_OK && c == HAL_OK;
    __HAL_DMA_DISABLE_IT(hadc2.DMA_Handle, DMA_IT_HT);
    mask = lock();
    ok = ok && !board_fault;
    bus_ready = false; adc_ready_mask = 0U; adc_cycle_valid = false;
    for (i = 0U; i < BOARD_MOTOR_COUNT; ++i) {
        mailboxes[i].encoder_pending = false; mailboxes[i].command_pending = false;
        g_motors[i].encoder_valid = false; g_motors[i].encoder_updated = false;
        service_seen[i] = false;
    }
    last_adc_tick = HAL_GetTick(); last_bus_tick = last_adc_tick;
    job_lease_tick = last_adc_tick;
    maintenance = false;
    if (ok) MODIFY_REG(TIM1->CR2, TIM_CR2_MMS, TIM_TRGO_OC4REF);
    else board_fault_set(BOARD_FAULT_BIT_ADC);
    unlock(mask);
    return ok;
}

static void board_job_service(void)
{
    motor_config_store_t store;
    motor_config_store_info_t info;
    motor_config_store_result_t result;
    board_config_snapshot_t candidate;
    uint8_t payload[CONFIG_PAYLOAD_LENGTH];
    uint16_t length = 0U;
    uint32_t i, mask;
    bool recovered, changed;
    uint8_t desired[CONFIG_PAYLOAD_LENGTH];
    if (!job_busy()) return;
    if (board_fault && !job_irreversible) {
        mask = lock(); job_abort(MOTOR_REASON_DRIVER); unlock(mask); return;
    }
    if (active_job.kind == MOTOR_JOB_TUNE && active_job.stage == MOTOR_STAGE_COMMIT) {
        tuning_commit_result(); return;
    }
    if (active_job.kind == MOTOR_JOB_TUNE && active_job.stage != MOTOR_STAGE_SAVE) {
        if ((!identify_only && HAL_GetTick() - job_lease_tick > 2000U) || HAL_GetTick() - job_started_tick > 120000U) {
            mask = lock(); job_abort(!identify_only && HAL_GetTick() - job_lease_tick > 2000U ?
                MOTOR_REASON_HOST_TIMEOUT : MOTOR_REASON_TIMEOUT); unlock(mask);
        }
        return; /* real-time tuning progresses only on accepted ADC batches */
    }
    /* Give the accepted response a transmission opportunity. USB may still
     * pause during F405 single-bank operations; clients query, never resend. */
    if (HAL_GetTick() - job_started_tick < 20U) return;
    /* A fault may have appeared after acceptance but before the service task
     * received its turn. Never erase or apply a queued configuration then. */
    mask = lock();
    for (i = 0U; i < BOARD_MOTOR_COUNT; ++i) {
        if (board_fault || g_motors[i].faults != 0U || g_motors[i].state != FOC_STOPPED || g_motors[i].output_enabled) {
            if (!job_irreversible) job_abort(MOTOR_REASON_DRIVER);
            else job_finish(MOTOR_JOB_FAILED, MOTOR_REASON_DRIVER);
            unlock(mask); return;
        }
    }
    unlock(mask);
    store = config_store();
    if (active_job.kind == MOTOR_JOB_SAVE || active_job.stage == MOTOR_STAGE_SAVE) {
        mask = lock();
        active_job.stage = MOTOR_STAGE_SAVE;
        config_snapshot(&candidate);
        unlock(mask);
        length = config_encode_from(&candidate, payload);
        if (!config_payload_valid(NULL, payload, length)) {
            mask = lock(); job_finish(MOTOR_JOB_FAILED, MOTOR_REASON_CONFIG); unlock(mask); return;
        }
        if (!maintenance_enter()) {
            (void)maintenance_exit();
            mask = lock(); job_finish(MOTOR_JOB_FAILED, MOTOR_REASON_RECOVERY); unlock(mask); return;
        }
        result = motor_config_store_save(&store, payload, length, config_payload_valid, NULL, &info);
        if (result == MOTOR_CONFIG_STORE_OK || result == MOTOR_CONFIG_STORE_UNCHANGED) {
            memcpy(saved_payload, payload, length);
            saved_exists = true; saved_revision_valid = true;
            saved_revision = config_revision; saved_generation = info.generation;
            active_job.result_flags |= MOTOR_RESULT_FLASH;
            if (result == MOTOR_CONFIG_STORE_UNCHANGED) active_job.result_flags |= MOTOR_RESULT_UNCHANGED;
        }
        last_save_result = (uint8_t)result;
        recovered = maintenance_exit();
        mask = lock();
        job_finish(recovered && (result == MOTOR_CONFIG_STORE_OK || result == MOTOR_CONFIG_STORE_UNCHANGED) ?
            MOTOR_JOB_SUCCEEDED : MOTOR_JOB_FAILED, !recovered ? MOTOR_REASON_RECOVERY :
            (result == MOTOR_CONFIG_STORE_OK || result == MOTOR_CONFIG_STORE_UNCHANGED) ? MOTOR_REASON_NONE : MOTOR_REASON_FLASH);
        unlock(mask);
        return;
    }
    if (active_job.kind == MOTOR_JOB_LOAD) {
        result = motor_config_store_load(&store, payload, sizeof(payload), &length,
            config_payload_valid, NULL, &info);
        if (result != MOTOR_CONFIG_STORE_OK || !config_decode(payload, length, &candidate)) {
            mask = lock(); job_finish(MOTOR_JOB_FAILED, result == MOTOR_CONFIG_STORE_EMPTY ?
                MOTOR_REASON_EMPTY : MOTOR_REASON_CONFIG); unlock(mask); return;
        }
    } else {
        candidate.filter = 0.2f;
        for (i = 0U; i < BOARD_MOTOR_COUNT; ++i) {
            board_default_config(i, &candidate.config[i]);
            candidate.offset[i] = 0.0f; candidate.aligned[i] = false;
        }
    }
    (void)config_encode_from(&candidate, desired);
    (void)config_encode(payload);
    changed = memcmp(payload, desired, CONFIG_PAYLOAD_LENGTH) != 0;
    mask = lock();
    for (i = 0U; i < BOARD_MOTOR_COUNT; ++i) {
        if (board_fault || g_motors[i].faults != 0U ||
            g_motors[i].state != FOC_STOPPED || g_motors[i].output_enabled) {
            job_abort(MOTOR_REASON_DRIVER); unlock(mask); return;
        }
    }
    job_irreversible = true;
    active_job.stage = MOTOR_STAGE_COMMIT;
    config_restore(&candidate, true);
    if (changed) ++config_revision;
    else active_job.result_flags |= MOTOR_RESULT_UNCHANGED;
    active_job.result_flags |= MOTOR_RESULT_RAM;
    if (active_job.kind == MOTOR_JOB_LOAD) {
        memcpy(saved_payload, desired, CONFIG_PAYLOAD_LENGTH);
        saved_exists = true; saved_revision_valid = true;
        saved_revision = config_revision; saved_generation = info.generation;
    }
    job_finish(MOTOR_JOB_SUCCEEDED, MOTOR_REASON_NONE);
    unlock(mask);
}

void motor_board_service(void)
{
    static uint32_t driver_tick;
    static uint8_t driver_fault_streak;
    /* 测速用实际主频：直接读 RCC，不依赖 SystemCoreClock 变量（后者一旦没被
     * SystemCoreClockUpdate 刷新就停在 16 MHz，会把窗口判据和转速标定一起带偏）。 */
    static uint32_t core_hz;
    uint32_t i, now_tick, mask;
    bool sample_expired;
    if (!board_ready || maintenance) return;
    /* A debugger may restore the trace-control registers when it detaches.
     * Re-arm the timebase only when the hardware gates are down. */
    if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) || !(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk)) {
        uint32_t enabled;
        mask=lock();
        enabled = TIM1->BDTR;
#if BOARD_MOTOR_COUNT == 2U
        enabled |= TIM8->BDTR;
#endif
        if (electrical_running() || (enabled & (TIM_BDTR_MOE | TIM_BDTR_AOE))) {
            board_fault_set(BOARD_FAULT_BIT_DEADLINE);
            unlock(mask);
            return;
        }
        memset(service_seen,0,sizeof(service_seen));
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        unlock(mask);
    }
    mask=lock();(void)feedback_busy();unlock(mask);
    board_job_service();
    /* Snapshot time and ISR timestamps together: a newer ISR tick must not
     * underflow an older unsigned task timestamp and trip a false timeout. */
    mask = lock();
    now_tick = HAL_GetTick();
    sample_expired = now_tick - last_adc_tick > 2U || now_tick - last_bus_tick > 2U;
    unlock(mask);
    if (sample_expired) board_fault_set(BOARD_FAULT_BIT_SAMPLE);
    if (board_fault) return;
    if (core_hz == 0U) core_hz = HAL_RCC_GetHCLKFreq();
    /* All SPI transactions, including gate status reads, run in this task. */
    for (i = 0U; i < BOARD_MOTOR_COUNT; ++i) {
        float angle;
        uint32_t read_cycle = DWT->CYCCNT;
        if(g_motors[i].config.feedback.source==FOC_FEEDBACK_SENSORLESS) continue;
        if (motor_encoder_read(&encoders[i], &angle)) {
            uint32_t elapsed = read_cycle - encoder_service[i].cycle;
            float delta = angle - encoder_service[i].angle;
            uint32_t publish_mask;
            /* A successful HAL return after long preemption is not a fresh
             * sample. Keep each axis's previous valid timestamp unchanged. */
            if (DWT->CYCCNT - read_cycle > core_hz/1000U) {
                ++encoder_service[i].rejected_reads;
                continue;
            }
            if (delta > FOC_PI) delta -= FOC_TWO_PI;
            if (delta < -FOC_PI) delta += FOC_TWO_PI;
            publish_mask = lock();
            if (board_fault || maintenance) { unlock(publish_mask); return; }
            /* Reject parity-valid angle corruption before it can rotate the
             * current frame. Two times the configured speed plus 8 counts
             * leaves margin for quantization and normal speed-loop overshoot. */
            if (service_seen[i] && (g_motors[i].state == FOC_RUNNING ||
                g_motors[i].state == FOC_ALIGNING || g_motors[i].output_enabled) &&
                fabsf(delta) > 2.0f*g_motors[i].config.speed_limit_rad_s*
                    ((float)elapsed/(float)core_hz) + 8.0f*FOC_TWO_PI/16384.0f) {
                ++encoder_service[i].rejected_jumps;
                unlock(publish_mask);
                continue;
            }
            if (service_seen[i] && elapsed != 0U && elapsed <= core_hz/200U) {
                float speed = delta * (float)core_hz / (float)elapsed;
                encoder_service[i].speed += speed_filter_alpha * (speed - encoder_service[i].speed);
            } else encoder_service[i].speed = 0.0f;
            encoder_service[i].angle = angle;
            encoder_service[i].cycle = read_cycle;
            service_seen[i] = true;
            mailboxes[i].angle = angle;
            mailboxes[i].speed = encoder_service[i].speed;
            mailboxes[i].encoder_pending = true;
            unlock(publish_mask);
        }
    }
    if (now_tick - driver_tick >= 10U) {
        bool drivers_ok = true;
        uint8_t failed = 0U;
        driver_tick = now_tick;
        for (i = 0U; i < BOARD_MOTOR_COUNT; ++i) {
            /* Query every axis: short-circuiting would leave the second
             * driver's status registers stale and misattribute faults. */
            if (!motor_driver_status(&drivers[i])) {
                drivers_ok = false;
                failed = (uint8_t)i;
            }
        }
        if (!drivers_ok) {
            /* 去抖：DRV8301 状态经共享 SPI 读取，PWM 开关噪声偶发单次事务失败
             * 不应等同真实故障（实测单次读失败即锁存，会让闭环运行随机停机）。
             * 真实故障会持续存在，3 次连续失败（约 30 ms）内必定命中；
             * 期间 DRV8301 自身已按硬件保护关断栅极，安全性不受影响。 */
            if (++driver_fault_streak >= 3U) {
                driver_fault_streak = 0U;
                /* Capture the failing axis's latched registers. */
                g_driver_fault_status1 = drivers[failed].status1;
                g_driver_fault_status2 = drivers[failed].status2;
                board_fault_set(BOARD_FAULT_BIT_DRIVER);
            }
        } else {
            driver_fault_streak = 0U;
        }
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc)
{
    if (!maintenance && adc->Instance == ADC2) {
        last_bus_tick = HAL_GetTick();
        bus_ready = true;
    }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc)
{
    (void)adc;
    board_fault_set(BOARD_FAULT_BIT_ADC);
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *adc)
{
    uint32_t i, cycle = DWT->CYCCNT;
    uint8_t bit;
    if (!board_ready || maintenance) return;
    if (adc->Instance == ADC1) {
        bit = 1U;
        current_adc[0][0] = (uint16_t)adc->Instance->JDR1;
#if BOARD_MOTOR_COUNT == 2U
        current_adc[1][0] = (uint16_t)adc->Instance->JDR2;
#endif
    } else if (adc->Instance == ADC3) {
        bit = 2U;
        current_adc[0][1] = (uint16_t)adc->Instance->JDR1;
#if BOARD_MOTOR_COUNT == 2U
        current_adc[1][1] = (uint16_t)adc->Instance->JDR2;
#endif
    } else return;
    /* Both ADCs have equal-length injected sequences on the same trigger.
     * Never mix halves across a long interrupt delay while a bridge is on. */
    if (adc_ready_mask && cycle-adc_pair_cycle > BOARD_PWM_PERIOD_TICKS/2U) {
        adc_ready_mask = 0U;
        if (bridge_active()) { board_fault_set(BOARD_FAULT_BIT_ADC); return; }
    }
    if ((adc_ready_mask & bit) != 0U) {
        /* Re-pair only with gates down. Reusing mixed current samples in a
         * running controller is unsafe even if the next batch succeeds. */
        adc_ready_mask = 0U;
        if (bridge_active() || ++adc_desync_streak >= 10U) {
            board_fault_set(BOARD_FAULT_BIT_ADC);
            return;
        }
    }
    if (!adc_ready_mask) adc_pair_cycle = cycle;
    adc_ready_mask |= bit;
    if (adc_ready_mask != 3U) return;
    adc_ready_mask = 0U;
    adc_desync_streak = 0U;
    if (adc_cycle_valid && bridge_active()) {
        uint32_t elapsed = cycle-adc_last_cycle;
        if (elapsed < 2U*BOARD_PWM_PERIOD_TICKS-BOARD_PWM_PERIOD_TICKS/5U ||
            elapsed > 2U*BOARD_PWM_PERIOD_TICKS+BOARD_PWM_PERIOD_TICKS/5U) {
            board_fault_set(BOARD_FAULT_BIT_SAMPLE);
            return;
        }
    }
    adc_last_cycle = cycle;
    adc_cycle_valid = true;
    for(i=0U;i<BOARD_MOTOR_COUNT;++i) {
        pwm_sample_window[i].cycle=DWT->CYCCNT;
        pwm_sample_window[i].counter=pwm_timers[i]->CNT;
        pwm_sample_window[i].down=(pwm_timers[i]->CR1&TIM_CR1_DIR)!=0U;
        pwm_sample_window[i].active=true;
    }
    if (HAL_GetTick() - last_bus_tick > 2U) board_fault_set(BOARD_FAULT_BIT_BUS_STALE);
    last_adc_tick = HAL_GetTick();
    ++g_current_sample_count;
#if BOARD_NFAULT_MONITOR
    if (HAL_GPIO_ReadPin(DRV8301_NFAULT_GPIO_Port, DRV8301_NFAULT_Pin) == GPIO_PIN_RESET)
        board_fault_set(BOARD_FAULT_BIT_NFAULT);
#endif
    if (electrical_running()) {
        electrical_step();
        for(i=0U;i<BOARD_MOTOR_COUNT;++i) pwm_sample_window[i].active=false;
        return;
    }
    if (job_busy() && active_job.kind == MOTOR_JOB_TUNE &&
        active_job.stage != MOTOR_STAGE_SAVE && active_job.stage != MOTOR_STAGE_COMMIT) {
        tuning_isr_step();
        for(i=0U;i<BOARD_MOTOR_COUNT;++i) pwm_sample_window[i].active=false;
        return;
    }
    runtime_gains_apply();
    for (i = 0U; i < BOARD_MOTOR_COUNT; ++i) {
        foc_sample_t sample;
        uint32_t axis_started=DWT->CYCCNT, elapsed;
        uint32_t previous_faults=g_motors[i].faults;
        float previous_target=g_motors[i].target;
        bool was_aligned = g_motors[i].aligned;
        float previous_offset = g_motors[i].electrical_offset_rad;
        motor_mailbox_t *box = &mailboxes[i];
        bool axis_command=box->command_pending;
        if (box->encoder_pending) {
            (void)foc_update_encoder(&g_motors[i], box->angle, box->speed);
            box->encoder_pending = false;
        }
        if (board_fault) foc_latch_fault(&g_motors[i], FOC_FAULT_DRIVER);
        if (box->command_pending) {
            box->command_ok = !board_fault && execute_command(&g_motors[i], box->command, box->value);
            ++box->command_count;
            box->command_pending = false;
            isr_command_ran = true;
        }
        sample.phase_b_adc = current_adc[i][0];
        sample.phase_c_adc = current_adc[i][1];
        sample.bus_voltage_v = (float)regular_adc[BOARD_BUS_ADC_INDEX] *
            (BOARD_ADC_REFERENCE_V * BOARD_BUS_DIVIDER / 4095.0f);
        sample.driver_fault = board_fault;
        if(g_motors[i].config.feedback.source!=FOC_FEEDBACK_ENCODER) {
            foc_applied_voltage_t applied;
            pwm_voltage_state[i]=motor_pwm_feedback_sample(&pwm_feedback[i],
                (pwm_timers[i]->BDTR&TIM_BDTR_MOE)!=0U,sample.bus_voltage_v,
                g_current_sample_count,pwm_sample_window[i].cycle,BOARD_PWM_PERIOD_TICKS,&pwm_voltage[i]);
            applied.alpha_v=pwm_voltage[i].alpha_v;applied.beta_v=pwm_voltage[i].beta_v;
            applied.saturated=pwm_voltage[i].saturated;
            applied.epoch=g_current_sample_count;
            applied.state=pwm_voltage_state[i]==MOTOR_PWM_VALID?FOC_VOLTAGE_VALID:
                pwm_voltage_state[i]==MOTOR_PWM_WARMUP?FOC_VOLTAGE_WARMUP:FOC_VOLTAGE_INVALID;
            foc_feed_applied_voltage(&g_motors[i],&applied);
            if(applied.state==FOC_VOLTAGE_INVALID && g_motors[i].output_enabled) {
                board_fault_set(BOARD_FAULT_BIT_SAMPLE);sample.driver_fault=true;
            }
        }
        if (bus_ready) foc_step(&g_motors[i], &sample);
        if (!previous_faults && g_motors[i].faults && !g_axis_first_fault[i].faults) {
            volatile motor_axis_fault_snapshot_t *f=&g_axis_first_fault[i];
            f->sample_count=g_current_sample_count;
            f->raw_b=current_adc[i][0]; f->raw_c=current_adc[i][1];
            f->offset_b=g_motors[i].offset_b; f->offset_c=g_motors[i].offset_c;
            f->amp_per_count=g_motors[i].config.current_amp_per_count;
            f->encoder_response=encoders[i].last_raw_response;
            f->encoder_diagnostic=encoders[i].diagnostic_flags;
            f->angle_rad=g_motors[i].telemetry.mechanical_angle_rad;
            f->speed_rad_s=g_motors[i].telemetry.mechanical_speed_rad_s;
            f->target=previous_target;
            f->faults=g_motors[i].faults;
        }
        /* ALIGN/fault invalidation changes persisted calibration metadata. */
        if (was_aligned != g_motors[i].aligned || previous_offset != g_motors[i].electrical_offset_rad)
            ++config_revision;
        elapsed=DWT->CYCCNT-axis_started;
        if(elapsed>g_axis_timing[i].max_cycles) g_axis_timing[i].max_cycles=elapsed;
        if(!axis_command && elapsed>g_axis_timing[i].max_steady_cycles)
            g_axis_timing[i].max_steady_cycles=elapsed;
    }
    for(i=0U;i<BOARD_MOTOR_COUNT;++i) pwm_sample_window[i].active=false;
 }

void motor_board_check_deadline(uint32_t irq_start)
{
    uint32_t cycles = DWT->CYCCNT - irq_start;
    bool command_ran = isr_command_ran;

    isr_command_ran = false;
    if (cycles > g_current_isr_max_cycles) g_current_isr_max_cycles = cycles;
    if (!command_ran && (cycles > g_isr_max_cycles_steady))
        g_isr_max_cycles_steady = cycles;
    /* Mailbox work and tuning can run with either axis energized. They must
     * meet the same budget; the CCR guard separately checks the actual UEV. */
    if (board_ready && !maintenance &&
        cycles > (SystemCoreClock / 1000000U) * BOARD_ISR_BUDGET_US) {
        if (!g_board_fault_reason) {
            g_board_deadline_trace[0] = 3U;
            g_board_deadline_trace[5] = cycles;
        }
        board_fault_set(BOARD_FAULT_BIT_DEADLINE);
    }
}
