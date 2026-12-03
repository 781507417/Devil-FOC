#ifndef USER_CODE_FOC_H
#define USER_CODE_FOC_H

#include "algorithm_lib.h"
#include "encoder.h"

#define FOC_SQRT3          (1.73205080756887729353f)
#define FOC_SQRT3_OVER_2   (0.86602540378443864676f)
#define FOC_SQRT3_OVER_3   (0.57735026918962576451f)

/* 编码器安装方向与电机相序的映射，只决定机械角转换为电角度时的符号。
 * 电机转矩方向由 q 轴目标电流的正负决定，不要用此参数当作运行方向命令。 */
typedef enum
{
    DIR_UNKNOWN = 0,
    DIR_CW = -1,
    DIR_CCW = 1
} FOC_DIRECTION;

typedef enum
{
    FOC_UNINITIALIZED = 0, /* 句柄尚未完成初始化 */
    FOC_CAL,               /* PWM 保持安全值，采集电流传感器零偏 */
    FOC_ALIGN,             /* 注入固定 d 轴电压，建立机械零位 */
    FOC_STOP,              /* 栅极关闭，可安全修改目标或重新启动 */
    FOC_RUN,               /* ADC 中断内执行闭环电流控制 */
    FOC_FAULT              /* 故障锁定，PWM 和栅极均关闭 */
} FOC_STATE;

typedef enum
{
    FOC_FAULT_NONE = 0U,
    FOC_FAULT_BAD_CONFIG = (1U << 0),
    FOC_FAULT_ENCODER = (1U << 1),
    FOC_FAULT_OVERCURRENT = (1U << 2),
    FOC_FAULT_BUS_VOLTAGE = (1U << 3)
} FOC_FAULT_FLAGS;

typedef struct
{
    float u_a;
    float u_b;
    float u_c;
    float i_a;
    float i_b;
    float i_c;
    float position;
    float position_zero;
    float position_total;
    float speed;
    int32_t turns;
    float phase_resistance_ohm;
    float torque;
    float voltage_constant;
    uint8_t pole_pairs;
} BLDC_MOTOR;

typedef struct
{
    volatile float expect_i_q;
    volatile float expect_i_d;
    volatile float expect_speed;
    volatile float expect_position;
    PID current_i_q_pid;
    PID current_i_d_pid;
    PID speed_pid;
    PID position_pid;
    uint16_t mode;
} FOC_CTRL_PARAM;

typedef struct
{
    float i_b_adc_zero;
    float i_c_adc_zero;
    uint32_t i_b_adc_sum;
    uint32_t i_c_adc_sum;
    uint32_t index;
    bool valid;
} FOC_CURRENT_CALIBRATION;

typedef void (*FOC_PWM_WRITE_FN)(void *context, uint16_t phase_a,
                                 uint16_t phase_b, uint16_t phase_c);
typedef bool (*FOC_OUTPUT_ENABLE_FN)(void *context, bool enabled);

typedef struct
{
    /* PWM 与电源参数：周期计数应与实际 TIMx ARR 一致。 */
    uint16_t pwm_period_counts; /* PWM 周期计数，单位：计数 */
    float control_period_s;     /* 电流环实际调用周期，单位：s */
    float bus_voltage_v;        /* 直流母线电压，单位：V */
    float modulation_limit;     /* SVPWM 调制度裕量，范围 (0, 1] */

    /* 电流采样参数：滤波系数越大响应越快，同时 ADC 噪声也越明显。 */
    float current_amp_per_count;       /* 每个 ADC 计数对应的相电流，A/count */
    float current_filter_alpha;        /* 一阶低通系数，范围 (0, 1] */
    float over_current_limit_a;        /* 任一相电流绝对值上限，单位：A */
    uint32_t current_calibration_samples; /* 上电零偏校准的 ISR 样本数 */

    /* 转子对齐与编码器安全监控，时间均用电流环样本数表示。 */
    float alignment_voltage_v;       /* 对齐时施加的 d 轴电压，单位：V */
    uint32_t alignment_samples;      /* 对齐持续的 ISR 样本数，0 表示跳过 */
    uint32_t encoder_timeout_ticks;  /* 编码器快照最大允许陈旧样本数 */

    /* d/q 轴共用的并联式 PI 参数。Kp 单位 V/A，Ki 单位 V/(A*s)。 */
    float current_kp;
    float current_ki;
    float current_integral_limit_v; /* 单轴积分输出限幅，单位：V */

    uint8_t pole_pairs;              /* 电机极对数，机械角乘此值得到电角度 */
    FOC_DIRECTION direction;         /* 编码器方向与相序的对应关系 */
    float phase_resistance_ohm;      /* 相电阻，单位：ohm，当前用于电机参数记录 */

    /* 硬件抽象回调使每个电机实例可绑定独立的 TIM、栅极驱动和上下文。 */
    FOC_PWM_WRITE_FN set_pwm;
    FOC_OUTPUT_ENABLE_FN set_output_enabled;
    void *pwm_context;
} FOC_CONFIG;

typedef struct
{
    float i_alpha;
    float i_beta;
    float u_alpha;
    float u_beta;
    float u_d;
    float i_d;
    float u_q;
    float i_q;
    float theta;
    float u_dc;

    uint16_t t_cm_a;
    uint16_t t_cm_b;
    uint16_t t_cm_c;
    uint16_t pwm_max_cnt;

    volatile FOC_STATE state;
    volatile uint32_t fault_flags;
    FOC_DIRECTION dir;

    FOC_CONFIG config;
    FOC_CTRL_PARAM ctrl;
    BLDC_MOTOR motor;
    ENCODER_DATA encoder;
    FOC_CURRENT_CALIBRATION current_calibration;

    ENCODER_SNAPSHOT encoder_cache;
    uint32_t encoder_age_ticks; /* 当前快照距最近一次更新的电流环周期数 */
    uint32_t alignment_counter;
    uint32_t control_tick;
    uint32_t saturation_count;  /* d/q 电压矢量进入限幅区的累计次数 */
    bool encoder_valid;
    bool output_active;
    bool gate_enabled;
} FOC;

/* 载入可运行的单电机默认参数，板级资源回调仍需由 main.c 覆盖。 */
void foc_config_default(FOC_CONFIG *config);
bool foc_init(FOC *foc, const FOC_CONFIG *config);
void motor_param_init(BLDC_MOTOR *motor, uint8_t pole_pairs,
                      float phase_resistance_ohm);

/* 每次同步 ADC 注入转换完成后调用一次；当前工程即 20 kHz 电流环入口。 */
void foc_process_current_sample(FOC *foc, uint16_t phase_b_adc,
                                uint16_t phase_c_adc);

bool foc_start(FOC *foc);
void foc_stop(FOC *foc);
bool foc_start_calibration(FOC *foc);
bool foc_clear_fault(FOC *foc);
bool foc_set_direction(FOC *foc, FOC_DIRECTION direction);
void foc_set_current_targets(FOC *foc, float i_d, float i_q);
bool foc_set_bus_voltage(FOC *foc, float bus_voltage_v);
FOC_STATE foc_get_state(const FOC *foc);

#endif /* USER_CODE_FOC_H */
