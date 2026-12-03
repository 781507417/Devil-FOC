#ifndef DEVIL_PORTABLE_FOC_H
#define DEVIL_PORTABLE_FOC_H

/*
 * ============================================================================
 *  Devil FOC —— 可移植磁场定向控制库 (纯 C99, 无动态内存)
 * ============================================================================
 *
 *  设计目标：像 SimpleFOC 一样，换电机、换驱动板只需要换配置和回调，
 *  核心算法代码完全不用动。
 *
 *  ------------------------------ 移植三步 --------------------------------
 *  1. 换驱动板：实现 foc_port_t 的 3 个回调（PWM、使能、sin/cos 加速），
 *     并按硬件填"板级硬件"参数组（采样换算、母线窗口、ADC 满量程）。
 *  2. 换电机：填"电机参数"组（极对数、力矩常数、编码器方向），
 *     再按电机整定三个环路的控制器参数。
 *  3. 接入调度：电流环 ISR 里每个电流环周期调一次
 *         foc_update_encoder()  -- 有新编码器读数时
 *         foc_step()            -- 每次采样中断，必须严格等周期
 *
 *  ------------------------------ 典型流程 --------------------------------
 *      foc_default_config(&cfg);      // 出厂默认值
 *      cfg.pole_pairs = 7;            // 按电机改
 *      ...                             // 按板子改
 *      foc_init(&motor, &cfg, &port);
 *      foc_calibrate_current(&motor); // 上电先校准相电流零偏
 *      ... foc_step() 若干次 ...
 *      foc_align(&motor);             // 转子预定位，得到电角度零位
 *      ... foc_step() 若干次 ...
 *      foc_set_speed(&motor, 10.0f);  // 设定目标
 *      foc_start(&motor);             // 闭环运行
 *
 *  线程模型：同一电机的所有调用必须串行（通常都在它的采样 ISR 里）。
 *  其它任务读 telemetry 时需由板级代码加临界区或做快照。
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "foc_ctrl.h"
#include "foc_sensorless.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FOC_PI (3.14159265358979323846f)
#define FOC_TWO_PI (6.28318530717958647692f)

/* 电机运行状态机：停止 → 校准中/对齐中 → 运行；任何故障进入 FAULTED。 */
typedef enum {
    FOC_STOPPED = 0,
    FOC_CALIBRATING,   /* 相电流零偏校准中 */
    FOC_ALIGNING,      /* 转子电角度对齐中 */
    FOC_RUNNING,       /* 闭环运行中 */
    FOC_FAULTED        /* 故障锁存，须先排除原因再 clear */
} foc_state_t;

/* 控制模式：外环类型；电流环始终在内层运行。 */
typedef enum {
    FOC_MODE_CURRENT = 0,  /* 直接给定 q 轴电流 (A) */
    FOC_MODE_TORQUE,       /* 给定力矩 (Nm)，除以 Kt 折算成电流 */
    FOC_MODE_SPEED,        /* 给定机械转速 (rad/s)，速度环输出电流 */
    FOC_MODE_POSITION,     /* 给定机械角度 (rad)，位置环→速度环→电流环 */
    FOC_MODE_IMPEDANCE,    /* 位置/速度/力矩前馈合成 Nm，直接进入电流环 */
    FOC_MODE_CURRENT_IMPEDANCE = 5 /* 位置/速度/电流前馈合成 A，不依赖 Kt */
} foc_mode_t;

/* 单圈阻抗命令：tau = Kp*最短弧位置误差 + Kd*(期望速度-实际速度) + 前馈。
 * 速度前馈与助力速度上限独立；到达上限只抑制同向驱动力矩，允许制动。
 * 这不是轨迹规划或物理超速保证。运行参数仅存于 RAM，不属于持久配置。 */
typedef struct {
    float position_rad;          /* 机械角 rad，接受后折算到 [0,2π) */
    float velocity_rad_s;        /* 期望机械速度 rad/s，进入阻尼项 */
    float torque_ff_nm;          /* 力矩前馈 Nm */
    float stiffness_nm_rad;      /* 刚度 Kp，Nm/rad，范围 [0,10000] */
    float damping_nm_s_rad;      /* 阻尼 Kd，Nm/(rad/s)，范围 [0,10000] */
    float velocity_limit_rad_s;  /* 助力速度上限 >0，且不大于全局转速上限 */
    float torque_limit_nm;       /* 命令力矩上限 >0，且不大于 Kt*电流限幅 */
} foc_impedance_target_t;

/* 电流单位阻抗命令，独立于上面的 Nm 接口：
 * Iq = Kp_A*最短弧位置误差 + Kd_A*(期望速度-实际速度) + current_ff。
 * 不要求已知 Kt，也不推导 Nm；助力速度包络保留制动电流。仅运行 RAM。 */
typedef struct {
    float position_rad;          /* 接受后折算到 [0,2π) */
    float velocity_rad_s;        /* 速度前馈 rad/s */
    float current_ff_a;          /* q 轴电流前馈 A */
    float stiffness_a_rad;       /* 刚度 A/rad，范围 [0,10000] */
    float damping_a_s_rad;       /* 阻尼 A·s/rad，范围 [0,10000] */
    float velocity_limit_rad_s;  /* >0，且不大于配置速度上限 */
    float current_limit_a;       /* >0，且不大于配置电流上限 */
} foc_current_impedance_target_t;

/* 故障位（可叠加）。CONFIG/NUMERIC 可修复后 clear；其余建议断电检查。 */
enum {
    FOC_FAULT_NONE = 0U,
    FOC_FAULT_CONFIG = 1U << 0,      /* 配置参数非法 */
    FOC_FAULT_ADC = 1U << 1,         /* 相电流采样越界/零偏校准失败 */
    FOC_FAULT_BUS = 1U << 2,         /* 母线电压超出窗口 */
    FOC_FAULT_ENCODER = 1U << 3,     /* 编码器超时或数据非法 */
    FOC_FAULT_OVERCURRENT = 1U << 4, /* 相电流超过软件过流阈值 */
    FOC_FAULT_DRIVER = 1U << 5,      /* 驱动器报错或使能/关断失败 */
    FOC_FAULT_NUMERIC = 1U << 6,     /* 控制器输出 NaN/Inf */
    FOC_FAULT_SENSORLESS = 1U << 7
};

/* ----------------------------------------------------------------------------
 * 硬件抽象层：换驱动板只需要实现这三个回调（SimpleFOC 的 driver 概念）
 * -------------------------------------------------------------------------- */
typedef struct {
    /* 用户上下文，回调的第一个参数原样传回 */
    void *context;
    /* 三相 PWM 占空比，归一化到 [0,1]。必须有时限，不能阻塞。 */
    void (*set_pwm)(void *context, float a, float b, float c);
    /* 只使能/关闭本电机的桥臂；共享使能门控由板级代码负责。
     * 返回 false 表示驱动器拒绝（如 nFAULT 有效），库会锁存故障。 */
    bool (*set_enabled)(void *context, bool enabled);
    /* 可选：sin/cos 快速实现（如 CMSIS-DSP）。NULL 则用 libm。 */
    void (*sincos)(float angle_rad, float *sine, float *cosine);
} foc_port_t;

/* ----------------------------------------------------------------------------
 * 电机配置：按"改什么"分组，配合上位机参数在线修改
 * -------------------------------------------------------------------------- */
typedef struct {
    /* ======== 板级硬件：换驱动板时修改本组 ======== */
    float current_period_s;      /* 电流环周期(秒)，foc_step 必须按此节拍调用 */
    float current_amp_per_count; /* 相电流换算系数 A/ADC码 = Vref/(满量程×R分流×增益) */
    uint16_t adc_max_count;      /* ADC 满量程码值，如 12 位 ADC 为 4095 */
    float bus_min_v;             /* 母线欠压阈值(V) */
    float bus_max_v;             /* 母线过压阈值(V) */

    /* ======== 电机参数：换电机时修改本组 ======== */
    uint8_t pole_pairs;          /* 极对数，必须与实际电机一致 */
    /* 峰值 q 轴安培力矩常数 Nm/A（非线电流有效值）。0 = 禁用 Nm 力矩/阻抗模式；
     * 电流单位阻抗不依赖此值。 */
    float torque_constant_nm_per_a;
    int8_t encoder_direction;    /* 编码器计数方向修正，仅允许 +1 或 -1 */

    /* ======== 三个级联环路：像 SimpleFOC 的 motor.PID_* 一样独立配置 ========
     * 电流环: A→V（d/q 共用参数）   速度环: rad/s→A   位置环: rad→rad/s
     * 每环独立选择 PID / LADRC / SMC，参数含义见 foc_ctrl.h。 */
    foc_ctrl_cfg_t current_loop;
    foc_ctrl_cfg_t speed_loop;
    foc_ctrl_cfg_t position_loop;
    uint16_t speed_divider;      /* 速度环节拍 = 电流环周期 × 此值 */
    float current_impedance_ki_a_s_rad; /* 电流阻抗位置积分增益，A/(rad·s) */

    /* ======== 保护限制：按电机和供电能力整定 ======== */
    float current_limit_a;       /* q 轴电流给定限幅(A) */
    float overcurrent_a;         /* 软件过流阈值(A)，须 ≥ current_limit_a */
    float speed_limit_rad_s;     /* 速度/位置模式的转速上限(rad/s) */
    float modulation_limit;      /* 电压调制比上限(0~1]，与硬件采样窗口绑定 */

    /* ======== 校准与对齐：按系统惯量/摩擦调整 ======== */
    float alignment_current_a;   /* 对齐时的 d 轴电流(A) */
    float alignment_voltage_v;   /* 对齐阶段的电压限幅(V) */
    float current_filter_alpha;  /* 相电流一阶滤波系数(0~1]，1=不滤波 */
    uint32_t calibration_samples;/* 零偏校准的平均采样点数 */
    uint32_t alignment_ticks;    /* 对齐持续的电流环 tick 数 */
    uint32_t encoder_timeout_ticks; /* 编码器允许的最大失联 tick 数 */
    foc_feedback_config_t feedback;
} foc_config_t;

/* 每个电流环周期喂给库的采样值（ADC 原始码 + 母线电压 + 驱动故障）。 */
typedef struct {
    uint16_t phase_b_adc;
    uint16_t phase_c_adc;
    float bus_voltage_v;
    bool driver_fault;
} foc_sample_t;

/* 遥测快照：诊断、上位机波形都从这里取数。 */
typedef struct {
    float phase_a_a;
    float phase_b_a;
    float phase_c_a;
    float d_current_a;
    float q_current_a;
    float q_target_a;
    float d_voltage_v;
    float q_voltage_v;
    float bus_voltage_v;
    float mechanical_angle_rad;
    float mechanical_speed_rad_s;
    /* 位置/阻抗模式下有效，目标为折算后的单圈 rad；切换模式时目标/误差清零。
     * 启动/停止也清零；位置控制执行后刷新，不是独立于状态的目标配置查询。 */
    float position_target_rad;
    float position_error_rad;
    float electrical_angle_rad;
    float torque_nm;
    float duty_a;
    float duty_b;
    float duty_c;
    uint32_t saturation_count;   /* 电压圆限幅累计次数（持续增长=参数不匹配） */
} foc_telemetry_t;

/* ----------------------------------------------------------------------------
 * 电机对象：存储公开以便静态分配；修改状态必须通过库函数。
 * 同一电机的所有调用必须串行（通常在它的电流采样 ISR 中）。
 * -------------------------------------------------------------------------- */
typedef struct {
    foc_config_t config;         /* 配置（可经参数接口在线修改） */
    foc_port_t port;             /* 硬件回调 */
    foc_telemetry_t telemetry;   /* 遥测快照 */
    foc_state_t state;
    foc_mode_t mode;
    uint32_t faults;             /* foc_fault 位集 */
    bool initialized;
    bool output_enabled;
    bool current_calibrated;     /* 相电流零偏已校准 */
    bool aligned;                /* 电角度零位已确定 */
    bool encoder_valid;
    bool encoder_updated;        /* 本 tick 内 foc_update_encoder 被调过 */
    uint32_t encoder_age_ticks;  /* 距上次编码器更新的 tick 数 */
    uint32_t calibration_count;
    uint32_t calibration_sum_b;
    uint32_t calibration_sum_c;
    uint32_t alignment_count;
    uint16_t speed_count;        /* 速度环分频计数 */
    float offset_b;              /* 校准得到的 B 相零偏(ADC码) */
    float offset_c;              /* 校准得到的 C 相零偏(ADC码) */
    float electrical_offset_rad; /* 对齐得到的电角度零位 */
    float encoder_angle_rad;     /* 最近一次编码器机械角 */
    float encoder_speed_rad_s;   /* 最近一次编码器转速 */
    float target;                /* 当前模式的目标值 */
    foc_impedance_target_t impedance_target; /* 阻抗模式完整命令，仅运行 RAM */
    bool impedance_target_valid; /* 停机/故障/校准/配置更新后须重新完整下发 */
    foc_current_impedance_target_t current_impedance_target;
    bool current_impedance_target_valid; /* 与 Nm 阻抗目标互斥，生命周期相同 */
    float current_impedance_integral_rad_s; /* 最短位置误差积分，rad·s */
    bool position_initialized;
    float continuous_position_rad; /* 位置控制器使用的连续机械测量 */
    float previous_position_rad;   /* 上一个单圈机械测量 */
    /* 每环一份状态；启停复位，运行中速度/位置模式共享速度环状态。 */
    foc_ctrl_t d_ctrl;
    foc_ctrl_t q_ctrl;
    foc_ctrl_t speed_ctrl;
    foc_ctrl_t position_ctrl;
    foc_observer_t observer;
    foc_sensorless_t sensorless;
    foc_applied_voltage_t applied_voltage;
    uint32_t feedback_run_sequence, voltage_last_epoch;
    bool voltage_pending, voltage_have_epoch, sensorless_active;
    float feedback_previous_bus_v, feedback_saturation_ratio;
    float feedback_requested_current_a;
    uint32_t feedback_last_saturation_count;
    foc_sensorless_reason_t feedback_observer_reason;
} foc_motor_t;

/* ----------------------------------------------------------------------------
 * 公开接口
 * -------------------------------------------------------------------------- */

/* 填入出厂默认值（仅是起点！电机与 ADC 参数必须逐项核对）。 */
void foc_default_config(foc_config_t *config);

/* 纯配置验证；NULL、非法字段或当前算法与实际周期不兼容返回 false。 */
bool foc_config_valid(const foc_config_t *config);

/* 串行调用：仅允许无故障、输出关闭的 STOPPED 对象。失败无副作用。
 * 成功复位目标/控制器；换极对数/方向失效 aligned，换采样比例/ADC
 * 满量程失效 current_calibrated。电角零位须由板级单独显式提交。 */
bool foc_apply_config(foc_motor_t *motor, const foc_config_t *config);
/* Runtime gain triples: loop 0=current (d/q), 1=speed, 2=position.
 * PID kp/ki/kd; LADRC b0/wc/wo; SMC kp/k_switch/phi. No algorithm change.
 * Caller serializes application with foc_step. Only config fields change;
 * integrator/observer/output history and outer-loop phase are retained at
 * submission. Setting PID Ki=0 explicitly disables its stored integral on the
 * next valid control step; this may change output even when the error is zero.
 * Gain changes can still produce output transients, including saturation. */
bool foc_runtime_loop_active(const foc_motor_t *motor, uint8_t loop);
bool foc_prepare_runtime_gains(const foc_config_t *config, uint8_t loop,
    foc_ctrl_algo_t algorithm, const float values[3], foc_ctrl_cfg_t *candidate);
bool foc_apply_runtime_gains(foc_motor_t *motor, uint8_t loop,
    foc_ctrl_algo_t algorithm, const float values[3]);

/* 校验配置并初始化电机对象。失败会锁存 FOC_FAULT_CONFIG 并返回 false。 */
bool foc_init(foc_motor_t *motor, const foc_config_t *config,
              const foc_port_t *port);

/* 启动相电流零偏校准（须处于 STOPPED）。结果在 foc_step 中逐步产生。 */
bool foc_calibrate_current(foc_motor_t *motor);

/* 启动转子电角度对齐（须已校准、编码器新鲜）。结果在 foc_step 中产生。 */
bool foc_align(foc_motor_t *motor);

/* 启动闭环（须已校准、已对齐、编码器新鲜）。 */
bool foc_start(foc_motor_t *motor);
bool foc_start_sensorless(foc_motor_t *motor, foc_mode_t mode, float target,
                          int8_t direction, bool auto_calibrate);
void foc_feed_applied_voltage(foc_motor_t *motor, const foc_applied_voltage_t *voltage);
void foc_get_feedback_status(const foc_motor_t *motor, foc_feedback_status_t *status);

/* 停机：清目标、复位控制器、关桥。已锁存的故障不会被清除。 */
void foc_stop(foc_motor_t *motor);

/* 板级代码发现硬件异常时直接锁存故障（如 nFAULT、过温）。 */
void foc_latch_fault(foc_motor_t *motor, uint32_t faults);

/* 清除故障（仅在确实排除原因后调用；ADC 故障还会清校准标记）。 */
bool foc_clear_fault(foc_motor_t *motor);

/* ---- 目标设定（内部自动限幅；NaN/Inf 会被拒绝） ----
 * 编码器/对比模式允许 RUNNING 中更新目标及切换模式，不隐式启停。
 * 内电流环状态保持；速度↔位置保留速度环负载补偿与分频节拍。
 * 新目标按正常控制周期生效，不自动规划加速度/位置轨迹。
 * 纯无感仍仅支持电流/速度，活动期间不能跨模式切换。 */
bool foc_set_current(foc_motor_t *motor, float q_current_a);
bool foc_set_torque(foc_motor_t *motor, float torque_nm);
bool foc_set_speed(foc_motor_t *motor, float speed_rad_s);
/* 机械角(rad)，自动折算到 [0,2π)，沿最短弧运动。 */
bool foc_set_position(foc_motor_t *motor, float position_rad);

/* 纯校验，无副作用。仅支持编码器/对比模式且 Kt>0；所有值须有限，
 * |velocity|<=velocity_limit<=全局限速，|torque_ff|<=torque_limit。
 * torque_limit<=Kt*current_limit；越界拒绝，实际输出还会再次限幅。 */
bool foc_impedance_target_valid(const foc_config_t *config,
                                const foc_impedance_target_t *target);
/* 仅 STOPPED/RUNNING 且无故障时接受完整命令；失败不修改任何状态。
 * 成功切换模式但不启停桥臂，保留内电流环状态。停机/故障/对齐/配置更新
 * 或离开阻抗模式后命令失效，须再次完整下发才允许阻抗 START。
 * 板层负责将此调用与采样 ISR 串行，不能逐字段异步更新结构。 */
bool foc_set_impedance(foc_motor_t *motor, const foc_impedance_target_t *target);

/* 电流单位版本：Kt=0 可用；|current_ff|<=目标电流限幅<=配置电流限幅。
 * 其余来源、状态、有限值、速度及生命周期规则与 Nm 阻抗相同。
 * 两种阻抗目标互斥；此调用不会改变 Nm 目标/遥测的单位定义。 */
bool foc_current_impedance_target_valid(const foc_config_t *config,
                                        const foc_current_impedance_target_t *target);
bool foc_set_current_impedance(foc_motor_t *motor,
                               const foc_current_impedance_target_t *target);

/* 喂入新编码器读数（机械角 rad + 转速 rad/s）。
 * 只在有新采样时调用——重放旧值会破坏超时检测；
 * 传入 NaN/Inf 立即使编码器失效并触发故障。 */
bool foc_update_encoder(foc_motor_t *motor, float raw_angle_rad,
                        float raw_speed_rad_s);

/* 电流环节拍：每个 current_period_s 恰好调用一次，传入同一时刻的 B/C 相 ADC。
 * 内部按状态机依次完成：保护检查 → 校准/对齐/闭环 → SVPWM 输出。 */
void foc_step(foc_motor_t *motor, const foc_sample_t *sample);

#ifdef __cplusplus
}
#endif

#endif /* DEVIL_PORTABLE_FOC_H */
