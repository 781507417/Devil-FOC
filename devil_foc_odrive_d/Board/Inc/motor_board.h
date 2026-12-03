#ifndef DEVIL_MOTOR_BOARD_H
#define DEVIL_MOTOR_BOARD_H

/*
 * motor_board.h —— 板级适配层对外接口。
 * 上层通过本文件访问普通控制，长任务/配置事务另见 motor_jobs.h；
 * 换板子时重写 motor_board.c 的硬件部分，本接口保持不变。
 */
#include "foc.h"
#include "board_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 调用约定：init 在调度器启动前调用一次，service 独占 SPI 服务任务；
 * 其余业务接口由命令任务调用，emergency_stop/check_deadline 除外。
 * motor 为从 0 开始的轴号，范围 [0, BOARD_MOTOR_COUNT)。
 * 状态/诊断是复制出的快照，调用方拥有输出内存，不持有内部对象指针。
 * 接口内临界区只保护单次操作，不保证多次读取或多次标量写入的事务一致性。
 * motor_jobs.h 提供独占任务、会话/修订校验和三环算法原子组合接口。 */

/* 经邮箱投递给 20kHz ISR 执行的电机命令（协议层动作 → 此枚举）。 */
typedef enum {
    MOTOR_COMMAND_STOP = 0,
    MOTOR_COMMAND_CALIBRATE,
    MOTOR_COMMAND_ALIGN,
    MOTOR_COMMAND_START,
    MOTOR_COMMAND_CLEAR,      /* 清除轴故障 */
    MOTOR_COMMAND_CURRENT,    /* value: q 轴电流 A */
    MOTOR_COMMAND_TORQUE,     /* value: Nm，要求已配置有效 Kt */
    MOTOR_COMMAND_SPEED,      /* value: 机械角速度 rad/s */
    MOTOR_COMMAND_POSITION    /* value: 机械角 rad，单圈最短弧控制 */
} motor_command_t;

#define MOTOR_ELECTRICAL_POINTS 3U
typedef struct {
    uint16_t hz, samples, peak_tick;
    float voltage_cos, voltage_sin, current_cos, current_sin, phase_peak_a;
    float peak_b_a, peak_c_a;
} motor_electrical_point_t;

typedef struct {
    uint32_t boot, request;
    uint8_t motor, state, reason, level;
    motor_electrical_point_t points[MOTOR_ELECTRICAL_POINTS];
} motor_electrical_status_t;

uint8_t motor_board_electrical_start(uint32_t boot, uint32_t revision, uint32_t request,
    uint8_t motor, uint8_t level, motor_electrical_status_t *status);
uint8_t motor_board_electrical_status(uint32_t boot, motor_electrical_status_t *status);

/* 辨识状态/原因的数值同时用于 DIAG 线协议；不可随意重排。 */
typedef enum {
    MOTOR_IDENT_IDLE = 0,
    MOTOR_IDENT_RUNNING = 1,
    MOTOR_IDENT_DONE = 2,
    MOTOR_IDENT_ABORTED = 3
} motor_ident_state_t;

typedef enum {
    MOTOR_IDENT_REASON_NONE = 0,
    MOTOR_IDENT_REASON_BUS = 1,
    MOTOR_IDENT_REASON_ENABLE = 2, /* 使能失败，或板/采样就绪条件失效 */
    MOTOR_IDENT_REASON_OVERCURRENT = 3,
    MOTOR_IDENT_REASON_NO_FOLLOW = 4,
    MOTOR_IDENT_REASON_STOP = 5
} motor_ident_reason_t;

/* 状态快照（加临界区读取，供 STATUS/遥测使用）。 */
typedef struct {
    foc_state_t state;
    foc_mode_t mode;
    uint32_t faults;
    bool calibrated;
    bool aligned;
    bool last_command_ok;      /* 最近命令执行结果（含任务 STOP），不是长动作完成标志 */
    uint32_t command_count;    /* ISR 消费或任务 STOP 的命令数，成功/失败均计数，可回绕 */
    foc_telemetry_t telemetry;
} motor_status_t;

/* 兼容旧调试器/代码保留的符号，应用层不得直接修改或跨字段读取。
 * 新代码使用 status/get_diag/get_parameter，避免绕过临界区和状态校验。 */
extern foc_motor_t g_motors[BOARD_MOTOR_COUNT];
extern volatile uint32_t g_current_isr_max_cycles;
extern volatile uint32_t g_current_sample_count;
extern volatile uint32_t g_isr_max_cycles_steady;
/* SWD-only diagnostics; existing USB DIAG layout remains unchanged.
 * Timer ticks and CPU cycles are both 168 MHz in these board variants.
 * UINT32_MAX means no energized PWM write has been observed since boot. */
typedef struct {
    uint32_t max_cycles, max_steady_cycles;
    uint32_t min_sample_ticks, min_write_ticks;
} motor_axis_timing_t;
extern volatile motor_axis_timing_t g_axis_timing[BOARD_MOTOR_COUNT];

/* First ordinary control-path axis fault since boot. Raw samples precede
 * current filtering; cached encoder fields are evidence, not validity flags. */
typedef struct {
    uint32_t faults, sample_count;
    uint16_t raw_b, raw_c, encoder_response, encoder_diagnostic;
    float offset_b, offset_c, amp_per_count;
    float angle_rad, speed_rad_s, target;
} motor_axis_fault_snapshot_t;
extern volatile motor_axis_fault_snapshot_t g_axis_first_fault[BOARD_MOTOR_COUNT];
/* 最近一次共享急停的锁存原因位（诊断用）。 */
enum {
    BOARD_FAULT_BIT_NFAULT      = 1U << 0,  /* DRV8301 nFAULT 有效 */
    BOARD_FAULT_BIT_ADC         = 1U << 1,  /* 采样批次异常 */
    BOARD_FAULT_BIT_BUS_STALE   = 1U << 2,  /* 母线电压长时间未刷新 */
    BOARD_FAULT_BIT_SAMPLE      = 1U << 3,  /* 采样序列错乱 */
    BOARD_FAULT_BIT_DEADLINE    = 1U << 4,  /* ISR 超出预算 */
    BOARD_FAULT_BIT_DRIVER      = 1U << 5,  /* 驱动器操作失败 */
    BOARD_FAULT_BIT_INIT        = 1U << 6   /* 初始化失败 */
};
extern volatile uint32_t g_board_fault_reason;
extern volatile uint16_t g_driver_fault_status1;
extern volatile uint16_t g_driver_fault_status2;

/* 诊断快照（二进制协议 GET_DIAG 的数据源）。 */
typedef struct {
    uint32_t board_fault;       /* g_board_fault_reason 位集 */
    uint32_t isr_max_cycles;    /* 全部 ISR 的峰值（含一次性命令） */
    uint32_t isr_max_steady;    /* 排除邮箱命令的峰值，仍含辨识；非截止时间证明 */
    uint32_t sample_count;      /* 已接受的电流采样批数 */
    uint16_t driver_status1;    /* 共享故障快照；通信失败时可能含上次有效寄存器值 */
    uint16_t driver_status2;
    uint8_t ident_state;        /* motor_ident_state_t；固定字节字段保持接口布局 */
    uint8_t ident_reason;       /* motor_ident_reason_t；板级故障详情另查 board_fault */
    float ident_pole_pairs;     /* M0 共享辨识结果，仅 MOTOR_IDENT_DONE 时有效 */
    float ident_offset_rad;     /* 同次辨识的电角度零位 rad，仅成功后有效 */
    float electrical_offset_rad;/* 当前轴的电角度零位 */
    float offset_b;             /* 相电流零偏（ADC 码） */
    float offset_c;
    uint16_t raw_b;             /* 最新采样 ADC 码 */
    uint16_t raw_c;
} motor_diag_t;

/* ---- 生命周期 ---- */
/** 初始化 PWM/ADC/DWT/SPI 设备；阻塞，要求 HAL/时钟/GPIO/外设已初始化。
 * 扫描 Flash 配置，空白/非法记录使用编译默认值并报告来源。
 * 成功后轴保持 STOPPED，采样已运行；不自动校准、对齐或启动。
 * 已保存零位有独立有效标志；电流零偏/校准状态不保存，上电需重新校准。
 * 不是运行时复位接口；失败时调用方须 emergency_stop 并停止启动流程。 */
bool motor_board_init(void);
/** 唯一 SPI 服务任务约每 1 ms 调用；阻塞读取编码器并发布快照。
 * 驱动状态约每 10 ms 轮询；同时推进任务提交/Flash 维护。
 * 擦写在任务上下文、输出关闭且采样暂停时执行；未就绪/故障不做正常 SPI 服务。 */
void motor_board_service(void);

/* ---- 命令与状态（应用任务调用，经邮箱转 ISR 执行） ---- */
/** 每轴一个邮箱，不覆盖未执行命令。动作类 value 传 0，目标类单位见枚举。
 * true 通常仅表示排队；随后查 command_count/last_command_ok，再查 state 确认
 * 校准/对齐等长动作完成。false 表示轴号/值非法、板未就绪、故障或邮箱忙。
 * 独占任务中仅 STOP 可用：立即关输出，提交前恢复原配置/零位有效标志；
 * 提交后仅停输出，不撤销新 RAM/Flash，可选保存继续。普通 STOP 仍走邮箱。
 * 任务 STOP 直接处理并更新命令计数，不等于板级锁存急停。 */
bool motor_board_command(uint8_t motor, motor_command_t command, float value);
/** 临界区复制状态；轴号非法或 status==NULL 返回 false，输出保持不变。
 * 板级故障时合成 FAULTED 状态，即使 ADC ISR 已停止也不会报告 RUNNING。 */
bool motor_board_status(uint8_t motor, motor_status_t *status);

/* ---- 参数读写（调试协议，参数 ID 见 motor_protocol.h） ----
 * get 允许运行中读取；轴号/ID 非法或 value==NULL 返回 false 且不改输出。
 * set 同步验证完整候选并写 RAM，true 表示已写入；变更递增 RAM revision。
 * 全部轴须 STOPPED、无故障、输出关闭且邮箱空；板须就绪、无独占任务/维护。
 * 还检查只读、有限值、范围、交叉约束和实际 dt（LADRC wc/wo*dt<=0.5）。
 * 0x0131 为全轴共享滤波；所有标量写入均检查全部轴，不提供多次 set 事务。
 * 持久化须显式调用 motor_jobs.h 的 SAVE；set 本身不写 Flash。 */
bool motor_board_get_parameter(uint8_t motor, uint16_t param_id, float *value);
bool motor_board_set_parameter(uint8_t motor, uint16_t param_id, float value);

/* ---- 安全 ---- */
/* 立即关闭两路 MOE/AOE 和共享 EN_GATE，锁存板故障；可在异常/ISR 调用。
 * 不通过邮箱、不等待 SPI；不清空历史原因，也不自行添加故障原因位。
 * 普通 CLEAR 只清轴故障，不能解除此板级锁存。 */
void motor_board_emergency_stop(void);
/* 仅 ADC_IRQHandler 末尾调用；irq_start 是入口读取的 DWT->CYCCNT。
 * 统计单位为 CPU 周期。含邮箱命令的 ISR 计入总峰值但跳过预算判定。 */
void motor_board_check_deadline(uint32_t irq_start);

/* ---- 兼容仅辨识入口（极对数/方向/电角度零位，不含13点细扫/复验） ----
 * 使用与自动整定相同的受保护有符号角度引擎；不自动求三环增益。
 * 要求全部轴 STOPPED、邮箱空、M0 已校准、母线就绪且无板故障；无须先 align。
 * true 表示已发布辨识状态，后续 ISR 执行；只有 MOTOR_IDENT_DONE 结果有效。
 * 完成时将极对数、方向和零位应用到 M0 并置 aligned，保持 STOPPED。
 * 完整自动整定另见 motor_jobs.h：可自动电流校准，并要求正确任务查询续租。 */
bool motor_board_identify_start(void);
/* 兼容单字段查询：pole_pairs 可为 NULL；多字段一致读取请用 get_diag。
 * 下列三个查询均针对共享 M0 辨识流程，不是每轴各一份结果。 */
uint8_t motor_board_identify_state(float *pole_pairs);
/* 返回 motor_ident_reason_t 的固定字节码。 */
uint8_t motor_board_identify_reason(void);
/* 同一次辨识测得的电角度零位，已应用到轴上。 */
float motor_board_identify_offset(void);
/* 同步覆盖零位，有限 rad 输入归一化到 [0, 2*pi)，并置 aligned。
 * 使用与 set_parameter 相同的全轴停止/无故障/邮箱空/无任务约束；
 * 不验证真实转子方向，不等于完成电流校准。
 * 与参数 0x012A 不同：参数写入只接受已经位于 [0, 2*pi) 的数值。 */
bool motor_board_set_electrical_offset(uint8_t motor, float offset_rad);
/* 兼容旧调试入口：各输出可 NULL，非法轴号回退 M0，独立字段无快照保证。
 * 新代码使用 get_diag（拒绝非法轴号并在一个临界区内复制）。 */
void motor_board_get_current_debug(uint8_t motor, uint16_t *raw_b, uint16_t *raw_c,
                                   float *offset_b, float *offset_c);
/* 临界区复制诊断；轴号非法或 diag==NULL 返回 false，不改输出。
 * 板故障/驱动快照/辨识结果为全板共享，零位/ADC/零偏为所选轴数据。
 * 此调用与 status 各自一致，但两个调用之间允许 ISR 更新。 */
bool motor_board_get_diag(uint8_t motor, motor_diag_t *diag);

#ifdef __cplusplus
}
#endif

#endif /* DEVIL_MOTOR_BOARD_H */
