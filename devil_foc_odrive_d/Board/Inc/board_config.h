#ifndef DEVIL_BOARD_CONFIG_H
#define DEVIL_BOARD_CONFIG_H

/*
 * board_config.h —— 板级硬件配置（换驱动板先改这里）。
 *
 * 电流采样换算（MKS ODrive Mini V1.0 原理图标称值）:
 *   R16/R17 = 0.5 mΩ 分流，R43/R44 = 18k/1k 分压，
 *   固件把 DRV8301 CSA 增益设为 20 V/V。
 *   amp_per_count = 3.3 / (4095 × R分流 × 增益) ≈ 0.0806 A/LSB。
 *
 * ⚠ 上电实测前必须核对: 实际贴装的分流阻值、增益寄存器回读、
 *   完整模拟电流链。"电机会转"不能验证换算系数。若实际是 10mΩ
 *   而按 0.5mΩ 配置，同一 ADC 差值换算的电流会偏高 20 倍——这是换算错误，不是
 *   实测电流。改增益必须同时改 DRV8301 初始化和 BOARD_CURRENT_GAIN。
 */

/* Define the hardware variant before deriving timing, gain or protection. */
#ifndef BOARD_MOTOR_COUNT
#define BOARD_MOTOR_COUNT          1U
#endif
#if BOARD_MOTOR_COUNT != 1U && BOARD_MOTOR_COUNT != 2U
#error "BOARD_MOTOR_COUNT must be 1 (MKS ODrive Mini) or 2 (ODrive v3.6)"
#endif

/* ---- PWM 与采样时序 ---- */
#ifndef BOARD_CONTROL_HZ
#if BOARD_MOTOR_COUNT == 2U
#define BOARD_CONTROL_HZ           10000U
#else
#define BOARD_CONTROL_HZ           20000U
#endif
#endif
#if BOARD_CONTROL_HZ != 20000U && BOARD_CONTROL_HZ != 10000U
#error "Select the 20 kHz or 10 kHz board timing configuration"
#endif
#define BOARD_PWM_PERIOD_TICKS     (168000000U / (2U * BOARD_CONTROL_HZ))
#define BOARD_PWM_TRIGGER_TICKS    (BOARD_PWM_PERIOD_TICKS - 100U)
#define BOARD_CURRENT_PERIOD_S     (1.0f / (float)BOARD_CONTROL_HZ)

/* ---- 电流采样链（分流+增益决定 A/LSB） ---- */
#define BOARD_ADC_REFERENCE_V      3.3f
#define BOARD_SHUNT_OHM            0.0005f
#ifndef BOARD_CURRENT_GAIN
#if BOARD_MOTOR_COUNT == 2U
/* 双轴板的同向采样噪声在 20 V/V 下会经 Ia=-Ib-Ic 放大。
 * 80 V/V 下约 0.02015 A/count；中点到电源轨的理想范围为 +/-41.25 A。
 * 实际量程还受放大器输出摆幅及零偏限制，不能用作软件保护阈值。 */
#define BOARD_CURRENT_GAIN         80U
#else
#define BOARD_CURRENT_GAIN         20U
#endif
#endif

/* ---- 母线电压 ---- */
#define BOARD_BUS_DIVIDER          19.0f   /* 分压比 18k/1k */
#define BOARD_BUS_MIN_V            8.0f
#define BOARD_BUS_MAX_V            30.0f
#define BOARD_MODULATION_LIMIT     0.65f   /* 默认值；与板级占空比钳位 0.15~0.85 分别生效 */

/* ---- 硬件变体：1 = MKS ODrive Mini V1.0，2 = ODrive v3.6 ---- */
#if BOARD_MOTOR_COUNT == 1U
#define BOARD_ENCODER_0_CS_PORT    AS5047_CS_GPIO_Port
#define BOARD_ENCODER_0_CS_PIN     AS5047_CS_Pin
#define BOARD_BUS_ADC_INDEX        0U
#elif BOARD_MOTOR_COUNT == 2U
/* 编码器共用 SPI3，片选接到扩展排针 GPIO_3、GPIO_4。 */
#define BOARD_ENCODER_0_CS_PORT    GPIOA
#define BOARD_ENCODER_0_CS_PIN     GPIO_PIN_2
#define BOARD_ENCODER_1_CS_PORT    GPIOA
#define BOARD_ENCODER_1_CS_PIN     GPIO_PIN_3
#define BOARD_BUS_ADC_INDEX        1U
#else
#error "BOARD_MOTOR_COUNT must be 1 (MKS ODrive Mini) or 2 (ODrive v3.6)"
#endif
#define BOARD_REGULAR_ADC_COUNT    (BOARD_MOTOR_COUNT + 1U)

/* ---- 电机参数（对齐前必须逐台核对！） ---- */
#define BOARD_M0_POLE_PAIRS        7U
#define BOARD_M1_POLE_PAIRS        7U
#define BOARD_M0_ENCODER_DIRECTION 1
#define BOARD_M1_ENCODER_DIRECTION 1
/* Kt=0 时禁用力矩(Nm)命令，填入实测值后启用。 */
#define BOARD_M0_TORQUE_CONSTANT   0.0f
#define BOARD_M1_TORQUE_CONSTANT   0.0f
#define BOARD_CURRENT_LIMIT_A      2.0f
#ifndef BOARD_OVERCURRENT_A
#if BOARD_MOTOR_COUNT == 2U
/* 本次低功率调试的保守阈值，与 ADC 满量程无关。 */
#define BOARD_OVERCURRENT_A        3.5f
#else
#define BOARD_OVERCURRENT_A        8.0f
#endif
#endif

/* ---- ISR 时间预算 ----
 * 历史记录：周期 ISR 21.3µs、带命令 22.8µs，更新窗口估算约 21.8µs；
 * 不是当前构建的测量结果。30µs 仅检测严重超时，不能证明赶上 PWM 更新。
 * 所有有输出的路径另外检查 CCR 写入窗口；命令和整定不豁免超时。 */
#ifndef BOARD_ISR_BUDGET_US
#if BOARD_CONTROL_HZ == 10000U
#define BOARD_ISR_BUDGET_US        55U
#else
#define BOARD_ISR_BUDGET_US        30U
#endif
#endif

/* ODrive v3.6 在 PD2 监视两路驱动共用的 nFAULT。 */
#ifndef BOARD_NFAULT_MONITOR
#if BOARD_MOTOR_COUNT == 2U
#define BOARD_NFAULT_MONITOR       1U
#else
#define BOARD_NFAULT_MONITOR       0U
#endif
#endif

#endif
