#ifndef DEVIL_FOC_CTRL_H
#define DEVIL_FOC_CTRL_H

/*
 * foc_ctrl.h —— 级联环路的控制算法库（纯 C99，与硬件无关）。
 *
 * 每个环路（d/q 电流、速度、位置）各持有一个 foc_ctrl_t 状态实例，
 * 通过 foc_ctrl_cfg_t 选择算法。换算法不用换电机对象，只改配置。
 *
 * 算法与参数含义（每种算法只用自己的字段，其余忽略）:
 *
 *  FOC_CTRL_PID    经典 PID。微分基于测量值，目标突变不产生微分踢。
 *                  Ki>0 时积分钳位 + 反算抗饱和，保持历史 PI 运算顺序。
 *                  Ki=0 时清除积分贡献，P/PD 不保留饱和造成的隐藏偏置。
 *                    kp [输出/误差]      比例增益
 *                    ki [输出/(误差·s)]  积分增益
 *                    kd [输出/(误差/s)]  微分增益（基于测量）
 *
 *  FOC_CTRL_LADRC  一阶线性自抗扰（带宽参数化）。二阶扩张状态观测器
 *                  估计被控输出(z1)和集总扰动(z2)，控制律抵消 z2。
 *                  观测器使用上次限幅后的命令；上层二次限幅须同步 u_prev。
 *                  这不包含全部 PWM 延迟/硬件变化，不能保证闭环稳定。
 *                    b0  [测量/(控制输出·s)] 被控增益估计(>0)，
 *                         电流环约 1/L [A/(V·s)]，速度环约 Kt/J
 *                    wc  [rad/s] 闭环带宽
 *                    wo  [rad/s] 观测器带宽；须结合采样、滤波与对象验证
 *
 *  FOC_CTRL_SMC    准滑模控制：比例趋近律 + 边界层内饱和的切换项，
 *                  可减轻抖振；离散延迟/噪声仍可能导致振荡。没有积分
 *                  或扰动观测器，恒值负载下可能有残余误差。
 *                    kp        [输出/误差] 比例趋近增益
 *                    k_switch  [输出]      边界层外切换增益
 *                    phi       [误差]      边界层半宽(>0)
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FOC_CTRL_PID = 0,
    FOC_CTRL_LADRC,
    FOC_CTRL_SMC
} foc_ctrl_algo_t;

#define FOC_CTRL_ALGO_COUNT 3

/* 一个环路的完整参数（算法 + 各算法自己的增益）。 */
typedef struct {
    foc_ctrl_algo_t algo;
    /* PID */
    float kp;
    float ki;
    float kd;
    /* LADRC */
    float b0;
    float wc;
    float wo;
    /* SMC */
    float k_switch;
    float phi;
} foc_ctrl_cfg_t;

/* 一个环路的内部状态（积分器/观测器记忆等）。 */
typedef struct {
    float integral;   /* PID 积分器 */
    float prev_meas;  /* PID 微分记忆 */
    float z1;         /* LADRC 观测器: 输出估计 */
    float z2;         /* LADRC 观测器: 集总扰动估计 */
    float u_prev;     /* LADRC 观测器: 上次限幅后命令，上层二次限幅须回写 */
    bool measurement_initialized; /* 首个有效测量提供微分/观测器初值 */
} foc_ctrl_t;

/* 清零全部算法状态；使能、换模式、故障时调用。 */
void foc_ctrl_reset(foc_ctrl_t *c);

/* 当前选中算法的参数是否有限且可用。 */
bool foc_ctrl_cfg_valid(const foc_ctrl_cfg_t *cfg);

/* 算法名（诊断显示用）。 */
const char *foc_ctrl_algo_name(foc_ctrl_algo_t algo);

/* 推进一步。dt>0 为环路周期；输出钳位到 [out_min, out_max]。
 * cfg 或 dt 非法时返回 0 且状态不变，误配置也能安全运行。 */
float foc_ctrl_step(foc_ctrl_t *c, const foc_ctrl_cfg_t *cfg, float dt,
                    float target, float meas, float out_min, float out_max);

#ifdef __cplusplus
}
#endif

#endif /* DEVIL_FOC_CTRL_H */
