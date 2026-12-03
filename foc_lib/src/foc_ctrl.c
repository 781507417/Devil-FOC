/*
 * foc_ctrl.c —— 级联环路控制算法实现（纯 C99，无状态全局量）。
 *
 * 每个算法一个 *_step() 函数，统一签名:
 *   输入: 目标 target、测量 meas、环路周期 dt、输出上下限
 *   输出: 本步控制量（已限幅）
 * 每个算法的连续域公式与离散化实现见各自函数头的注释。
 */
#include "foc_ctrl.h"

#include <float.h>
#include <stddef.h>

/* PID 反算抗饱和的跟踪系数 Tt（0~1，越大积分回退越快）。 */
#define CTRL_TRACKING_GAIN (0.2f)


static bool ctrl_finite(float value)
{
    return value == value && value <= FLT_MAX && value >= -FLT_MAX;
}

static float ctrl_clamp(float value, float minimum, float maximum)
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

void foc_ctrl_reset(foc_ctrl_t *c)
{
    if (c == NULL)
    {
        return;
    }
    c->integral = 0.0f;
    c->prev_meas = 0.0f;
    c->z1 = 0.0f;
    c->z2 = 0.0f;
    c->u_prev = 0.0f;
    c->measurement_initialized = false;
}

const char *foc_ctrl_algo_name(foc_ctrl_algo_t algo)
{
    switch (algo)
    {
    case FOC_CTRL_PID:
        return "PID";
    case FOC_CTRL_LADRC:
        return "LADRC";
    case FOC_CTRL_SMC:
        return "SMC";
    default:
        return "UNKNOWN";
    }
}

/* 只校验"当前选中算法"用到的参数；foc.c 的 loop_params_valid()
 * 会额外校验全部算法参数，保证运行中切换算法不踩越界值。 */
bool foc_ctrl_cfg_valid(const foc_ctrl_cfg_t *cfg)
{
    if (cfg == NULL)
    {
        return false;
    }
    if ((int)cfg->algo < 0 || (int)cfg->algo >= FOC_CTRL_ALGO_COUNT)
    {
        return false;
    }
    switch (cfg->algo)
    {
    case FOC_CTRL_PID:
        return ctrl_finite(cfg->kp) && cfg->kp >= 0.0f &&
               ctrl_finite(cfg->ki) && cfg->ki >= 0.0f &&
               ctrl_finite(cfg->kd) && cfg->kd >= 0.0f;
    case FOC_CTRL_LADRC:
        return ctrl_finite(cfg->b0) && cfg->b0 > 0.0f &&
               ctrl_finite(cfg->wc) && cfg->wc > 0.0f &&
               ctrl_finite(cfg->wo) && cfg->wo > 0.0f;
    case FOC_CTRL_SMC:
        return ctrl_finite(cfg->kp) && cfg->kp >= 0.0f &&
               ctrl_finite(cfg->k_switch) && cfg->k_switch >= 0.0f &&
               ctrl_finite(cfg->phi) && cfg->phi > 0.0f;
    default:
        return false;
    }
}

/* ============================ PID ============================ */
/*
 * 连续域公式:
 *      u(t) = Kp·e(t) + Ki·∫e(τ)dτ + Kd·de/dt
 *             其中 e(t) = target(t) - meas(t)
 *
 * 离散实现（每步 dt 为环路周期）:
 *   1. 误差        e(k) = target(k) - meas(k)
 *   2. Ki>0 时积分(先验) I(k) = clamp( I(k-1) + Ki·e(k)·dt, ±|out|max )
 *      Ki=0 时 I(k)=0：关闭积分也清除旧贡献，纯 P/PD 不保留饱和偏置。
 *   3. 微分(测量)  D(k) = -Kd·(meas(k) - meas(k-1)) / dt
 *      —— 微分取自测量而不是误差: 目标阶跃时 de/dt 含冲激项，
 *         会产生"微分踢"；用 dmeas/dt 并取负号后踢动消失。
 *   4. 请求输出    u_req = Kp·e(k) + I(k) + D(k)
 *   5. 实际输出    u = clamp(u_req, out_min, out_max)
 *   6. Ki>0 时抗饱和反算 I(k) ← clamp(I(k) + Tt·(u - u_req), ±|out|max)
 *      —— 饱和期间 (u - u_req) < 0，积分被持续"往回拉"，
 *         退出饱和后不会拖着陈旧积分继续超调。Tt = 0.2。
 *
 * Ki>0 且 Kd=0 时保持历史 PI 的运算次序；Ki=0 的 P/PD 没有积分器。
 */
static float pid_step(foc_ctrl_t *c, const foc_ctrl_cfg_t *cfg, float dt,
                      float target, float meas, float out_min, float out_max)
{
    float error = target - meas;
    float magnitude = out_max > -out_min ? out_max : -out_min;   /* |out|max */
    float derivative = 0.0f;
    float integral;
    float requested;
    float applied;

    if (magnitude < 0.0f)
    {
        magnitude = -magnitude;
    }
    /* Ki=0 清除有限的旧积分，不掩盖已损坏的非有限状态；上层须锁故障。 */
    if (!ctrl_finite(c->integral))
    {
        return c->integral;
    }
    /* 步骤2: 积分先行 + 积分钳位（第一重抗饱和）。 */
    integral = cfg->ki > 0.0f ? c->integral + cfg->ki * error * dt : 0.0f;
    if (!ctrl_finite(integral))
    {
        return integral;      /* 积分溢出: 原样上抛，交给上层锁存故障 */
    }
    integral = ctrl_clamp(integral, -magnitude, magnitude);
    /* 步骤3: 微分基于测量值。 */
    if (cfg->kd > 0.0f)
    {
        derivative = -cfg->kd * (meas - c->prev_meas) / dt;
    }
    c->prev_meas = meas;
    /* 步骤4: 组合请求输出。 */
    requested = cfg->kp * error + integral + derivative;
    if (!ctrl_finite(requested))
    {
        c->integral = integral;   /* 保存已钳位的积分再上抛非有限值 */
        return requested;
    }
    /* 步骤5: 输出限幅。 */
    applied = ctrl_clamp(requested, out_min, out_max);
    /* 步骤6: 反算抗饱和（第二重，与历史 PI 完全一致）。 */
    c->integral = cfg->ki > 0.0f ?
        ctrl_clamp(integral + CTRL_TRACKING_GAIN * (applied - requested),
                   -magnitude, magnitude) : 0.0f;
    return applied;
}

/* ============================ LADRC ============================ */
/*
 * 一阶线性自抗扰控制（带宽参数化形式）。
 *
 * 被控对象的一阶等效模型:
 *      ẏ = f(y, w, t) + b0·u
 *      f —— "集总扰动": 未建模内阻/反电动势/负载/摩擦等一切不确定项
 *      b0 —— 输入增益估计（电流环约 1/L，速度环约 Kt/J）
 *
 * 二阶扩张状态观测器 LESO（把 f 扩张成额外状态 z2 一起估计）:
 *      ż1 = z2 + b0·u + β1·(y - z1)        z1 → 输出估计 ŷ
 *      ż2 =        β2·(y - z1)             z2 → 集总扰动估计 f̂
 * 带宽参数化（观测器带宽 wo 单点配置）:
 *      β1 = 2·wo,   β2 = wo²
 *
 * 离散实现（前向欧拉，dt 为环路周期）:
 *      e_o  = meas(k) - z1(k)                    观测残差
 *      z1(k+1) = z1(k) + dt·( z2(k) + b0·u_applied(k) + β1·e_o )
 *      z2(k+1) = z2(k) + dt·( β2·e_o )
 *
 * 控制律（扰动前馈抵消 + 误差比例反馈）:
 *      u_req = ( wc·(target - z1) - z2 ) / b0
 *      即先估计"抵消扰动需要的电压"(-z2/b0)，再用 wc 收敛误差。
 *
 * 两个工程要点:
 *   - u_prev 保存上次限幅后的命令；调用者做二次电压圆限幅后须同步它。
 *     这避免把未施加的限幅前命令送进 LESO，但不等于真实 PWM 电压：
 *     PWM 保持/延迟、硬件裁剪和母线变化仍须在模型与验证中考虑。
 *   - wo·dt < 2 只涉及理想 LESO 的欧拉极点；foc_config_valid 采用
 *     更保守的 <=0.5 检查，也不保证带滤波、延迟和 b0 失配的闭环稳定。
 *     b0 的单位为测量/(输出·s)，电流环约 1/L [A/(V·s)]。
 *     默认参数仅是离线候选，不能把任意电机当成默认 b0 对应的电感。
 */
static float ladrc_step(foc_ctrl_t *c, const foc_ctrl_cfg_t *cfg, float dt,
                        float target, float meas, float out_min, float out_max)
{
    float beta1 = 2.0f * cfg->wo;          /* β1 = 2·wo */
    float beta2 = cfg->wo * cfg->wo;       /* β2 = wo²  */
    float observer_error = meas - c->z1;   /* 观测残差 e_o */
    float z1 = c->z1 + dt * (c->z2 + cfg->b0 * c->u_prev + beta1 * observer_error);
    float z2 = c->z2 + dt * (beta2 * observer_error);
    float requested = (cfg->wc * (target - z1) - z2) / cfg->b0;
    float applied;

    if (!ctrl_finite(z1) || !ctrl_finite(z2) || !ctrl_finite(requested))
    {
        /* 非有限值原样上抛给调用者锁存故障——限幅会掩盖 Infinity。 */
        if (!ctrl_finite(z1))
        {
            return z1;
        }
        if (!ctrl_finite(z2))
        {
            return z2;
        }
        return requested;
    }
    /* 观测器状态只在全部有限时才提交，发散输入不会污染记忆。 */
    c->z1 = z1;
    c->z2 = z2;
    applied = ctrl_clamp(requested, out_min, out_max);
    /* 记住标量限幅后的命令；电压圆限幅由上层进一步回写。 */
    c->u_prev = applied;
    return applied;
}

/* ============================ SMC ============================ */
/*
 * 边界层准滑模控制（quasi-sliding mode）。
 *
 * 取滑模面为误差本身: s = e = target - meas，控制律:
 *      u = kp·e + k_switch·sat(e/φ)
 * 其中饱和函数（边界层内线性化）:
 *                ⎧ +1,          e ≥ +φ      层外全幅切换
 *      sat(e/φ) =⎨  e/φ,     |e| < φ       层内线性衰减
 *                ⎩ -1,          e ≤ -φ      层外全幅切换
 *
 * - kp·e        比例趋近律: 误差大时快速拉近;
 * - k_switch·sat(e/φ)  切换项: 提供恒值"推力"对抗集总扰动，
 *   传统符号函数 sign(e) 在零附近高频抖振(chattering)，
 *   用 sat() 在 ±φ 边界层内平滑过渡可减轻抖振；采样延迟、量化、
 *   测量噪声和过高等效斜率仍可能产生振荡，不能保证抖振消失。
 *
 * 边界层内的等效比例斜率是 kp + k_switch/phi。无积分器/观测器时，
 * 恒定负载下可能存在静差，大小取决于对象增益、扰动和输出饱和，
 * 不能仅由 k_switch/kp 估计。减小 phi 会增加噪声增益和延迟敏感性。
 * 无内部状态（无积分器/观测器），reset 对 SMC 无操作。
 */
static float smc_step(foc_ctrl_t *c, const foc_ctrl_cfg_t *cfg, float dt,
                      float target, float meas, float out_min, float out_max)
{
    float error = target - meas;
    /* sat(e/φ): 先除以边界层半宽再钳位到 ±1。 */
    float sliding = error / cfg->phi;
    float requested;

    (void)c;   /* SMC 无内部状态 */
    (void)dt;  /* 本控制律无记忆项；闭环稳定性仍依赖采样周期/延迟。 */
    if (sliding > 1.0f)
    {
        sliding = 1.0f;
    }
    if (sliding < -1.0f)
    {
        sliding = -1.0f;
    }
    /* u = kp·e + k_switch·sat(e/φ) */
    requested = cfg->kp * error + cfg->k_switch * sliding;
    if (!ctrl_finite(requested))
    {
        return requested;
    }
    return ctrl_clamp(requested, out_min, out_max);
}

/* ============================ 统一入口 ============================ */

float foc_ctrl_step(foc_ctrl_t *c, const foc_ctrl_cfg_t *cfg, float dt,
                    float target, float meas, float out_min, float out_max)
{
    /* 输入防线: 状态/配置/周期/数值非法时安全返回 0 且不碰状态，
     * 误配置的环路不会输出乱值。 */
    if (c == NULL || !foc_ctrl_cfg_valid(cfg) || !ctrl_finite(dt) || !(dt > 0.0f) ||
        !ctrl_finite(target) || !ctrl_finite(meas) ||
        !ctrl_finite(out_min) || !ctrl_finite(out_max) || out_min > out_max)
    {
        return 0.0f;
    }
    if (!c->measurement_initialized)
    {
        c->prev_meas = meas;
        c->z1 = meas;
        c->measurement_initialized = true;
    }
    switch (cfg->algo)
    {
    case FOC_CTRL_PID:
        return pid_step(c, cfg, dt, target, meas, out_min, out_max);
    case FOC_CTRL_LADRC:
        return ladrc_step(c, cfg, dt, target, meas, out_min, out_max);
    case FOC_CTRL_SMC:
        return smc_step(c, cfg, dt, target, meas, out_min, out_max);
    default:
        return 0.0f;
    }
}
