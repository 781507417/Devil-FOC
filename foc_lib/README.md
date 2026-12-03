# Devil FOC 可移植电机控制库

本库将电机控制算法与 STM32 外设、驱动芯片、编码器协议和 RTOS 分离。每个 `foc_motor_t` 保存独立的配置、校准结果、控制器状态和遥测数据，两个实例即可控制双电机；不使用动态内存，也没有 HAL、CMSIS 或 RTOS 头文件依赖。

当前支持有位置传感器的三相永磁电机、两相同步电流采样、零偏校准、电角度对齐、电流控制、以 Nm 表示的力矩控制、机械速度外环、位置→速度→电流级联位置环，以及独立设置位置、速度前馈、力矩前馈、刚度和阻尼的阻抗模式。每个级联环路（d/q 电流、速度、位置）的控制算法相互独立、与 FOC 框架解耦，可在 **PID / LADRC 自抗扰 / 边界层滑模** 之间按环切换；阻抗模式绕过位置/速度级联，沿用所选电流环。正常运行时 `Id` 目标为零。中高速无感已提供 SMO+PLL、磁链观测器+PLL、启动和失锁保护，具体范围见 [SENSORLESS.md](SENSORLESS.md)。弱磁、库内电机参数自动辨识和再生制动电阻控制暂未实现。

库的初始化不会使能功率输出。零偏校准、对齐和运行均须通过明确的接口触发。`devil_foc_odrive_d/Board` 提供工作区内的 STM32F405 双电机接入示例。

## 文件与编译

```text
foc_lib/
  include/foc.h           Public API, configuration and instance storage
  include/foc_ctrl.h      Decoupled per-loop control algorithms
  include/foc_observer.h  Motor model and sensorless observers
  include/foc_sensorless.h Sensorless startup and lock supervision
  src/foc.c               State machine, transforms, cascade wiring and SVPWM
  src/foc_ctrl.c          PID / LADRC / SMC implementations
  src/foc_observer.c      SMO / flux observers and PLL
  src/foc_sensorless.c    ALIGN / I-f / takeover / lock-loss state machine
  tests/test_foc.c        Host behavior and closed-loop simulation tests
  tests/test_impedance.c  Hybrid impedance law, lifecycle and compliance tests
  tests/test_current_impedance.c  Current-unit hold/damping, lifecycle and energy tests
  tests/run_host_tests.ps1 Host test build/run entry point
```

将 `src/foc.c`、`src/foc_ctrl.c`、`src/foc_observer.c`、`src/foc_sensorless.c` 加入工程，将 `include` 加入头文件路径，并启用 C99。默认使用标准数学库的 `sinf`、`cosf`、`sqrtf` 和 `fmodf`；GCC 链接时通常需要 `-lm`。库已在本工作区使用 GCC 13.2 严格警告选项执行测试，并用 ARMCC 5 的 Cortex-M4 单精度 FPU 配置单独编译通过。

对于 Cortex-M4，可通过 `foc_port_t.sincos` 提供更快的三角函数实现，减少中断占用。该回调必须以**弧度**为输入，先输出正弦，再输出余弦。例如：

```c
#include "arm_math.h"

static void board_sincos(float angle_rad, float *sine, float *cosine)
{
    *sine = arm_sin_f32(angle_rad);
    *cosine = arm_cos_f32(angle_rad);
}
```

注意 CMSIS 中某些组合正余弦接口使用角度单位，不可直接接入。库内部数学采用 `float`；不要启用破坏 NaN/无穷值检查语义的激进浮点优化。

## 控制模式和单位

| 模式 | 接口 | 输入单位 | 行为 |
| --- | --- | --- | --- |
| 力矩电流 | `foc_set_current(m, iq)` | A，q 轴峰值电流 | 直接控制 `Iq`，受 `current_limit_a` 限制 |
| 力矩 | `foc_set_torque(m, torque)` | N·m | 按 `Iq = torque / torque_constant_nm_per_a` 转换，再限流 |
| 速度 | `foc_set_speed(m, speed)` | 机械 rad/s | 当前配置的速度控制器输出 q 轴电流目标，再进入电流内环 |
| 位置 | `foc_set_position(m, angle)` | 机械 rad | 位置环输出速度目标（限幅 `speed_limit_rad_s`），级联速度环与电流环 |
| 阻抗 | `foc_set_impedance(m, &target)` | rad、rad/s、N·m 及机械刚度/阻尼 | 合成位置力矩、速度阻尼和力矩前馈，直接进入电流环；独立设置速度及力矩上限 |
| 电流阻抗 | `foc_set_current_impedance(m, &target)` | rad、rad/s、A、A/rad、A·s/rad | 合成位置恢复电流、速度阻尼和电流前馈，不要求已知 Kt |

电流单位不是相电流 RMS。`torque_constant_nm_per_a` 必须与库内峰值 `Iq` 的定义一致，正值单位为 N·m/A。默认值为 `0`，此时 Nm 命令返回 `false`；电流、速度、位置和电流阻抗模式仍可使用。不得将不同电流定义下的电机常数直接填入。

速度转换关系为 `rad/s = rpm × 2π / 60`。例如 60 rpm 对应约 6.283185 rad/s。正负电流、力矩和速度均可命令；超出配置范围的有限命令会被钳位并返回 `true`，NaN、无穷值和故障状态下的命令返回 `false`。编码器及对比模式运行时可直接调用以上四种接口，更新目标或切换模式，无需先 STOP/START。速度与位置模式共享正在工作的速度环，因此保留其负载补偿；进入或离开直接电流/力矩模式时清空闲置外环状态，内电流环保持连续。新目标按控制周期生效，接口不隐式规划加速度或位置轨迹，较大目标改变仍可能产生控制瞬态。停止、校准和对齐会清零目标，因此应在校准和对齐完成后重新发送运行目标。纯无感只支持电流/速度，活动期间不允许跨模式切换，也不开放力矩或位置命令。

位置命令按单圈绝对编码器语义处理：目标先被折算到 `[0, 2π)`，运动沿当前角度到目标的最短弧方向进行，因此跨零点命令（如从 6.2 rad 到 0.1 rad）会正向小幅转动。位置环输出为速度目标，受 `speed_limit_rad_s` 限制，即该值同时是位置模式的最大移动速度。位置环按速度环相同的 `speed_divider` 节拍运行，默认 1 kHz。纯 P 位置环配合带积分的速度环即可在阶跃命令与恒定负载下实现零稳态位置误差（保持力矩由速度积分器提供）；`position_loop.ki` 主要用于跟踪斜坡类输入，默认为 0。进入/离开位置模式会清零位置环状态；停止或故障才复位全部环路。

### 阻抗模式：独立设置软硬、速度前馈和力矩前馈

每个电流周期计算：

```text
position_error = shortest_arc(position_desired - position_measured)
torque = stiffness * position_error
       + damping * (velocity_desired - velocity_measured) + torque_feedforward
Iq = limited_torque / Kt
```

刚度 `stiffness_nm_rad` 的单位是 N·m/rad，越大意味着相同位移偏差产生更大的恢复力矩；阻尼 `damping_nm_s_rad` 的单位是 N·m/(rad/s)，作用于期望与实际速度之差。两者范围为 `[0,10000]`，必须按电机和负载选择，范围合法并不保证实机稳定。速度前馈为 `velocity_rad_s`，它独立于 `velocity_limit_rad_s`；`damping=0` 时速度前馈不产生力矩。给固定位置同时设置非零速度/力矩前馈会改变受力平衡，不能保证任意位置、速度和力矩三个目标同时精确实现。

力矩先受命令 `torque_limit_nm` 与全局 `Kt * current_limit_a` 的较小值限制，再进入现有电流环。当实际速度达到正速度上限时抑制正驱动力矩，达到负上限时抑制负驱动力矩，反向制动力矩仍可输出。这个速度上限是**助力速度包络**，不等于轨迹规划或物理超速保护：惯量、外力和反馈延迟仍可能导致越限。要求 `|velocity_rad_s| <= velocity_limit_rad_s <= speed_limit_rad_s`、`|torque_ff_nm| <= torque_limit_nm <= Kt * current_limit_a`，两个命令上限必须为正数，全部字段必须有限。非法整包被拒绝，不会逐字段修正或部分更新。

```c
/* After current calibration and alignment; values are illustrative only. */
foc_impedance_target_t target = {
    .position_rad = 1.0f,
    .velocity_rad_s = 0.0f,
    .torque_ff_nm = 0.0f,
    .stiffness_nm_rad = 0.1f,
    .damping_nm_s_rad = 0.03f,
    .velocity_limit_rad_s = 10.0f,
    .torque_limit_nm = 0.15f
};
bool accepted = foc_set_impedance(&motors[0], &target);
if (accepted && motors[0].state == FOC_STOPPED)
    accepted = foc_start(&motors[0]);
/* In RUNNING, send another complete target to change stiffness/other fields.
 * Serialize each API call with the sampling ISR; the struct is not atomic. */
```

阻抗模式仅支持编码器或编码器+观测器对比，要求已配置正值 Kt。设置命令只接受无故障的 STOPPED/RUNNING 状态，不自动启停桥臂，并保留内电流环状态；较大的命令变化仍可能产生控制瞬态。命令仅存于运行 RAM，不进入 Flash 配置。STOP、故障、校准、对齐、配置更新或离开阻抗模式均清除完整命令；再次启动阻抗模式前必须重新完整下发，`foc_start` 会复验命令。

`position_target_rad` / `position_error_rad` 遥测在阻抗模式也有效，`q_target_a` 是包络和力矩限幅后的合成电流目标。Nm 阻抗没有位置积分：目标 1 rad、恒定负载 0.02 N·m、无前馈时，理想静态平衡位置在刚度 0.1 N·m/rad 下为 0.8 rad，在刚度 0.4 下为 0.95 rad；加入 0.02 N·m 的准确负载前馈可消除该偏差。这种可控柔顺性与原级联位置模式的积分保持行为不同。

### 电流阻抗：未知 Kt 时的位置保持与阻尼

`FOC_MODE_CURRENT_IMPEDANCE=5` 使用独立的 `foc_current_impedance_target_t` 和接口，不改变模式 0..4 或 Nm 字段的含义。每个电流周期计算：

```text
Iq = stiffness_a_rad * shortest_arc(position_rad - position_measured)
   + current_impedance_ki_a_s_rad * integral(shortest_arc(position_rad - position_measured))
   + damping_a_s_rad * (velocity_rad_s - speed_measured) + current_ff_a
```

合成值先检查有限性，再限幅到目标与配置电流限幅的较小值，并应用与 Nm 阻抗相同的助力速度包络。要求 `|current_ff_a| <= target.current_limit_a <= config.current_limit_a`；速度约束与 Nm 阻抗相同。刚度和阻尼范围 `[0,10000]`，两个限幅均须为正数。`Kt=0` 可以正常使用，不将电流量冒充为 Nm。

`current_impedance_ki_a_s_rad` 是普通配置字段（不是外环 `foc_ctrl_cfg_t` 增益），默认 `0`：此时清积分状态并沿用纯 PD 的运算顺序，行为与加入积分前一致。大于 `0` 时每个电流周期累加最短弧位置误差，且只在误差没有把输出继续推入同向限幅（电流限幅或助力速度包络）时累加，反向误差仍可解除饱和。积分状态保存在电机实例中、不序列化；STOP、故障、配置应用、校准/对齐、退出模式或切换目标类型时清零，同模式下更新目标保留。

位置保持可将新鲜的机械角显式作为 `position_rad`，令速度/电流前馈为零，按需要设置刚度和阻尼；调整刚度时保留该位置目标。纯阻尼令刚度、速度前馈及电流前馈均为零，得到 `Iq=-damping_a_s_rad*speed`，静止时不产生位置恢复电流。两种用法均为单圈最短弧语义。

接口仅接受无故障的 STOPPED/RUNNING 编码器或编码器+观测器对象，不自动启动。运行中更新目标保留电流控制器状态，绕过速度/位置环及分频器；运行增益接口仅电流环有效。Nm 阻抗与电流阻抗目标相互清除，STOP、故障、校准、对齐、配置更新及切换至其他模式也清除目标，重新启动前须再次完整下发。目标只在 RAM 中，`foc_config_t` 与持久配置布局保持不变。

编码器输入为原始机械角度与原始机械速度，库同时将两者乘以 `encoder_direction`。控制命令的正方向是转换后的机械正方向。电角度计算为：

```text
mechanical_angle = wrap(raw_encoder_angle * encoder_direction)
electrical_angle = wrap(mechanical_angle * pole_pairs - electrical_offset)
```

对齐确定 `electrical_offset`，不辨识极对数、编码器方向或电流极性。角度建议传单圈弧度值，避免长时间多圈累积造成单精度精度损失。编码器速度估计、协议校验和角度解缠由板级实现。

## 环路算法库与切换

每个级联环路的控制器由独立的算法库 `foc_ctrl`（[foc_ctrl.h](include/foc_ctrl.h)）提供。FOC 框架只负责布线：d/q 电流环共用 `config.current_loop` 一份配置，速度环与位置环各持 `config.speed_loop`、`config.position_loop`，每步把配置直接传给 `foc_ctrl_step()`。算法本身不依赖 FOC、HAL 或 RTOS，可单独复用。

通过每环的 `.algo` 字段独立选择算法（默认全部 `FOC_CTRL_PID`，行为与历史版本逐位一致，`.kd = 0` 时即为原 PI）：

| 算法 | 参数（每环独立） | 特点 |
| --- | --- | --- |
| `FOC_CTRL_PID` | `.kp`、`.ki`、`.kd` | 积分钳位+反算抗饱和；微分取自测量值，无设定值突变踢动 |
| `FOC_CTRL_LADRC` | `.b0`、`.wc`、`.wo` | 一阶线性自抗扰：LESO 估计扰动并前馈抵消，恒定负载零稳态误差；观测器使用**实际施加**的输出，饱和不积分 |
| `FOC_CTRL_SMC` | `.kp`（比例趋近）、`.k_switch`、`.phi` | 边界层准滑模：切换项在 ±`.phi` 内线性化，无抖振；抗扰强，恒定负载下存在有界残差 |

参数含义与量纲详见 `foc_ctrl.h` 头部注释。实机调参必须遵守两条经验：

1. **级联带宽分离**：外环（含 LADRC 的 `wc`/`wo` 与 SMC 的等效刚度 `kp + k_switch/phi`）必须明显低于内环闭环带宽，否则观测器/高增益项会与内环滞后相互激发而振荡。主机测试中的位置环示例（内环约 2.8 rad/s）取 `wc=0.5、wo=3、b0=1` 即出于此。
2. **停机切换**：算法与增益改动应在 `STOPPED` 状态进行；`foc_start` 会复位全部控制器状态。运行中直接改配置虽被库容忍（下一步生效），但旧算法的积分/观测器状态残留可能引起瞬间扰动，板级参数接口也因此拒绝运行中的写入。

## 配置

先调用 `foc_default_config`，再按实际电机与板卡覆盖参数，最后调用 `foc_init`。
配置按"什么时候改"分成五组（与 `foc.h` 中的注释一一对应）：

| 分组 | 字段 | 什么时候改 |
| --- | --- | --- |
| 板级硬件 | `current_period_s` `current_amp_per_count` `adc_max_count` `bus_min_v` `bus_max_v` | 换驱动板 |
| 电机参数 | `pole_pairs` `torque_constant_nm_per_a` `encoder_direction` | 换电机 |
| 三个环路 | `current_loop` `speed_loop` `position_loop` `speed_divider` | 每台电机整定 |
| 电流阻抗 | `current_impedance_ki_a_s_rad` | 固定位置、恒定负载需要消除静差时 |
| 保护限制 | `current_limit_a` `overcurrent_a` `speed_limit_rad_s` `modulation_limit` | 按电机与供电 |
| 校准与对齐 | `alignment_current_a` `alignment_voltage_v` `current_filter_alpha` `calibration_samples` `alignment_ticks` `encoder_timeout_ticks` | 按系统惯量 |

初始化会复制配置；运行期间不能直接修改实例内配置，需要停机后重新初始化并重新校准。

| 参数 | 单位或含义 | 库默认值 |
| --- | --- | --- |
| `current_period_s` | 每次 `foc_step` 的固定周期，s | 0.00005，即 20 kHz |
| `current_amp_per_count` | ADC 每计数对应的电流，A/count，可为负 | 3.3 / (4095 × 0.01 × 20) |
| `adc_max_count` | ADC 满量程码 | 4095 |
| `bus_min_v`, `bus_max_v` | 允许运行与对齐的母线电压范围，V | 6、30 |
| `current_limit_a` | 运行 q 轴目标电流绝对值上限，A | 2 |
| `overcurrent_a` | 原始三相电流过流阈值，A | 4 |
| `torque_constant_nm_per_a` | 峰值 q 轴力矩常数，N·m/A；0 禁用 Nm 命令 | 0 |
| `current_loop.kp/.ki` | d/q 两环 PI 增益（共用一份电流环配置） | 0.5、20 |
| `speed_loop.kp/.ki` | 速度 PI 增益 | 0.02、0.2 |
| `position_loop.kp/.ki` | 位置环增益，输出速度目标 | 5、0 |
| `current_loop.algo` 等 | 每环算法选择，见环路算法库章节 | 全部 `FOC_CTRL_PID` |
| `*.kd`（每环） | PID 微分增益（基于测量），0 为纯 PI | 全部 0 |
| `*.b0/.wc/.wo` | LADRC 参数（每环独立）：输入增益、环带宽、观测器带宽 | 电流 100/1000/5000，速度 10/50/250，位置 1/20/100，仅为起点 |
| `*.k_switch/.phi` | SMC 参数（每环独立）：切换增益、边界层半宽 | 电流 1/0.1，速度 1/0.5，位置 2/0.05，仅为起点 |
| `speed_limit_rad_s` | 速度命令绝对值上限，也是位置环输出上限，机械 rad/s | 100 |
| `speed_divider` | 每多少个电流周期执行一次速度环 | 20，即默认 1 kHz |
| `current_impedance_ki_a_s_rad` | 电流阻抗位置积分增益，A/(rad·s)；0 为纯 PD | 0 |
| `current_filter_alpha` | 电流一阶滤波系数，范围 (0, 1]；1 为不滤波 | 1 |
| `modulation_limit` | 电压矢量相对线性 SVPWM 上限的比例，范围 (0, 1] | 0.90 |
| `alignment_current_a` | 对齐 d 轴电流目标，A，不超过电流限制 | 0.5 |
| `alignment_voltage_v` | 对齐电压矢量额外上限，V | 1 |
| `calibration_samples` | 零偏平均样本数，1～65535 | 1024 |
| `alignment_ticks` | 对齐持续的电流周期数 | 20000，即默认 1 s |
| `encoder_timeout_ticks` | 允许的编码器数据年龄，电流周期数 | 100，即默认约 5 ms |
| `pole_pairs` | 电机极对数 | 7 |
| `encoder_direction` | 原始编码器方向转换，+1 或 -1 | +1 |

**默认电流换算使用 10 mΩ 采样电阻、20 倍放大、3.3 V 参考和 12 位 ADC，仅为示例。** 工作区 ODrive 板配置使用 0.5 mΩ，不能沿用该默认值。对应换算约为 `3.3 / (4095 × 0.0005 × 20) = 0.080586 A/count`。ADC 参考电压、放大器增益、偏置、极性和引脚都须与实际硬件一致；若两路极性不一致，应在板层修正采样接入。

速度命令上限不等同于机械超速保护；外力拖动导致的超速应由应用层检测并处理。软件过流保护也不能代替功率驱动器或硬件比较器的快速保护。

PI 按以下形式积分：

```text
integral += Ki * error * dt
output = Kp * error + integral
```

| 环路 | 误差单位 | 输出单位 | Kp 单位 | Ki 单位 |
| --- | --- | --- | --- | --- |
| d/q 电流内环 | A | V | V/A | V/(A·s) |
| 机械速度外环 | rad/s | A | A/(rad/s) | A/rad |
| 位置外环 | rad | rad/s | 1/s | 1/s² |

上表针对 PID；LADRC 与 SMC 的参数量纲见 `foc_ctrl.h`，各算法输出均被限制在该环原有输出范围内（电流环额外受 d/q 联合矢量限幅）。

电流环 `dt = current_period_s`，速度环与位置环 `dt = current_period_s × speed_divider`。这些 `Ki` 不是已经乘过采样周期的离散积分系数。调整频率时必须同步调整配置，并重新验证闭环稳定性。级联结构要求内环明显快于外环：位置环带宽应低于速度环带宽，实机调参时先整定电流环，再速度环，最后位置环。

电流环对 d/q 联合电压矢量限幅：`|Vdq| ≤ Vbus / √3 × modulation_limit`；发生饱和后，将实际电压与请求电压的差回馈积分器，同时限制积分范围。速度环将输出限制为允许的 q 轴电流并采用同类积分回算。

SVPWM 的 `max(duty) - min(duty) ≤ modulation_limit`，中心注入下最大范围为 `[(1-modulation_limit)/2, (1+modulation_limit)/2]`，允许浮点舍入误差。例如 `modulation_limit=0.65` 对应最宽 `[0.175, 0.825]`。实际低侧采样窗口还取决于 PWM 极性、死区、触发位置、放大器建立时间和 ADC 扫描耗时，需要板级验证。

## API 与状态机

| API | 作用与条件 |
| --- | --- |
| `foc_default_config(config)` | 填入可修改的示例配置 |
| `foc_init(m, config, port)` | 检查配置，复制回调，关闭输出并进入 `FOC_STOPPED` |
| `foc_calibrate_current(m)` | 仅停机可调用；关闭输出并启动 B/C 电流零偏平均 |
| `foc_align(m)` | 需要停机、有效零偏和新鲜编码器；进入 d 轴对齐 |
| `foc_start(m)` | 需要停机、有效零偏、已对齐和新鲜编码器；进入运行 |
| `foc_stop(m)` | 立即请求关闭本电机输出，清空目标和 PI；不清故障 |
| `foc_set_current/torque/speed/position` | 设置控制模式和目标；不会自动使能输出 |
| `foc_impedance_target_valid(config, target)` | 纯校验完整阻抗命令，无状态修改 |
| `foc_set_impedance(m, target)` | STOPPED/RUNNING 完整更新阻抗命令；不自动启停 |
| `foc_current_impedance_target_valid(config, target)` | 校验电流单位阻抗命令；允许 Kt=0 |
| `foc_set_current_impedance(m, target)` | STOPPED/RUNNING 完整更新电流阻抗；与 Nm 目标互斥 |
| `foc_update_encoder(m, angle, speed)` | 发布一份新的有效编码器读数并重置数据年龄 |
| `foc_step(m, sample)` | 固定周期处理状态机、电流环和 PWM |
| `foc_latch_fault(m, bits)` | 锁存外部故障并立即请求关闭输出 |
| `foc_clear_fault(m)` | 仅故障状态可调用；关闭输出并清故障，回到停止状态 |

正常状态转换为：

```text
init -> STOPPED
STOPPED --calibrate_current--> CALIBRATING --enough samples--> STOPPED
STOPPED --align-------------> ALIGNING ----alignment end---> STOPPED
STOPPED --start-------------> RUNNING -----stop------------> STOPPED
any active state --fault---> FAULTED ------clear_fault-----> STOPPED
```

零偏校准在关闭 PWM 时平均 B/C 原始 ADC，均值必须位于 ADC 满量程的 10%～90%；ADC 端点码和超范围码会触发故障。校准完成后不会自动对齐或运行。

对齐在固定电角度零点控制 d 轴电流，前四分之一时间逐步提高电流目标，使用独立的对齐电压上限。结束时将当前机械角度记为电角度参考并停机。电机必须能完成对齐；库按时间结束，无法证明转子已经稳定，也无法识别错误相序。首次上电须低压限流，观察对齐响应和电流方向。

`foc_start` 和 `foc_align` 只改变状态；在下一次 `foc_step` 检查母线、编码器和电流后，库先提交有效 PWM，再请求使能输出。真正启用比较值的硬件时序由板级负责。

任何故障都会清除 `aligned`，清故障后需要重新对齐；ADC 故障还会使零偏无效，需要重新校准。配置错误导致初始化失败时，不能用 `foc_clear_fault` 恢复，必须修正配置并重新初始化。驱动器共享故障、硬件锁存故障或电源异常还可能需要板级复位，库不会自动执行这些操作。

故障位包括 `FOC_FAULT_CONFIG`、`ADC`、`BUS`、`ENCODER`、`OVERCURRENT`、`DRIVER` 和 `NUMERIC`。过流使用滤波前 B/C 电流及重构 A 相电流判断，防止滤波掩盖尖峰。母线范围和编码器超时在对齐、运行状态检查；零偏校准允许在母线未达到运行电压时进行，但输出保持关闭。

## 接入示例

以下片段展示调用次序。校准和对齐是异步过程，等待期间必须继续执行固定周期 `foc_step`，不能在高优先级中断内阻塞等待状态变化。

```c
static foc_motor_t motors[2];

static bool init_motor(unsigned index, const foc_port_t *port,
                       uint8_t pole_pairs, int8_t direction,
                       float amps_per_count, float measured_kt)
{
    foc_config_t config;
    foc_default_config(&config);
    config.pole_pairs = pole_pairs;
    config.encoder_direction = direction;
    config.current_amp_per_count = amps_per_count;
    config.torque_constant_nm_per_a = measured_kt;
    config.modulation_limit = 0.65f;
    return foc_init(&motors[index], &config, port);
}

/* Called once per new encoder sample, in the serialized control context. */
static void on_encoder_sample(unsigned index, float angle_rad, float speed_rad_s)
{
    (void)foc_update_encoder(&motors[index], angle_rad, speed_rad_s);
}

/* Called at exactly the configured current-loop rate. */
static void on_current_sample(unsigned index, uint16_t adc_b, uint16_t adc_c,
                              float bus_voltage, bool driver_fault)
{
    foc_sample_t sample;
    sample.phase_b_adc = adc_b;
    sample.phase_c_adc = adc_c;
    sample.bus_voltage_v = bus_voltage;
    sample.driver_fault = driver_fault;
    foc_step(&motors[index], &sample);
}
```

通过应用命令依次执行：

```c
/* Command 1: keep stepping until STOPPED and current_calibrated is true. */
bool ok = foc_calibrate_current(&motors[0]);

/* Command 2: issue later, with a fresh encoder sample available. */
ok = foc_align(&motors[0]);

/* Command 3: issue only after alignment has completed successfully. */
ok = foc_set_current(&motors[0], 0.5f);
if (ok) ok = foc_start(&motors[0]);

/* Later commands may switch modes while running. Check every result. */
ok = foc_set_speed(&motors[0], FOC_TWO_PI);
ok = foc_set_torque(&motors[0], 0.05f);
/* Position: shortest arc on a single-turn encoder, speed-limited. */
ok = foc_set_position(&motors[0], 1.5f);

/* Each motor has independent state and output callbacks. */
foc_stop(&motors[0]);
```

示例中 `ok` 应由实际命令处理逻辑检查、记录并回报；每行命令代表不同时间收到的请求。第二个电机需独立完成相同校准与对齐过程。

## 多实例与中断约定

每个实例使用自己的 `foc_port_t.context`，通常指向对应 PWM 定时器或板级电机对象。库没有共享的可变全局状态，也不负责 SPI 总线互斥或共享驱动使能脚的引用管理。

**同一电机实例的全部 API 必须串行调用。** 推荐电流 ADC ISR 独占实例，任务侧通过短临界区写入命令和编码器邮箱，ISR 消费邮箱后依次调用 `foc_update_encoder`、命令接口和 `foc_step`。不要在任务中直接调用 `foc_stop` 的同时让 ISR 使用同一个实例。系统级紧急停止可由板层直接清 MOE/关闭 gate，随后由控制上下文锁存库故障。

编码器任务只有读到一份**新且有效**的数据才发布更新。反复调用 `foc_update_encoder` 发布缓存旧值会绕过超时检测。库在更新之间按速度短时预测机械角度，超过 `encoder_timeout_ticks` 后停止运行并报编码器故障。速度估计和通信应在低优先级任务完成，不应把阻塞 SPI、日志或延时加入电流 ISR。

遥测位于 `motor.telemetry`；状态位于 `state/mode/faults/current_calibrated/aligned`。任务读取时应使用板级临界区或一致性快照。遥测不是原子整体；停机后电流、电角度等字段保留最近一次运行值，不代表持续更新的停机测量。

## STM32 移植步骤

1. 配置独立的高级定时器通道、互补 PWM、死区和输出空闲电平；上电保持每个电机的 MOE 关闭。`set_enabled(false)` 必须关闭该电机所有功率 PWM，不能仅将 CCR 写为零。两个电机共享 gate 时，单电机停机应使用独立 MOE；共同硬件故障应由板层关闭两路和共享 gate。
2. 实现 `set_pwm(context, a, b, c)`，将归一化占空比转换成比较值。启用 CCR 预装载，确保三相同时生效；第一次使能时必须先装载正确比较值，再在安全更新边沿使能输出。输出回调须有确定且短的执行时间。
3. 同步采集 B/C 两相电流，保证同一电机两相时间一致。A 相由 `Ia = -Ib - Ic` 重构。两路 ADC 扫描双电机时，核对每个 rank 的引脚、相序及总扫描时间，验证全部采样都位于有效低侧导通窗口。
4. 以实际电流采样事件频率设置 `current_period_s`，每周期调用一次 `foc_step`；同步提交新鲜的母线电压和驱动故障状态。ADC 失步、DMA 停更、PWM 时基丢失和 ISR 超时由板级监控并关闭输出。
5. 校验电流换算、母线分压、编码器协议、极对数和方向，使用独立驱动故障输入/硬件保护。可选择提供 CMSIS 正余弦回调，再测量双电机最坏中断耗时，确认在 CCR 装载截止时间前完成。
6. 先零偏校准，再执行低能量对齐，然后验证小正负电流命令。电流环稳定后再启用速度环，并填入实测力矩常数以使用 Nm 模式。

库只检查每次传入的数据，无法检测外围代码重复使用旧 ADC 值；编码器和母线采样的新鲜度、PWM 触发链、ADC/DMA 错误处理和硬件故障响应是板级责任。两相采样无法覆盖所有故障电流路径，必须结合功率驱动器保护。

## Host 测试与验证边界

在工作区根目录运行：

```powershell
& .\foc_lib\tests\run_host_tests.ps1
# Select another GCC executable when necessary.
& .\foc_lib\tests\run_host_tests.ps1 -Compiler 'D:\toolchain\bin\gcc.exe'
```

脚本采用 `-std=c99 -O2 -Wall -Wextra -Werror -pedantic` 编译，生成文件放在 `.build/`。`test_foc.c` 的 16 组回归覆盖：

- 启停/校准/对齐、故障恢复和双实例相互隔离。
- 编码器超时、母线异常、ADC 端点/偏置异常、未滤波过流、驱动拒绝使能。
- 编码器方向、命令单位、Nm 换算、限流与无效参数。
- 简化 R-L 电流模型和机械转动模型下的电流收敛、正反速度控制及模式切换。
- 位置环闭环：阶跃收敛、最短弧反向、多圈命令折算、恒定负载零稳态误差、积分抗饱和与模式切换清零。
- 算法库单测：PID 抗饱和与恢复、LADRC 扰动抑制/饱和恢复、SMC 收敛与无抖振、非法配置安全返回。
- 算法切换集成：电流/速度/位置环分别运行 LADRC 与 SMC 的闭环收敛、速度环运行中 PID→LADRC 在线切换、非法算法配置初始化失败。
- d/q 联合电压饱和、积分限制、反向命令恢复，以及调制度 0.65 时全角度占空比范围。

`test_impedance.c` 的 9 组回归另外覆盖三项独立力矩贡献、刚度变化、速度前馈与限速分离、双向助力包络和制动、单圈最短弧、Nm/A 双限幅、完整命令拒绝无副作用、重启重新下发、数值故障及 27 种环路算法组合。3 个独立惯量/恒定负载模型验证软硬和平衡偏差，模型假设理想电流执行器，不据此宣称真实电机闭环稳定。runner 同时运行无感算法与 PMSM 模型回归。

`test_current_impedance.c` 的 10 组回归覆盖 Kt=0、三项独立电流贡献、恢复方向、纯阻尼耗散性与无位置锚点、最短弧、电流双限幅、双向速度包络、非法整包拒绝无副作用、两种单位目标互斥、完整生命周期、运行状态连续、仅电流增益可用、数值故障、编码器对比来源和 27 种算法组合。另有正/反向两个理想电流执行器模型检查阻尼过程机械能递减；模型中的电机常数只属于测试模型，不写入库配置，不证明实机电流环稳定或手感。

这些测试验证软件行为，不代表已经完成真实功率板和电机验证。简化模型不包含反电动势耦合、死区、采样延迟、放大器饱和、实际惯量变化或驱动保护时序。实机需确认两台电机的电流方向、相序、编码器方向、校准响应、电流/速度稳定性、再生时母线电压，以及双电机同时运行时的采样窗口和中断最坏耗时。最终限流、增益和速度范围应按具体板卡与电机重新确定。
