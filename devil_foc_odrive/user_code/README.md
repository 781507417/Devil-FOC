# 单电机 FOC 适配说明

当前版本先使用 CubeMX 已配置的第一套电机资源完成单电机闭环，所有电机相关驱动均为实例接口，后续第二电机不需要复制全局状态或算法代码。

## 当前资源映射

| 功能 | CubeMX 资源 | 用户代码入口 |
|---|---|---|
| 三相互补 PWM | TIM1 CH1/CH1N、CH2/CH2N、CH3/CH3N | `MOTOR_PWM_PORT` + `motor_pwm_write()` |
| 电流采样时刻 | TIM1 CH4，CCR4=3975 | ADC1/ADC3 注入转换外部触发 |
| B/C 相电流 | ADC1 IN10、ADC3 IN11 | `foc_process_current_sample()` |
| 母线及温度原始量 | ADC2 DMA：PA5、PA6、PC5 | `adc_regular_buf[0..2]` |
| 转子位置 | SPI3 + PA15 片选，AS5047 | `AS5047_HandleTypeDef` |
| 栅极驱动 | SPI3 + PC13 片选、PB12 EN_GATE | `DRV8301_HandleTypeDef` |

TIM1 采用 160 MHz 定时器时钟、中心对齐、ARR=4000，对应约 20 kHz 控制周期。控制周期由运行时定时器寄存器计算，不再写死在 FOC 算法中。

## 启动状态机

上电后依次进入：

1. `FOC_CAL`：在三相零输出下累计约 1 秒的两路 ADC 零偏；
2. `FOC_ALIGN`：将对齐电压在 125 ms 内平滑升到 1 V，并保持到 500 ms，记录机械零位；
3. `FOC_STOP`：关闭 DRV8301 的 EN_GATE，等待运行命令；
4. `FOC_RUN`：执行 20 kHz Clarke/Park、电流 PI、矢量限幅和 SVPWM；
5. `FOC_FAULT`：编码器超时、过流或母线电压非法时立即写入安全 PWM 并关闭 EN_GATE。

KEY1 按住时运行、松开时停止；KEY2/KEY3 分别选择 `+2 A/-2 A` 转矩电流；KEY4 的消抖按下沿重新执行电流零偏和电角度对齐。

## 上板前需要确认的参数

集中在 `foc_config_default()` 以及 `main.c` 的 `motor1_config` 覆盖项：

- `pole_pairs`：当前为 7；
- `direction`：当前为 `DIR_CCW`，它表示编码器与相序的安装方向，不是运行方向命令；
- `current_amp_per_count`：按 0.01 Ω、20 V/V、3.3 V ADC 计算；
- `over_current_limit_a`：当前为 7.5 A；
- `current_kp/current_ki`：当前为 0.5/60，应结合电机电阻、电感和实际采样噪声整定；
- `bus_voltage_v`：当前为 12 V。ADC2 的 `VBUS_S` 分压比例尚未在原代码或原理图标注为可确认常数，因此本版本保留 DMA 原始值，没有猜测换算比例。

首次上板建议限流供电、空载测试，并在调试器中观察 `g_foc.state`、`fault_flags`、`motor.i_a/i_b/i_c`、`i_d/i_q`、`u_d/u_q` 和 `saturation_count`。

## 第二电机接入方式

为第二套 CubeMX 资源各创建一个 `FOC`、`AS5047_HandleTypeDef`、`DRV8301_HandleTypeDef` 和 `MOTOR_PWM_PORT`；在第二组同步 ADC 完成中断中调用同一个 `foc_process_current_sample()`。SPI 可共享，但两个编码器应由同一个周期任务顺序读取，避免总线并发。若两套 PWM/ADC 需要相位错开，应在 CubeMX 中用主从定时器同步完成，不要在 RTOS 任务中调度电流环。
