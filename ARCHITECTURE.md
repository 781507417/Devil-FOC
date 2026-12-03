# Devil FOC 工作区

> 本文保留早期重构期间的架构与备份说明。当前功能、引脚、构建和实机验证范围见[项目首页](README.md)与[固件说明](devil_foc_odrive_d/README.md)。

面向多种硬件板卡的 FOC（磁场定向控制）项目。当前维护入口为 **STM32F405 单轴/双轴固件**（`devil_foc_odrive_d`）、**可移植控制库**（`foc_lib`）和 **上位机**（`devil_foc_tool`）。

- [工程现状报告](devil_foc_odrive_d/工程现状.md):全部子工程的演进、实现状态、构建结果与待办汇总(位于主工程目录)。
- [工程 README](devil_foc_odrive_d/README.md):双电机接线、引脚、参数、USB 命令、Keil 构建和上板验证。
- [文档索引](devil_foc_odrive_d/docs/README.md) 汇总协议、实测记录和已知时序限制。
- [上位机](devil_foc_tool/README.md) 提供 GUI、CLI、Windows 打包和离线验证。
- [FOC 库 README](foc_lib/README.md):控制库的完整 API 说明、单位约定、状态机与移植步骤。
- [原始代码备份](backups/README.md):重构前的 `_d` 用户源码与项目配置。

## 目录总览

| 目录 | 定位 | 状态 |
| --- | --- | --- |
| `foc_lib` | 可移植 FOC 控制核心(C99,无 HAL/RTOS 依赖)与主机测试 | 维护中 |
| `devil_foc_odrive_d` | 双电机参考实现(App/Board 分层 + USB CDC) | 维护中 |
| `devil_foc_odrive` | 单电机中间版本,硬件回调抽象的雏形 | 本地历史,远端不发布 |
| `devil_foc` | 最早的 F407 调试工程,引用顶层 `user_code` | 本地历史,远端不发布 |
| `devil_foc_stm32F407`、`devil_foc_drv8303` | F407 精简/驱动变体(后者驱动为空壳) | 本地历史,远端不发布 |
| `user_code` | 早期共享算法(GBK) | 本地历史,远端不发布 |
| `backups`、`.vscode` | 重构前归档、编辑器配置 | 归档 |

公开远端只发布 `devil_foc_odrive_d`、`foc_lib`、`devil_foc_tool` 及其文档。上表中的历史工程仍保存在开发者本地工作区，并由 `.gitignore` 排除，不会因本地构建或调试重新进入 Git。

## 代码框架

当前维护部分采用四层结构,控制算法与硬件完全解耦:

```text
┌─────────────────────────────────────────────────────────────┐
│ App 应用层  devil_foc_odrive_d/App                          │
│   motor_app.c  USB CDC 文本命令解析、收发队列                │
├─────────────────────────────────────────────────────────────┤
│ Board 板级层  devil_foc_odrive_d/Board                       │
│   motor_board.c   PWM 启停/采样调度/命令邮箱/共享故障       │
│   motor_devices.c AS5047 编码器 + DRV8301 栅极驱动 SPI 协议  │
│   board_config.h  全部板卡与电机参数(唯一参数入口)         │
├─────────────────────────────────────────────────────────────┤
│ foc_lib 算法层(可移植,不依赖下面的硬件层)                │
│   foc.c  状态机 · Clarke/Park · 电流/速度 PI · SVPWM · 保护 │
├─────────────────────────────────────────────────────────────┤
│ Core/USB_DEVICE/Middlewares 芯片层                           │
│   HAL 外设初始化 · 中断入口 · FreeRTOS · USB CDC            │
└─────────────────────────────────────────────────────────────┘
```

运行时数据流(双电机对称,以 M0 为例):

```text
USB 主机 ──CDC──▶ motor_app_receive()──▶ 环形缓冲 ──▶ motor_app_poll()(命令任务)
                     │ 解析 "m0 current 0.2"            │ motor_board_command() 写命令邮箱
                     ▼                                  ▼
              USB 发送队列 ◀── reply()          20 kHz ADC 注入中断(ISR)
                                                         │ 消费邮箱命令(在 ISR 内执行 foc_* 调用)
AS5047/DRV8301 ◀──SPI── motor_board_service()(1 kHz 任务)│ 消费编码器邮箱 → foc_update_encoder()
                                                         ▼
                                            foc_step() → set_pwm/set_enabled 回调
                                                         ▼
                                              TIM1(M0)/TIM8(M1) 互补 PWM → 电机
```

- 电流环随板型默认运行在单轴 20 kHz 或双轴 10 kHz，ISR 预算分别为 30 µs 和 55 µs。PWM 写截止另按实际计数检查。默认速度环 1 kHz，SPI 事务统一由服务任务执行。
- 上电两轴均为 `STOPPED`,不自动校准/对齐/启动;所有状态迁移只能由 USB 命令触发。

## 核心接口

### foc_lib 公共 API(`foc_lib/include/foc.h`)

每种电机一个 `foc_motor_t` 实例;同一实例的全部 API 必须串行调用(推荐在其电流 ADC ISR 内)。

| 函数 | 作用与前置条件 |
| --- | --- |
| `foc_default_config(foc_config_t *c)` | 填入示例配置(20 kHz、7 极对、modulation 0.90 等),须按实际电机覆盖 |
| `foc_init(m, &config, &port)` | 校验配置、复制回调、关输出,进入 `FOC_STOPPED`;配置非法返回 `false` |
| `foc_calibrate_current(m)` | 仅停机态可调;PWM 关闭下平均 B/C 零偏(偏置须在满量程 10%~90%) |
| `foc_align(m)` | 需停机 + 已校准 + 编码器新鲜;d 轴电流对齐,结束时记录电角度零位 |
| `foc_start(m)` | 需停机 + 已校准 + 已对齐 + 编码器新鲜;进入 `FOC_RUNNING` |
| `foc_stop(m)` | 立即关本电机输出,清目标与 PI;不影响另一轴,不清故障 |
| `foc_set_current(m, iq_A)` | 电流模式,q 轴峰值电流目标,限幅于 `current_limit_a` |
| `foc_set_torque(m, Nm)` | 力矩模式,`Iq = Nm / Kt`;`Kt=0` 时返回 `false` |
| `foc_set_speed(m, rad_s)` | 速度模式,机械速度目标,PI 外环限流输出 |
| `foc_update_encoder(m, angle, speed)` | 仅在拿到**新且有效**的编码器数据时发布;重放旧值会绕过超时检测 |
| `foc_step(m, &sample)` | 每个电流周期恰调用一次;`foc_sample_t` 含 B/C 相 ADC 码、母线电压、驱动故障 |
| `foc_latch_fault(m, bits)` / `foc_clear_fault(m)` | 外部故障锁存(立即关输出)/ 清故障(ADC 故障后须重新校准) |

硬件移植只需实现 `foc_port_t` 的三个绑定:

```c
typedef struct {
    void *context;                                        /* 通常指向 TIMx */
    void (*set_pwm)(void *ctx, float a, float b, float c); /* 归一化占空比 [0,1] */
    bool (*set_enabled)(void *ctx, bool enabled);          /* 关闭必须清 MOE,不能只写 0 */
    void (*sincos)(float rad, float *s, float *c);         /* 可选,CMSIS-DSP 加速 */
} foc_port_t;
```

状态机与故障位:`STOPPED → CALIBRATING/ALIGNING/RUNNING/FAULTED`;故障位含 `CONFIG/ADC/BUS/ENCODER/OVERCURRENT/DRIVER/NUMERIC`。任何故障清除 `aligned`,需重新对齐。

### Board 板级接口(`devil_foc_odrive_d/Board/Inc`)

| 接口 | 说明 |
| --- | --- |
| `motor_board_init(void)` | 初始化双电机 `foc_motor_t`、编码器/驱动、EN_GATE、同步启动 TIM1→TIM8 载波并武装注入 ADC |
| `motor_board_service(void)` | 由唯一 SPI 服务任务约 1 kHz 调用:读双编码器、差分测速写邮箱、轮询双驱动状态 |
| `motor_board_command(motor, cmd, value)` | 投递一条命令到该轴邮箱(每轴仅缓存一条);忙/非法参数返回 `false` |
| `motor_board_status(motor, &status)` | 临界区快照:状态、模式、故障位、校准/对齐标志、遥测、命令执行结果 |
| `motor_board_emergency_stop(void)` | 硬件级急停:清两路 MOE/AOE 并拉低共享 EN_GATE,可从异常处理中调用 |
| `motor_board_check_deadline(irq_start)` | ADC IRQ 退出时检查执行耗时,超 20 µs 判故障 |
| `g_motors[]`、`g_current_sample_count`、`g_current_isr_max_cycles` | 调试观测变量 |

### 设备驱动接口(`motor_devices.h`)

| 接口 | 说明 |
| --- | --- |
| `motor_encoder_init/read` | AS5047:读补偿角 [0,2π);含奇偶校验、ERRFL 锁存错误读取 |
| `motor_driver_init/configure/status` | DRV8301:配置 6-PWM、增益 20、latched OCP、60 mV VDS 门限;全部寄存器写后读回校验 |

约束:阻塞式 SPI 事务,仅允许在同一个服务任务串行调用,禁止 ISR/并发;SPI 须为 16 位、模式 1、≤10 MHz。

### 应用接口与 USB 命令(`motor_app.h`)

| 接口 | 说明 |
| --- | --- |
| `motor_app_receive(data, len)` | 仅在 USB CDC 接收回调(生产者)调用 |
| `motor_app_poll()` | 仅在应用任务(消费者)周期调用;限制单次 256 字节预算 |

USB CDC 文本命令(每行 CR/LF 结束,最长 95 ASCII 字符;`m0`/`m1` 选轴):

| 命令 | 含义 |
| --- | --- |
| `help` | 帮助 |
| `m0 status` | 状态/故障位/校准对齐标志/Iq/速度/Vbus/上一条命令结果 |
| `m0 calibrate` / `m0 align` | 电流零偏校准 / 电角度对齐(会给电机通电) |
| `m0 current 0.2` / `m0 torque 0.01` / `m0 speed 1.0` | 设目标(A / Nm / rad·s⁻¹) |
| `m0 start` / `m0 stop` / `m0 clear` | 启动 / 单轴停机 / 清软件故障 |

控制命令回 `QUEUED` 仅表示入队,实际在电流 ISR 执行;随后用 `status` 的 `command_count`、`last_command_ok` 确认结果。完整调试时序与示例见[工程 README](devil_foc_odrive_d/README.md)。

## 构建与测试

在独立仓库根目录执行:

```powershell
powershell -ExecutionPolicy Bypass -File .\devil_foc_odrive_d\tools\build_keil.ps1   # Keil 固件
powershell -ExecutionPolicy Bypass -File .\foc_lib\tests\run_host_tests.ps1          # 控制库主机测试(需 GCC)
powershell -ExecutionPolicy Bypass -File .\devil_foc_odrive_d\tests\run_tests.ps1    # 板级协议测试(需 GCC)
```

Keil 默认路径 `D:\Keil_v5\UV4\UV4.exe`,工程 `devil_foc_odrive_d/MDK-ARM/devil_foc_odrive.uvprojx`,日志 `build/keil_build.log`。当前全量构建 **0 Error / 0 Warning**。也可在 Keil 中直接 Rebuild。源码以相对路径引用顶层 `foc_lib`,移动工程须保持相对目录关系。

## 注意事项

- 新工程上电保持停止;第二路 AS5047 CS 暂定 PB6。极对数、编码器方向、电流采样极性及力矩常数须按实际电机确认(见 `Board/Inc/board_config.h`)。
- 源码编译与主机测试不能替代功率级实机测试;首次上电流程见[工程 README](devil_foc_odrive_d/README.md)"首次上电验证"。
- 未实现项:位置环、制动电阻、温度保护、通信看门狗、参数 Flash 持久化;完整清单见[工程现状报告](devil_foc_odrive_d/工程现状.md)。
- 维护源码采用 UTF-8、英文代码注释;中文说明放在 README。历史 `user_code` 为 GBK 编码,PowerShell 读取时显式指定 `Get-Content -Encoding`,避免旧版默认编码引起乱码。
