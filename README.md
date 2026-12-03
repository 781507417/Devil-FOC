# Devil FOC

**从电流环到柔顺位置控制，在同一个上位机里看见电机怎么响应。**

面向 STM32F405 的无刷电机 FOC 固件、可移植 C99 控制库和 Windows 调试工具。支持 MKS ODrive Mini 单轴与 ODrive v3.6 双轴配置。

[**下载 Windows 上位机**](https://github.com/781507417/Devil-FOC/releases/tag/devil-foc-tools-20261203) · [固件与接线](devil_foc_odrive_d/README.md) · [USB 协议](devil_foc_tool/PROTOCOL.md) · [实机记录](devil_foc_odrive_d/docs/README.md)

![单轴实机柔顺位置保持，上位机同时显示角度、速度、电流和在线调参面板](docs/images/live-compliant-hold.png)

*单轴实机 · 电流式柔顺位置保持。波形和右侧运行参数来自同一次连接。*

| 实机速度阶跃 · 从约 200 降到 100 rad/s | 实机电机视图 · 反向转动时跟踪位置目标 |
| --- | --- |
| ![速度模式的实机上位机波形，机械速度从约 200 降到 100 rad/s](docs/images/live-speed-step.jpg) | ![单轴实机柔顺保持时的电机视图，显示反馈角、位置目标和误差弧](docs/images/live-motor-view.jpg) |

## 控制模式

电机视图把反馈角度、速度、Iq 和位置目标放在同一页。橙色标记显示位置目标，误差弧标出走最短路径时的角度差。下列六张截图使用**合成遥测**演示界面。

| 电流 · 观察 Iq 和转向 | 恒力矩 · 按 Kt 与 Iq 估算力矩 |
| --- | --- |
| ![电流模式的电机视图离线演示](docs/images/motor-current.png) | ![恒力矩模式的电机视图离线演示](docs/images/motor-torque.png) |
| **速度 · 反馈速度与 RPM** | **位置 · 目标、反馈和最短角误差** |
| ![速度模式的电机视图离线演示](docs/images/motor-speed.png) | ![位置模式的电机视图离线演示](docs/images/motor-position.png) |
| **混合阻抗 · 刚度与阻尼生成力矩指令** | **电流保持 · 用 Iq 实现柔顺保持** |
| ![混合阻抗模式的电机视图离线演示](docs/images/motor-impedance.png) | ![电流保持模式的电机视图离线演示](docs/images/motor-current-hold.png) |

## 从实测波形看响应

![单轴实机的零电流、速度、双向位置阶跃和电流阻尼四组波形](docs/images/live-mode-waveforms.png)

*单轴实机 · 零 Iq 响应、速度跟踪、±0.35 rad 位置阶跃、电流阻尼减速。见 [2026-11-22 分模式调试记录](devil_foc_tool/LOOP_MODES_DEBUG_20261122.md)。*

| 无感观测 · 角度、速度与质量门控 | 示波器联动 · 调整阻尼并观察波形 |
| --- | --- |
| ![无感观测页面离线演示](docs/images/demo-sensorless-monitor.png) | ![阻尼设置和示波器联动离线演示](docs/images/demo-current-damping.png) |
| *离线演示* | *离线演示* |

## 快速开始

1. 下载并解压完整的 Windows x64 ZIP，运行 `DevilFOC.exe`。离线检查可在同一目录运行 `devil_cli.exe --demo info`。
2. 有板卡时，按 [连接与 USB 指南](devil_foc_tool/TWIN_USB_GUIDE.md) 读取固件版本、轴数、状态和诊断。电机视图支持只读反馈和 CSV 回放。
3. 构建固件前按[板级说明](devil_foc_odrive_d/README.md) 选择硬件变体。从仓库根目录运行：

   ```powershell
   ./devil_foc_odrive_d/tools/build_keil.ps1 -MotorCount 1
   ./devil_foc_odrive_d/tools/build_keil.ps1 -MotorCount 2
   ```

## 板卡与验证状态

| 板卡 | 源码默认频率 | 实机记录 |
| --- | --- | --- |
| MKS ODrive Mini · 单轴 | 20 kHz | `1.10.1` 完成低电流双向位置阶跃。当前源码 `1.10.13` 的 20 kHz 位置启动触发过 PWM 截止保护。 [时序记录](devil_foc_odrive_d/docs/benchmarks/2026-12-03-single-20khz-timing.md) |
| ODrive v3.6 · 双轴 | 10 kHz | 已完成低功率逐轴试转和无编码器电气扫频。双轴同时运行与无感闭环接管仍待实机验证。 [双轴记录](devil_foc_odrive_d/docs/benchmarks/2026-12-03-dual-10khz-bringup.md) |

## 源码和文档

- [板级固件](devil_foc_odrive_d/README.md) · PWM/ADC、SPI 反馈、保护、整定、CDC 与 WinUSB。
- [FOC 控制库](foc_lib/README.md) · 电流、速度、位置与阻抗控制，PID、LADRC、SMC 可按环选用。
- [Windows 上位机](devil_foc_tool/README.md) · GUI、CLI、在线增益、波形、CSV 记录和回放。
- [早期架构与工程演进](ARCHITECTURE.md) · 历史工程、重构背景与目录说明。
- [首页图片来源](docs/images/README.md) · 实机资料出处及离线截图复现方式。

项目从 `STM32` 仓库的 `FOC/Devil FOC` 迁出。迁入基线对应 [原提交 `d154ac9`](https://github.com/781507417/STM32/commit/d154ac921fa1c021afa3f8d3c6ec030c6bf71cc0)。
