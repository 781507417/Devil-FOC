<div align="center">

# Devil FOC

**无刷电机控制 · 从电流环到柔顺位置**

STM32F405 固件 · 可移植 C99 算法库 · Windows 调试工具

[下载 Windows 上位机](https://github.com/781507417/Devil-FOC/releases/tag/devil-foc-tools-20261203) · [固件与接线](devil_foc_odrive_d/README.md) · [USB 协议](devil_foc_tool/PROTOCOL.md) · [调试记录](devil_foc_odrive_d/docs/README.md)

</div>

![单轴位置阶跃实测回放，波形与转子角度随记录时间更新](docs/images/replay-position.gif)

<p align="center"><b>位置目标改变时，看见电流、速度和转子角度怎样响应。</b><br>单轴 +0.35 rad 位置阶跃 · 2026-11-22 实测遥测 · 0.25× 慢放</p>

| 控制 | 调参 | 观察 |
| :--- | :--- | :--- |
| 电流、力矩、速度、位置、混合阻抗、电流保持 | 按环选择 PID / LADRC / SMC，在线修改增益，执行整定任务 | 多通道波形、统计分析、CSV 记录与回放、转子视图 |

## 实测回放

从历史单轴调试记录回放到当前上位机组件，保留原始采样值和时间戳。动图按 **0.25×** 播放，末尾停留后重新开始。

| 速度跟踪 · 目标 3 rad/s | 电流阻尼 · 从转动到减速 |
| :--- | :--- |
| [![速度闭环启动实测回放](docs/images/replay-speed.gif)](docs/images/replay-speed.gif) | [![速度模式切入电流阻尼后的实测回放](docs/images/replay-damping.gif)](docs/images/replay-damping.gif) |

[原始分模式记录](devil_foc_tool/LOOP_MODES_DEBUG_20261122.md) · [动图来源与复现](docs/images/README.md) · [回放数据](docs/images/data)

## 六种控制模式

| 模式 | 运行目标 | 适用场景 |
| :--- | :--- | :--- |
| 电流 | Iq / A | 电流环调试与转矩电流控制 |
| 恒力矩 | 力矩 / Nm | 配置有效 Kt 后的力矩指令 |
| 速度 | 角速度 / rad/s | 正反转、速度跟踪 |
| 位置 | 单圈目标 / rad | 最短路径定位 |
| 混合阻抗 | 位置、速度与力矩前馈、刚度、阻尼 | 力矩域柔顺交互 |
| 电流保持 / 阻尼 | 位置、刚度、阻尼与电流上限 | 电流域柔顺保持、阻尼手感 |

<details>
<summary><b>展开六种模式的电机视图动图</b></summary>

以下动图用**合成轨迹**演示上位机的角度、转向、目标和误差显示。力矩数值按示例 Kt 换算，图中持续显示“离线演示”。

| 电流 | 恒力矩 |
| :--- | :--- |
| [![电流模式合成轨迹](docs/images/motor-current.gif)](docs/images/motor-current.gif) | [![恒力矩模式合成轨迹](docs/images/motor-torque.gif)](docs/images/motor-torque.gif) |
| **速度** | **位置** |
| [![速度模式合成轨迹](docs/images/motor-speed.gif)](docs/images/motor-speed.gif) | [![位置目标与反馈角差的合成轨迹](docs/images/motor-position.gif)](docs/images/motor-position.gif) |
| **混合阻抗** | **电流保持 / 阻尼** |
| [![混合阻抗合成轨迹](docs/images/motor-impedance.gif)](docs/images/motor-impedance.gif) | [![电流保持合成轨迹](docs/images/motor-current-hold.gif)](docs/images/motor-current-hold.gif) |

</details>

## 开始使用

**Windows 便携包**

下载并解压完整 ZIP，运行 `DevilFOC.exe`。GUI 与 CLI 共用 `_internal` 目录。打开终端可先进行离线握手检查。

```powershell
./devil_cli.exe --demo info
```

[下载便携包](https://github.com/781507417/Devil-FOC/releases/tag/devil-foc-tools-20261203) · [USB 连接与电机视图](devil_foc_tool/TWIN_USB_GUIDE.md) · [波形和记录](devil_foc_tool/SCOPE_RECORDING_GUIDE.md)

<details>
<summary><b>从源码启动上位机与构建固件</b></summary>

在仓库根目录安装上位机依赖并启动。

```powershell
python -m pip install -r ./devil_foc_tool/requirements.txt
python ./devil_foc_tool/main.py
```

安装 Keil 后，按板卡选择构建命令。脚本生成对应的独立输出目录。

```powershell
# MKS ODrive Mini，单轴，默认 20 kHz
./devil_foc_odrive_d/tools/build_keil.ps1 -MotorCount 1

# ODrive v3.6，双轴，默认 10 kHz
./devil_foc_odrive_d/tools/build_keil.ps1 -MotorCount 2
```

[板级配置与接线](devil_foc_odrive_d/README.md) · [上位机源码与打包](devil_foc_tool/README.md)

</details>

## 硬件与验证进展

| 板卡 | 默认频率 | 当前记录 |
| :--- | :--- | :--- |
| **MKS ODrive Mini** · 单轴 | 20 kHz | `1.10.1` 已完成低电流双向位置阶跃。当前源码 `1.10.13` 的位置启动仍有 PWM 截止保护触发问题。[时序记录](devil_foc_odrive_d/docs/benchmarks/2026-12-03-single-20khz-timing.md) |
| **ODrive v3.6** · 双轴 | 10 kHz | 已完成低功率逐轴试转和无编码器电气扫频。双轴同时运行与无感闭环接管仍待实机验证。[双轴记录](devil_foc_odrive_d/docs/benchmarks/2026-12-03-dual-10khz-bringup.md) |

首页实测动图来自 **2026-11-22 单轴固件 1.9.0** 的历史记录。当前固件的适用范围以对应板卡的调试记录为准。

## 源码与文档

| 入口 | 内容 |
| :--- | :--- |
| [板级固件](devil_foc_odrive_d/README.md) | PWM/ADC、SPI 反馈、保护、整定、CDC 与 WinUSB |
| [FOC 控制库](foc_lib/README.md) | C99 控制核心、单位约定、状态机与移植接口 |
| [Windows 上位机](devil_foc_tool/README.md) | GUI、CLI、参数管理、波形与文件回放 |
| [USB 协议](devil_foc_tool/PROTOCOL.md) | 帧格式、命令、遥测、参数与能力位 |
| [调试记录索引](devil_foc_odrive_d/docs/README.md) | 实机证据、离线回归与已知问题 |
| [架构与演进](ARCHITECTURE.md) | 分层设计与历史工程归档 |

项目由 `STM32/FOC/Devil FOC` 迁出。[迁入基线 d154ac9](https://github.com/781507417/STM32/commit/d154ac921fa1c021afa3f8d3c6ec030c6bf71cc0)
