# 2026-11-20 电机视图与 USB 离线验证

本轮交付固件 1.7.0 和 `C:/Users/78150/Desktop/Pyhton/devil_foc_tool` 上位机：反馈驱动 2D 转子/仪表、CSV 回放、CDC 批量发送、独立 WinUSB 构建、批量解析/缓存/记录与隐藏页面绘图优化。操作见 [上位机使用说明](../../../devil_foc_tool/TWIN_USB_GUIDE.md)，效果见 完整窗口预览（本地归档 `ui_preview_motor_view/main_window.png`）。

没有枚举/连接物理设备、安装驱动、烧录或功率级测试。本报告中的吞吐是内存路径工作量，不能替代 USB 实测。控制与保护参数、Flash schema2/envelope1 保持兼容；电机算法源码未因本轮功能而修改。

## 交付行为

- 2D 显示角度、位置目标/最短角差、转向、速度、Iq、母线、估算力矩和阻抗指令力矩；每字段过期检查，无感相对角标记，未知 Kt 不伪造力矩。
- 回放支持后台导入、取消、播放、暂停、定位、倍速与轴选择，旧 CSV 元数据缺失显示未知；回放不下发专属设备读取或电机动作。
- 波形与视图共享 mask 并集/最小 divider；取消订阅等待匹配配置确认。原始数据、NaN 断点、统计/导出与降采样绘图区分。
- 默认 CDC；独立 WinUSB HEX，FS 64 字节端点、512 字节应用批次。控制/遥测独立有界队列、控制空间预留、混合积压公平服务。
- USB 完成 token 保证复位前完成只计一次；RX 溢出后通过完整长度/CRC 帧恢复，坏帧内部的文本和嵌套动作不被执行。
- 0x1C/0x90 40 字节统计接口，能力 bit10；GUI/CLI 后端与统计适配，旧帧长度不变。计数器差分处理 uint32 回绕。

## 测试与构建

主机显式白名单 `run_offline_tests.py`：**33 个脚本、299 项检查通过**；除返回码外检查 stderr 的未处理 Traceback。详细结果见 [主机测试 JSON](2026-11-20-host-tests.json)。使用 HOST/.conda/python.exe，未运行任何实时测试或测试发现。

固件使用 GCC13.2、`-Wall -Wextra -Werror` 执行：

```powershell
./tests/run_tests.ps1 -Compiler D:/mingw-w64-gcc-13.2-stable-r40/bin/gcc.exe
./tests/run_transport_tests.ps1 -Compiler D:/mingw-w64-gcc-13.2-stable-r40/bin/gcc.exe
./tests/run_feedback_protocol_tests.ps1 -Compiler D:/mingw-w64-gcc-13.2-stable-r40/bin/gcc.exe
./tests/run_store_tests.ps1 -Compiler D:/mingw-w64-gcc-13.2-stable-r40/bin/gcc.exe
./tests/run_tuning_tests.ps1 -Compiler D:/mingw-w64-gcc-13.2-stable-r40/bin/gcc.exe
./tests/run_pwm_feedback_tests.ps1 -Compiler D:/mingw-w64-gcc-13.2-stable-r40/bin/gcc.exe
../foc_lib/tests/run_host_tests.ps1 -Compiler D:/mingw-w64-gcc-13.2-stable-r40/bin/gcc.exe
```

全部退出 0。包括真实 App/协议、单/双轴板级源码、CDC 回调、生产 WinUSB 类、真实 ST 请求路由的 CDC/WinUSB 两种编译、Flash 掉电模拟、整定和 PWM 反馈。算法库原 16 组、阻抗 9 组及无感植物/故障仿真回归通过。未修改算法库。

Keil ARMCC5.06u7 最终分别完整重建，均 **0 Error(s), 0 Warning(s)**：

| 目标 | Code | RO | RW | ZI | HEX 最后装载地址 |
|---|---:|---:|---:|---:|---|
| CDC `devil_foc_odrive` | 92352 | 4152 | 620 | 111688 | 0x08017A53 |
| WinUSB `devil_foc_odrive_winusb` | 91528 | 4144 | 760 | 107652 | 0x080176CB |

构建命令 `tools/build_keil.ps1 -Transport CDC` / `-Transport WinUSB`。两份 HEX 均通过实际地址检查，未进入从 `0x080C0000` 开始的参数 Flash 区。日志位于 `build/keil_build.log` 和 `build/keil_build_winusb.log`。

## 五轮同工作量基准

同一 `benchmark_pipeline.py --root ... --runs 5`、同一 Python，baseline 使用本轮修改前保存的源码，current 使用交付源码。每轮 20,000 个全 26 通道帧，20,000 条缓存/CSV 样本，15 次可见/隐藏波形刷新。CSV 写入目标是 StringIO，包含序列化 CPU 开销，不是磁盘速度。桌面外部负载不可完全控制。

| 项目 | 基线中位数（最小～最大） | 当前中位数（最小～最大） |
|---|---:|---:|
| 解析/分发 | 69,253（66,660～79,702）帧/s | 158,313（145,373～161,211）帧/s |
| 20k 波形缓存入队 | 160.96（150.04～170.42）ms | 73.36（72.16～85.24）ms |
| 20k CSV 入队 | 127.85（124.92～196.56）ms | 53.59（53.03～65.40）ms |
| 20k CSV 序列化 | 269.57（226.28～340.70）ms | 93.18（92.58～97.05）ms |
| 可见绘图+统计，15 次 | 205.93（191.73～230.51）ms | 175.62（169.29～187.62）ms |
| 隐藏绘图+统计，15 次 | 195.15（181.61～351.11）ms | 0.0066（0.0064～0.0079）ms |

解析约 **2.29 倍**；可见绘图/统计耗时约减少 **15%**，并非 FPS 或实际 USB 吞吐结论。隐藏时跳过绘图/统计，采集持续。原始五轮数据：[baseline](2026-11-20-pipeline-before.json)、[current](2026-11-20-pipeline-after.json)。

## 组合压力正确性

`benchmark_pipeline_stress.py --root BASELINE --output BEFORE`，随后 current `--compare BEFORE --output AFTER`。测试只使用假流和可释放 Event，不访问磁盘设备或 USB：

- 双轴 6,001 样本、6 种 mask、2,200 个 NaN；基线/当前的原始值、元数据、波形值/缺口、ROI 统计和回复 SHA256 完全一致。
- writer 被阻塞且队列饱和时，352 个混合控制回复全部按序交付。
- 显示保留 97 + 丢弃 5,904 = 6,001；记录接受 24 + 丢弃 5,977 = 6,001，释放 writer 后写入 24。
- feed 等待上限 3 秒、writer 看门狗 10 秒，finally 释放与有限清理。单次时间不是五轮性能结论。

证据：[baseline](2026-11-20-stress-before.json)、[current](2026-11-20-stress-after.json)。审查者再次独立运行两套源码，比较通过。

## 审查与维护边界

独立审查发现并修复：订阅取消提前确认、统计回绕、CSV 极端值派生溢出、切轴保留旧确认提示、回放额外设备读取、MS OS 属性请求路由、RX 溢出二进制恢复及完成/复位计数。对应回归已加入；审查报告与修复记录保留在 `C:/Users/78150/Desktop/STM32/.superpowers/sdd/2026-11-20-twin-usb-performance/`。

WinUSB 工程 PID/GUID、Windows10/11 绑定、USB 复位/拔插实际时序、CDC/WinUSB 吞吐、控制 ISR 截止时间及电机行为仍待实机验证。ST 核心中的 MS OS 属性路由是本地补丁，Cube 中间件更新后需保留标记并重跑实际路由测试。录制写入计数不保证断电持久化；回放内存限制针对保留数组，不是进程 RSS。

CDC 测试驱动生产接口和回调，WinUSB 测试还直接驱动生产类；保留的 ST CDC 类底层 `USBD_LL_Transmit` 拒绝/ZLP 失败路径未在本轮端到端覆盖，其原实现忽略底层返回码，异常时可能保持 busy 至 USB 复位。此为既有中间件异常路径边界，不作为已验证的恢复能力；实机验收需包含总线错误和重新枚举恢复。

工作保留于 `codex/twin-usb-performance` 当前目录和原上位机目录，先前未提交功能未重置。保留备份、源文件 SHA 清单与本轮证据；未自动提交、推送或清理用户工作。
