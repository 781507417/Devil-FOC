# Devil FOC 文档索引

## 使用与构建

- [固件 README](../README.md) 汇总单轴和双轴构建、板型、通道与限制。
- [工程现状](<../工程现状.md>) 与 [接口说明](<../接口与调用说明.md>) 描述模块职责和接口。
- [上位机与 Windows 打包](../../devil_foc_tool/README.md) 提供 GUI、CLI、离线自检和打包入口。
- [USB 协议](../../devil_foc_tool/PROTOCOL.md) 提供通用帧格式和电气扫频布局。各扩展的逐字段契约存放于 [specs](superpowers/specs/)。

## 调试记录

| 日期 | 记录 | 结论边界 |
| --- | --- | --- |
| 2026-12-03 | [单轴 20 kHz 实机对照](benchmarks/2026-12-03-single-20khz-timing.md) | 新固件位置启动仍触发截止保护，单轴实机已恢复原 1.10.1 |
| 2026-12-03 | [双轴板 10 kHz 实机复测](benchmarks/2026-12-03-dual-10khz-bringup.md) | 停机自检通过，M0 电气扫频有可重复响应，两轴闭环并发未验收 |
| 2026-12-01 | [双轴支持离线加固](benchmarks/2026-12-01-dual-offline-hardening.md) | 编码器、ADC 与 PWM 保护回归，含 Q 格式评估方向 |
| 2026-11-30 | [双轴编码器片选与参数](benchmarks/2026-11-30-odrive-v36-encoder-cs.md) | 旧版本逐轴短时速度和正向位置验证 |
| 2026-11-30 | [400 KV 无感启动试验](benchmarks/2026-11-30-odrive-v36-400kv-startup.md) | 候选模型及失败现场，闭环接管未验收 |
| 2026-11-29 | [无编码器电气扫频](benchmarks/2026-11-29-odrive-v36-dual-sensorless.md) | 双轴零差分对照与表观阻抗 |
| 2026-11-22 | [电流保持和阻尼功能验证](benchmarks/2026-11-22-current-haptics-firmware-verification.md) | 历史构建、协议与回归结果 |
| 2026-11-20 | [USB 和上位机性能验证](benchmarks/2026-11-20-twin-usb-verification.md) | 离线吞吐、绘图和录制数据 |

[历史执行计划](superpowers/plans/) 保留各时间点的测试范围和命令。旧文档中的镜像名称、上位机现场目录和本机日志属于当时的本地归档。正式构建由源码复现，仓库保留可分享的摘要和必要的样本数据。Flash 全量备份、现场原始采集与调试器会话配置保存在工作区外。
