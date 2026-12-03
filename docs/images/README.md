# 首页图片来源

| 图片 | 数据来源 |
| --- | --- |
| `live-compliant-hold.png` | 2026-11-22 单轴实机，固件 1.9.0，电流式柔顺位置保持验收时的原始上位机截图。 |
| `live-mode-waveforms.png` | 同日单轴遥测汇总，含零电流、速度、位置和阻尼。见[原调试记录](../../devil_foc_tool/LOOP_MODES_DEBUG_20261122.md)。 |
| `live-speed-step.jpg` | 2026-11-22 单轴实机上位机录像 `demo.mp4` 的 00:51 截帧，展示速度设定切换及 Iq 响应。 |
| `live-motor-view.jpg` | 同日上位机录像 `demo2.mp4` 的 00:30 截帧，展示电流式柔顺保持的编码器反馈。 |
| `motor-*.png` | 本仓库电机视图渲染的六种模式，数值为合成遥测。 |
| `demo-sensorless-monitor.png` | 历史上位机的无感监控页面，使用离线演示数据。 |
| `demo-current-damping.png` | 历史上位机的阻尼与波形联动页面，使用离线演示数据。 |

安装[上位机依赖](../../devil_foc_tool/README.md)后，在仓库根目录运行以下命令即可重新生成六张电机视图。建议使用带有中文字体的桌面 Python 环境。

```powershell
python ./devil_foc_tool/capture_motor_gallery.py
```
