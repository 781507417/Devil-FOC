# 首页动图与来源

首页动图使用当前上位机的 `ScopeTab`、`RotorView` 和 `MotorViewTab` 渲染。三段实测回放采用 2026-11-22 的单轴遥测，其余六段采用合成轨迹。

## 实测回放

| 动图 | 原始记录 | 回放内容 |
| --- | --- | --- |
| `replay-position.gif` | `fw19_position_plus_035_final_profile.json` | +0.35 rad 位置阶跃、电流、速度和转子角度 |
| `replay-speed.gif` | `fw19_speed_plus_3_final_profile.json` | 目标 3 rad/s 的速度启动 |
| `replay-damping.gif` | `fw19_damping_from_speed.json` | 速度运行后切入电流阻尼 |

原始 JSON 来自本地 `live_modes_20261122` 调试记录，固件版本为 1.9.0。仓库中的 [data](data) 保存全部行的显示通道与原始接收时间 `t`，原文件名、SHA-256、行数和固件信息保存在 [sources.json](data/sources.json)。CSV 中的通道掩码来自原始记录，CSV 只包含表头所列的通道。

波形使用原采样值与时间戳，10 fps 逐批显示；转子使用当前回放时刻之前最近的角度样本。回放按 0.25× 播放，末尾停留一秒后从头循环。横轴为相对接收时间。停止态的无效位置目标仅在绘图时留空，CSV 保留原始数值。画面由当前波形与转子组件重新排版渲染，省略采集控件，标注“实测回放”，并非实机录像。

## 模式演示

`motor-current.gif`、`motor-torque.gif`、`motor-speed.gif`、`motor-position.gif`、`motor-impedance.gif`、`motor-current-hold.gif` 展示六种模式的上位机界面。输入是周期合成轨迹，界面标注“离线演示”。示例 Kt 为 0.12 Nm/A，转子形状为示意。轨迹用于展示字段和运动方向，控制性能以实测记录为准。

## 重新生成

安装上位机依赖和支持 PNG、GIF、`palettegen`、`paletteuse` 的 FFmpeg。在有中文字体的桌面环境，从仓库根目录执行以下命令。默认输出为 `docs/images`。

```powershell
python -m pip install -r ./devil_foc_tool/requirements.txt
python ./devil_foc_tool/build_readme_media.py --ffmpeg ffmpeg
```

可用 `--group recordings` 或 `--group modes` 选择生成范围，`--output` 指定输出目录，`--work` 指定临时帧目录。重新导入历史 JSON 时，使用 `--records <live_modes_20261122目录>`，导入的显示数据会写入输出目录下的 `data`。

## 历史静态图片

| 图片 | 来源 |
| --- | --- |
| `live-compliant-hold.png` | 2026-11-22 单轴实机柔顺保持验收时的原始截图 |
| `live-mode-waveforms.png` | 同日零电流、速度、位置和阻尼的遥测汇总 |
| `live-speed-step.jpg` | 同日 `demo.mp4` 的 00:51 截帧 |
| `live-motor-view.jpg` | 同日 `demo2.mp4` 的 00:30 截帧 |
| `motor-*.png` | `capture_motor_gallery.py` 生成的合成遥测截图 |
| `demo-sensorless-monitor.png` | 历史上位机的无感监控离线演示 |
| `demo-current-damping.png` | 历史上位机的阻尼与波形联动离线演示 |

[原分模式调试记录](../../devil_foc_tool/LOOP_MODES_DEBUG_20261122.md) · [返回首页](../../README.md)
