# Devil FOC 上位机

适用于 MKS ODrive Mini 单轴和 ODrive v3.6 双轴。GUI 根据固件 INFO 的轴数显示相应控制页，按能力位启用无感、Flash、在线增益、阻抗等接口。CDC 和 WinUSB 使用同一套二进制协议。

- [USB 协议及字段定义](PROTOCOL.md)
- [连接、电机视图和 USB](TWIN_USB_GUIDE.md)
- [波形、导出和连续记录](SCOPE_RECORDING_GUIDE.md)
- [实机操作流程与控制模式](LIVE_DEBUG_GUIDE.md)

## Windows 便携包

解压完整 ZIP，运行 `DevilFOC.exe`。命令行可在同一目录运行 `devil_cli.exe --help`，或用 `devil_cli.exe --demo info` 做无硬件握手验证。两个 EXE 共用 `_internal` 运行库目录。

## 从源码运行

在 Python 3.10 或更高版本的环境执行：

```powershell
python -m pip install -r requirements.txt
python main.py
python devil_cli.py --demo info
python run_offline_tests.py
```

上位机支持状态与诊断、电流、力矩、速度、位置和两类阻抗模式，以及曲线与 CSV 记录、整定任务、Flash 配置、无感观察和启动、运行增益与通信统计。柔顺电流位置积分需固件 1.10.1 或更新版本。先用 `info`、`status 0` 和 `diag 0` 确认对应板卡，再操作电机。写参数只改 RAM，保存需显式执行。USB 断开不会自动停止普通闭环。

## 重新打包

在 64 位 Windows 的独立 Python 环境执行：

```powershell
python -m pip install -r requirements-build.txt
./build_windows.ps1
```

构建脚本先运行打包后的 GUI 自检和 CLI 模拟握手，再生成 `build/windows/DevilFOC-Windows-x64.zip` 与 SHA-256。CLI 和 GUI 的实机验证范围见固件工程的文档索引。

`profiles/offline_20261123/` 存放历史候选增益。现场电角度零位、配置备份、串口采样和临时脚本保存在调试工作区。
