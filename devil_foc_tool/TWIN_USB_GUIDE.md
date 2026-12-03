# 电机视图与 USB 传输（固件 1.7）

后续波形/记录交互已升级为独立记录订阅，最新操作见 [波形与记录使用说明](SCOPE_RECORDING_GUIDE.md)。本页保留电机视图、回放与传输说明。

## 电机视图

在新增的“电机视图”页选择轴，点击“开始显示”。该操作只订阅反馈，不启动、停止电机或改控制参数。蓝色转子跟随机械角，橙色标记为有效位置目标与最短角差；方向来自实测速度符号。右侧显示角度、rad/s/RPM、Iq、母线、Kt×Iq 估算力矩及阻抗指令力矩。

这是反馈驱动的状态示意，不是机械预测仿真。极数与箭头长度只作示意；高速时可能视觉混叠。缺少 Kt 时不显示估算力矩；反馈超过 1.5 秒或未知时显示过期/不可用。纯无感角度明确标为相对角，不能作为绝对位置。故障、停机、会话与反馈源变化会使不再有效的目标失效。

波形页与电机视图共享各轴采集：通道取并集，分频取较小值。关闭其中一页的采集只撤销该页需求，另一页可继续接收。切换标签页暂停隐藏页绘图和统计，后台采集与记录继续。页面配置需等匹配的 ACK 后才显示确认；超时不自动重发。

## CSV 回放

点击“载入 CSV”，加载后可播放/暂停、拖动进度、选择轴和播放倍速。回放使用独立数据模型，不使用在线 Kt 或反馈源，不插值生成未采到的运动。旧 CSV 缺少状态/模式等字段时显示未知；时间倒退和会话变化分段显示。回放操作不会下发电机命令；已有在线采集及应用公共状态轮询可继续。

导入在后台线程完成，最多 100 万行、保留数值数组预算 128 MiB；这不是整个进程内存上限。支持取消；本地文件系统阻塞时关闭窗口会等待导入线程退出。回放只读取本地 CSV。

## CDC 与可选 WinUSB

默认选择 USB CDC，现有 COM 串口工具继续可用。WinUSB 是另一份固件构建，不是 CDC+WinUSB 复合设备。两种固件使用相同帧协议和控制功能。

固件目录下构建：

```powershell
./tools/build_keil.ps1 -Transport CDC
./tools/build_keil.ps1 -Transport WinUSB
```

输出分别为 `MDK-ARM/devil_foc_odrive/devil_foc_odrive.hex` 和 `MDK-ARM/devil_foc_odrive_winusb/devil_foc_odrive_winusb.hex`。构建脚本验证参数 Flash 扇区保留。

WinUSB 固件提供 MS OS 1.0 描述符，工程 VID/PID 为 `0483:5741`（CDC 为 `0483:5740`），接口 GUID 为 `{B616B6D5-13B6-4BC5-BF26-72AF647C3A17}`。这些是工程标识，量产需使用合法分配的标识。Windows 实际绑定与枚举尚待设备验收；本轮没有安装驱动。

| 环境 | 路径 | 当前验证程度 |
|---|---|---|
| Windows 10/11 x64 | CDC + pyserial | 原兼容路径；本轮离线回归通过，未重新连接实机 |
| Windows 10/11 x64 | WinUSB + 系统 winusb.dll/SetupAPI | ctypes 布局、假 DLL 生命周期与协议离线通过；真实绑定/枚举/传输待验收 |
| 32 位 Python / 其它系统 | WinUSB | 未验收；非 Windows 明确拒绝，优先使用 CDC |

有设备后的部署顺序：编译并确认对应 HEX，在功率级保持停机的条件下按原有烧录流程加载所选固件；重插 USB，先在设备管理器核对 VID/PID 与驱动绑定，再在 GUI 刷新接口并执行只读 INFO/传输统计。WinUSB 预期使用系统驱动和 MS OS 描述符绑定；若未出现接口，保留设备管理器信息与描述符记录，检查驱动绑定/描述符缓存，再决定专用 INF 或驱动安装方案。本版没有执行或提供未经验证的自动驱动替换。CDC/WinUSB 两个固件需分别确认，不能同时作为两路端口使用。

固件对 ST `usbd_ctlreq.c` 增加了精确的 MS OS 属性请求路由。Cube 更新中间件后必须保留该标记补丁，并重跑 CDC/WinUSB 两种实际路由测试。

GUI 在断开状态选择 WinUSB，点击“刷新端口”后显式选择接口再连接；选择后端本身不枚举设备。CLI 使用：

```powershell
./.conda/python.exe devil_cli.py --transport winusb ports
./.conda/python.exe devil_cli.py --transport winusb --device-path '设备接口路径' info
./.conda/python.exe devil_cli.py --transport winusb --device-path '设备接口路径' usb-stats
./.conda/python.exe devil_cli.py -p COM11 usb-stats
```

WinUSB 仅通过 `ports`/GUI 刷新进行主动枚举。读取使用原生异步缓冲；关闭先取消并等待系统释放缓冲，短写、超时与断开不自动重发动作。上位机保持原会话与请求关联规则。

## 性能与诊断

固件采用独立控制回复/遥测有界队列、最大 512 字节批次，USB Full Speed 端点仍为 64 字节。控制任务由 RX/完成事件唤醒；遥测按真实经过的毫秒分频，重复唤醒不增加采样，不补发积压的历史周期。批次完成只证明 USB 栈完成，不证明主机处理或动作执行。

“通信”页显示设备队列、丢弃、RX 溢出和传输统计，以及波形绘图/统计耗时。新统计需固件能力 bit10；旧固件仍可使用原有功能。主机采样时间是接收时间，不是硬件采样时间；这些优化不提供 20 kHz USB 全量采集保证。

解析、缓存、CSV 入队与写出按批处理；绘图使用保留峰值和 NaN 断点的显示降采样，原始统计和导出数据不降采样。新记录追加 `mode,state,faults,generation`，旧列顺序保留。记录仍是有界尽力采集，队列溢出及写盘失败有明确计数，写入计数不表示断电持久化。

离线检查：`./.conda/python.exe run_offline_tests.py`。此入口只运行显式白名单测试，不枚举或打开设备。详细实测方法和证据见固件 `docs/benchmarks/2026-11-20-twin-usb-verification.md`。
