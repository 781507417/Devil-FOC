# Devil FOC：MKS ODrive Mini / ODrive 板级工程

**2026-12-03 / 单轴 20 kHz 实机对照**：`1.10.13` 在 MKS ODrive Mini 的位置启动阶段触发 PWM 截止保护。现场已恢复该板原有 `1.10.1` 并通过低电流双向阶跃对照；`1.10.13` 单轴镜像目前仅用于继续验证时序。[实测记录](docs/benchmarks/2026-12-03-single-20khz-timing.md)

**2026-12-01 / 1.10.13 双轴离线加固**：单轴默认保持 20 kHz 和原环路增益；双轴默认采用此前逐轴测试的 10 kHz、速度 PI `0.20/0.12`、位置 PI `20/0`、速度目标上限 20 rad/s。新增编码器诊断校验、角度跳变拒绝、全模式 PWM 写入截止保护、带电 ADC 错拍/漏拍关断，以及逐轴时序与首故障快照。当前没有实机，未烧录；详情、验证结果及 Q 格式后续评估见 [离线检查记录](docs/benchmarks/2026-12-01-dual-offline-hardening.md)。

**1.10.12 单轴/双轴硬件变体与双轴编码器调试**：`BOARD_MOTOR_COUNT=1` 保持 MKS ODrive Mini 的 TIM1、PA15 编码器片选、20 V/V 电流采样和单路 ADC；`BOARD_MOTOR_COUNT=2` 使用 ODrive v3.6 的 TIM1/TIM8、PA2/PA3（排针 GPIO_3/GPIO_4）编码器片选、双路注入采样、PD2 共享 nFAULT 和 80 V/V 电流采样。两版 Keil 构建均为 0 错误、0 警告，单轴和双轴设备/板级回归通过。双轴编码器、低速速度环和 0.25 rad 位置阶跃已在实机通过。[调试记录](docs/benchmarks/2026-11-30-odrive-v36-encoder-cs.md)

**1.10.1 电流阻抗位置积分**。mode 5 新增 `0x0132`，默认值为零，支持按轴设置位置积分增益。本轮已在单轴 CDC 板卡上完成配置迁移和低电流对比。[实机调试记录](docs/superpowers/plans/2026-11-26-current-impedance-debug.md)

**2026-11-26 / 1.10.0 无感启动诊断增强**：遥测新增可选 bit26/27（无感控制角、估计-控制角交接角差，运行期 NaN 门控，旧掩码与载荷长度不变）；启动超时按主导原因分类为 TIMEOUT/方向不符/低于最低速度；无感对齐阶段补上与编码器路径一致的 d 电流建立校验（不达标立即以“对齐失败/输入无效”终止，而非拖到总超时）；电流校准不再消耗启动超时预算。算法库、板级、协议与上位机离线回归通过；本轮未连接设备、未烧录。

**2026-11-23 / 1.9.1 离线修复**：电流LADRC默认改为20000/300/900，SMC切换项改为0.02/0.3；修复Ki=0仍残留抗饱和积分的问题，保留正常正Ki路径及数值故障保护。CDC与WinUSB均已构建，未烧录。本次没有设备，最新实机版本仍为11月22日的1.9.0。离线模型、候选增益、未通过工况及小角度位置偏差排查见 [完整记录](../devil_foc_tool/OFFLINE_ALGORITHMS_20261123.md)。升级不会覆盖旧Flash增益，下文旧日期内容保留其历史验证范围。

**1.7.0 更新**：CDC 控制/遥测独立队列与批量发送、可选独立 WinUSB 构建、传输统计接口；上位机增加轻量 2D 电机视图与 CSV 回放。使用方法见 [上位机说明](../devil_foc_tool/TWIN_USB_GUIDE.md)，离线数据见 [验证记录](docs/benchmarks/2026-11-20-twin-usb-verification.md)。未进行设备连接或烧录。

工程同时保留 MKS ODrive Mini V1.0 单轴和 ODrive v3.6 双轴。双轴编码器片选使用 GPIO_3（PA2）和 GPIO_4（PA3）。实机状态、历史验证和协议契约见 [文档索引](docs/README.md)。[MKS 原理图](<../devil_foc_odrive/MKS ODRIVE MINI V1.0 Schematic.pdf>) · [ODrive v3.6 图纸](schematic_v3.6.pdf)

STM32F405RGT6 + DRV8301 + AS5047，配套 [上位机与 Windows 包](../devil_foc_tool/README.md) 和 [USB 协议](../devil_foc_tool/PROTOCOL.md)。
软件支持双实例，不等于当前板有两个电机接口。上电默认 STOPPED，不自动校准、对齐或启动。

代码维护入口：[接口与调用说明](<接口与调用说明.md>)（线程归属、异步命令、状态快照、参数语义与扩展步骤）。

2026-11-20更新：1.5.1修复整定在合法较慢编码器反馈下误报样本不足，并显示实际阶段进度与失败原因。已在离线1/2/4 ms反馈及板级单/双轴测试复现并验证；未取得用户那次失败的具体错误码，不能据此声称唯一实机根因已确认。

上位机“控制”页可在有感运行中选择力矩Nm、速度rad/s或位置rad，点击“运行中应用目标”一次下发模式和目标，无需重复启动。编辑数值或切换选项不发送命令；“取当前反馈到输入框”只填草稿。先“读取限幅 / Kt”，Nm模式要求已配置有效Kt；位置为单圈最短路径，不是多圈绝对位置。请求状态与设备实际反馈分开显示。无感模式限制仍以“无感”页为准。

> **本轮只有离线测试，没有连接电机、烧录或硬件验证。** 仿真和编译不能替代实物接线、采样比例、保护与中断时序验证。详见 [工程现状](<工程现状.md>)。

## 混合阻抗控制（1.6.0）

“控制”页新增“混合阻抗”分组，同一条运行命令包含位置、速度前馈、力矩前馈、刚度Kp、阻尼Kd、速度上限和力矩上限。输出力矩 `τ = Kp × 最短弧位置误差 + Kd × (速度前馈 − 实际速度) + 力矩前馈`，换算为Iq交给原电流环执行。刚度越大，同样外力下偏移越小；阻尼决定速度误差产生的反作用力矩。Kp/Kd与原位置/速度环PID、LADRC、SMC增益独立，混合模式绕过这两个外环，电流环算法仍可选择。

先完成校准/对齐，读取Kt和限幅，再显式应用完整目标；停机应用不会启动，仍需点击启动。运行中可直接应用新目标。取当前位置只填写输入框；编辑字段不自动下发。STOP、故障、校准、对齐、配置应用和退出混合模式会清除目标，重新启动前须再次应用；这些运行参数不写Flash，不增加配置revision。

速度前馈与速度上限分开设置：前者参与阻尼项，后者在实际速度到达边界时禁止继续同向助力、保留制动。限速不生成运动轨迹，也不能保证惯性或外力不会引起超速。固定位置同时给非零速度前馈会改变静态平衡点；连续轨迹通常需同步更新位置和速度前馈。位置仍为单圈最短弧，仅支持编码器或编码器+观测器对比模式。

接口见 [motor_impedance.h](<Board/Inc/motor_impedance.h>)，完整说明与离线证据见 [混合阻抗执行记录](<docs/superpowers/plans/2026-11-20-impedance.md>)。

## 配置与分层

三层结构把"算法、板子、协议"彻底分开，各层可独立复用：

```text
foc_lib (可移植算法)   ←→  换电机/换算法只改配置与回调
  ↑ motor_board.c (板级适配) ←→  换驱动板只重写这一层
    ↑ motor_app/motor_protocol (协议/文本) ←→  上位机接口保持不变
```

- [foc_lib](<../foc_lib/README.md>)：可移植 C99，电流/力矩/速度/位置控制，每环独立 `foc_ctrl_cfg_t`（PID/LADRC/SMC），配置按"板级/电机/环路/保护/校准"分组。
- [Board](<Board/Src/motor_board.c>)：PWM/ADC、SPI 快照、命令邮箱、整定任务、Flash 维护、板级保护和参数表。长任务 API 另见 [motor_jobs.h](<Board/Inc/motor_jobs.h>)。
- [App](<App/Src/motor_app.c>)：CDC 文本/二进制解析、RX/TX 背压。
- [board_config.h](<Board/Inc/board_config.h>)：板参数入口，中文分组注释标明换板必改项。只有带 `#ifndef` 的宏可以直接由预处理宏覆盖；其余需在配置源中调整。

| 项 | 当前配置/依据 | 验证边界 |
|---|---|---|
| 电机数 | `BOARD_MOTOR_COUNT=1`：MKS Mini；`2`：ODrive v3.6 | 两个取值分别启用对应 TIM、ADC、门驱和编码器片选 |
| 控制周期 | 单轴 50 µs；当前双轴验证为 100 µs | 双轴 20 kHz 仍有 PWM 写入截止风险，实机使用 10 kHz |
| 分流电阻 | R16/R17 原理图标称 0.5 mΩ 1%，默认0.0005Ω | 未测实物阻值；不根据相邻 PDF 文字推断封装 |
| DRV8301 增益 | 单轴 20 V/V；双轴 80 V/V | 初始化读回校验；双轴中点到电源轨理想范围约 +/-41.25 A，实际受输出摆幅与零偏限制 |
| 电流比例 | 单轴约 0.080586 A/count；双轴约 0.020147 A/count | 实际 Vref、增益、极性和相序仍须逐板验证 |
| 母线分压 | R43/R44标称18K/1K，倍率19 | 原理图值不替代万用表/测量链核验 |
| Kt | 0，禁用Nm目标 | 必须使用符合本控制定义的电机实测常数 |
| nFAULT | 单轴默认 0，双轴默认 1 | 双轴共享 PD2，拉低时关断两轴 |
| ISR监控 | 20 kHz 为 30 µs；10 kHz 为 55 µs | 命令、整定均受监控；非零 PWM 写入另按实际 CNT/DIR 和 DWT 检查，预算不等于可用写窗口 |

构建入口：`tools/build_keil.ps1 -MotorCount 1` 默认单轴 20 kHz；`-MotorCount 2` 默认双轴 10 kHz；双轴 20 kHz 验证使用 `-MotorCount 2 -ControlHz 20000`。可加 `-Transport WinUSB`。脚本生成独立工程和输出，保留原 uVision 工程；构建不连接或烧录设备。已有有效 Flash 参数仍优先加载，编译默认值不会强制覆盖已保存的增益。

### 电流标定的重要澄清

若实物确为0.5mΩ且实际增益20，软件按10mΩ计算会把**同一ADC差值**低估20倍，并使软件限流阈值失真。这是条件性比例计算，不是历史相电流测量。

旧文档中“电机能转证明10mΩ正确”“母线跌落证明20倍过驱动”“啸叫必因角度未对齐”均缺少独立证据，不应采用。更改系数后闭环输入也会变化，不能保证实际电流/转矩按固定倍率变化。

原PDF提取中相邻的S1/S2、K2-1808SN文字不能证明R16/R17的封装或连接关系，上一轮此项断言撤回。原理图标称、代码配置、实物装配和实测结果必须分别记录。

## 二进制调试接口

当前源码固件 **1.10.13**，帧格式仍为协议版本1；保留任务/配置、反馈/无感、阻抗与运行增益接口和旧响应长度：

```text
AA 55 | seq u8 | cmd u8 | len u8 | payload | CRC16 little-endian
```

CRC-16/XMODEM覆盖`cmd + len + payload`，不覆盖seq。多字节数值小端。

| CMD | 请求 | 响应 |
|---|---|---|
| 0x01 PING | 空 | 0x81 INFO |
| 0x02 GET_STATUS | motor u8 | 0x82 STATUS |
| 0x03 MOTOR_ACTION | motor u8, action u8 | 0x83 ACK / 0x84 NAK |
| 0x04 SET_TARGET | motor u8, mode u8, value f32 | ACK / NAK |
| 0x05 TELEM_CONFIG | motor u8, mask u32, divider u8 | ACK / NAK |
| 0x06 PARAM_GET | motor u8, param u16 | 0x86 PARAM_VALUE / NAK |
| 0x07 PARAM_SET | motor u8, param u16, value f32 | ACK / NAK |
| 0x08 GET_DIAG | motor u8 | 0x87 DIAG / NAK |
| 0x09 GET_CAPS | 空 | 0x88 CAPS |
| 0x0A AUTOTUNE_START | boot、motor、request_id、preset、flags、revision | 0x89 JOB / NAK |
| 0x0B GET_JOB / 0x0C CANCEL_JOB | boot、request_id | JOB / NAK |
| 0x0D GET_JOB_RESULT | boot、request_id、page | 0x8A RESULT / NAK |
| 0x0E CONFIG_STATUS | 空 | 0x8B CONFIG |
| 0x0F SAVE / 0x10 LOAD / 0x11 DEFAULTS | boot、request_id、revision | JOB / NAK |
| 0x12 APPLY_ALGORITHMS | boot、motor、三环算法、revision | CONFIG / NAK |
| 0x13 FEEDBACK_STATUS | boot、motor | 0x8C反馈状态（84字节） |
| 0x14 BEGIN / 0x15 FIELD / 0x16 FINISH / 0x17 QUERY | 反馈配置事务；精确字段见契约 | 0x8D回执（32字节） / NAK |
| 0x18 FEEDBACK_CFG_READ | boot、revision、motor、page | 0x8E配置页 / NAK |
| 0x19 SENSORLESS_START | boot、revision、motor、mode、target、flags | 反馈状态 / NAK |
| 0x1A IMPEDANCE_SET | boot、request_id、revision、motor、7个目标字段（41字节） | 0x8F阻抗快照（60字节） / NAK |
| 0x1B IMPEDANCE_GET | boot、motor（5字节） | 0x8F阻抗快照 / NAK |
| 0x1C GET_TRANSPORT_STATS | boot u32 | 0x90传输统计（40字节） / NAK |
| 0x1D RUNTIME_GAINS_SET | boot、request_id、revision、motor、loop、algo、3个增益（28字节） | 0x91增益回执（56字节） / NAK |
| 0x1E RUNTIME_GAINS_GET | boot、request_id、motor、loop（10字节） | 0x91增益回执 / NAK |
| 0x1F CURRENT_IMPEDANCE_SET | boot、request_id、revision、motor、7个目标字段（41字节） | 0x92电流阻抗状态（60字节） / NAK |
| 0x20 CURRENT_IMPEDANCE_GET | boot、motor（5字节） | 0x92电流阻抗状态 / NAK |

- action：0停止、1校准、2对齐、3启动、4清轴故障、**5仅辨识（仅 M0，保留兼容）**。
- mode：0电流A、1力矩Nm、2机械速度rad/s、3单圈最短弧位置rad；新增4混合阻抗须通过0x1A完整命令设置，旧0x04仍仅接受0..3。纯无感仅支持电流/速度，使用独立0x19启动，旧START被拒绝。
- 仅辨识共用新任务的受保护角度引擎，但不执行完整细扫/复验；辨识会使电机带电运动；需要全部轴停止、M0校准完成、无挂起命令或故障、母线就绪等条件。STOP可以中止辨识；结果从GET_DIAG读取，reason=5表示用户停止。
- ACK载荷仍为`request_seq, code`。**ACK只代表接收/排队成功，不代表动作完成**；普通动作应查STATUS的state、command_count、last_command_ok，辨识查DIAG状态。
- 自1.3.0起请求响应header回显请求seq；异步遥测仍用seq=0。旧固件数据响应header固定0，上位机只能串行退化匹配motor/pid，不能彻底区分同参数迟到响应。
- NAK：1忙/板级拒绝、2轴号、3动作/模式、4值、5参数、6长度、7只读；新任务增加8修订冲突、9会话冲突、10任务/结果不存在、11已过取消边界。不要自动重试会驱动或写配置的命令。

完整布局以 [motor_protocol.h](<App/Inc/motor_protocol.h>) / [实现](<App/Src/motor_protocol.c>) 为准。当前28通道遥测以约1 kHz为基准，分频1..255；mask=0关闭，全选载荷123字节。原18通道位置不变，bit18..25为无感估计/电压通道，1.10.0新增bit26/27为无感启动诊断（控制角与交接角差，仅无感运行期间有效）；新增通道不可用样本为quiet NaN，波形留空且统计排除。

### 数据与逻辑分离（表驱动）

协议定义与编解码逻辑分层，新增内容只需加表行，通用代码自动生效：

| 位置 | 数据 | 逻辑 |
|---|---|---|
| [motor_protocol.c](<App/Src/motor_protocol.c>) | `COMMAND_TABLE` 命令分发（码+长度+处理器）；`TELEMETRY_MAP` 通道位→`foc_telemetry_t`成员；`STATUS_FLOAT_OFFSETS` STATUS字段序 | `process()` 查表分发并统一校验长度；`poll()` 按表序列化；载荷用游标构建器（`b_u8/b_u16/b_u32/b_f32`）顺序写入，无手工偏移 |
| [motor_board.c](<Board/Src/motor_board.c>) | `LOOP_PARAMS` 27项环路参数；`DIRECT_PARAMS` 23项直接参数（字段偏移+范围+整数性+交叉约束`partner/relation`+只读+标志） | `motor_board_get/set_parameter()` 查表走同一份读写/校验代码 |
| 上位机 | [protocol_spec.py](../devil_foc_tool/protocol_spec.py) 定义消息、通道、参数和枚举 | [protocol.py](../devil_foc_tool/protocol.py) 由表生成常量并驱动 `encode/decode` |

新增示例：加一条命令 = `motor_protocol.h` 加码值定义 + `COMMAND_TABLE` 加一行 + 写处理器；加一个参数 = 两张表之一加一行 + 上位机 `PARAMS` 加一行（`test_spec.py` 自动覆盖新行）。

### 参数表

共 50 个 ID（0x0101..0x0132），46 个配置可写，4 个诊断只读。均以 float32 传输，整数和枚举必须是整数值。标量写入先验证完整候选，再同步写 RAM。全部轴必须 STOPPED、无故障、输出关闭且邮箱空，同时要求无活动任务和 Flash 维护。变更递增 RAM revision，单次标量 SET 只更新 RAM。

> `0x0131 速度滤波系数`（0<α≤1，默认 0.2）是**全轴共享**配置：板级服务约以 1 kHz
> 由编码器差分测速，再执行一阶滤波；调小系数会增加平滑与滞后。写入会检查全部轴停止、无故障、输出关闭且邮箱空。历史记录的 5 rad/s 滤波对比不是本轮复测结果，也不构成通用整定值。

| 分组 | ID与含义 |
|---|---|
| 电流环 | 0101 Kp、0102 Ki、0113 Kd、0116算法、0119 b0、011C wc、011F wo、0122 k_switch、0125 phi |
| 速度环 | 0103 Kp、0104 Ki、0114 Kd、0117算法、011A b0、011D wc、0120 wo、0123 k_switch、0126 phi |
| 位置环 | 0111 Kp、0112 Ki、0115 Kd、0118算法、011B b0、011E wc、0121 wo、0124 k_switch、0127 phi |
| 电流阻抗 | 0132 位置积分增益 Ki，范围 0–1000 A/(rad·s)，默认 0 |
| 电机/保护 | 0105电流限幅、0106过流阈值、0107速度限幅、0108 Kt、0109极对数、010A方向±1、010D调制限制、010E/010F母线下/上限 |
| 校准/采样 | 010B对齐电流、010C对齐电压、0110滤波、0128 A/count、0129速度分频、012A电角度零位、012F校准样本数、0130对齐步数、0131速度滤波α |
| 只读 | 012B/012C电流零偏B/C、012D/012E原始ADC B/C |

ID均为十六进制。算法值0 PID / 1 LADRC / 2 SMC。0x0128范围为`>1e-7且<=1.0 A/count`，覆盖标称默认0.080586；范围合法不代表硬件比例正确。写0x012A会标记aligned，不会自动验证转子位置。

三环各选 PID/LADRC/SMC，共 27 种组合；`APPLY_ALGORITHMS` 在全轴停止且邮箱空时一次验证并原子应用三环选择，失败不部分写入。电流环 dt 为 `1/BOARD_CONTROL_HZ`，速度/位置环 dt 为电流周期乘以 `speed_divider`；选中 LADRC 时要求 `wc*dt<=0.5` 且 `wo*dt<=0.5`。算法、分频及增益变更都要通过完整配置验证。这些数值约束不证明所有电机闭环稳定，逐项 SET 仍不构成整组事务。

### DIAG载荷

47字节，小端：`motor u8, board_fault u32, isr_max u32, isr_steady u32, samples u32, drv1 u16, drv2 u16, ident_state u8, ident_reason u8, ident_pp f32, ident_off f32, elec_off f32, off_b f32, off_c f32, raw_b u16, raw_c u16`。

ISR单位为CPU周期，驱动寄存器为板级共享锁存快照，不应误认为每轴都有独立故障时间戳。

## 自动整定与配置持久化（1.4）

完整流程为预检 → 必要时自动电流零偏校准 → 极对数/编码器方向/零位辨识 → 13 点零位细扫 → 双向复验 → RAM commit → 可选 Flash save。细扫采用原算法和增益，成功留下最优角而非最后扫描角；本版整定是换相参数标定，不自动求 PID/LADRC/SMC 增益、R/L、Kt 或惯量。

- **仅 M0 可整定**；整板配置和算法选择覆盖编译启用的 1/2 轴，以 CAPS 的 tune/config mask 为准。当前板 `BOARD_MOTOR_COUNT=1`。
- `GET_CAPS` 提供非零启动 boot_id、能力和掩码，CONFIG 提供 RAM revision、dirty、保存 generation/有效标志及载入来源。写操作校验 boot_id/revision，request_id 必须非零；相同请求仅在当前启动保留的最近任务内去重。重连先刷新能力，结果无法确认时显示未知。
- 受理 JOB 不等于完成；轮询任务直到终态，再检查 reason/result_flags、CONFIG 与分页结果。完整整定要求主机 **2 s 内查询正确非零 request_id** 续租；查询 id=0、遥测、普通状态读取都不续期。主机约 5 Hz 查询，总时限 120 s；旧仅辨识入口不使用主机续租。
- RAM commit 前 STOP/取消/失败先关输出并恢复原配置和原零位有效标志，故障保持锁存；commit 后 STOP 仍关输出但不回滚，CANCEL 返回已过边界，可选保存继续。SAVE 擦写开始及 LOAD/DEFAULTS 原子应用也有取消边界。
- 默认只应用 RAM。可选保存失败时保留已验证 RAM，报告“RAM 已应用，Flash 保存失败”，不得当作完整成功。结果保留到下一已受理任务或重启。

Flash A=sector10 `0x080C0000..0x080DFFFF`、B=sector11 `0x080E0000..0x080FFFFF`；应用限定在前 768 KiB。每槽 **1024 字节**，每区 128 槽，显式编码、CRC32、generation 和最后写入 commit word；追加、满区换区，启动扫描全部槽，忽略不完整记录，保留可用旧记录。相同内容保存不擦写。

保存每轴配置、零位及其独立有效标志、共享滤波和1.5新增反馈配置块；不保存电流零偏/校准状态、目标、故障、邮箱或控制器内部状态。上电载入有效记录仍保持 STOPPED，**须重新电流校准**；空白/非法记录回退默认并报告来源。LOAD 读 Flash 到 RAM；DEFAULTS 只恢复默认 RAM，不擦 Flash，两者均使电流校准失效。零位有效和 current-calibrated 是独立条件。

F405 单 bank 擦写由服务任务进入维护态：全轴停机、关 MOE/AOE、暂停采样触发/ADC 后操作 Flash，保持中断可用，退出清旧邮箱/时标并等待新鲜输入，保持输出关闭。擦写可能暂停 USB/RTOS/20 kHz 控制，不能承诺实时续传；恢复失败锁板故障。主机对超时先查询，不盲目重发 SAVE。布局与精确字段见 [wire 契约](<docs/superpowers/specs/2026-11-19-job-wire-layout.md>)、[设计](<docs/superpowers/specs/2026-11-19-autotune-persistence-design.md>)。

上位机新增独立**整定/配置页**（当前标签“整定与 Flash”），显示阶段、候选结果、RAM/Flash 状态，提供开始/取消、保存/载入/默认值及三环组合；旧波形、ROI、冻结、统计与记录保留。能力不足时降级，任务期间互斥写入，STOP 与读取仍可用。

以下语法已对照当前 `devil_cli.py` 的 argparse/分发；在上位机目录执行。`COM11` 仅为示例，本轮未运行串口命令。`save` 是位置参数，不是 `--save`：

```powershell
python devil_cli.py --demo config status
python devil_cli.py --demo autotune 0
python devil_cli.py -p COM11 autotune 0 save
python devil_cli.py -p COM11 autotune-status
python devil_cli.py -p COM11 autotune-status 123
python devil_cli.py -p COM11 autotune-cancel 123
python devil_cli.py -p COM11 config status
python devil_cli.py -p COM11 config save
python devil_cli.py -p COM11 config load
python devil_cli.py -p COM11 config defaults
python devil_cli.py -p COM11 algo apply 0 PID LADRC PID
```

`123` 代表实际任务 ID；`autotune-status` 不带 ID 只查最近任务，不续租。模拟成功只能验证主机交互，不能代替固件与电机测试。

## 中高速无感与编码器对比观测（1.5）

默认仍为编码器控制。先配置经测量核验的**每相Rs（Ω）、Ls（H，Ld≈Lq）和永磁磁链ψf（Wb）**，以及极对数与启动/质量阈值；不能把线间测量直接当每相值，也不从未核验Kt自动推算磁链。默认模型未配置，旧换相整定不推导Rs/Ls/ψf。编码器模式允许保留未完成模型；另外两种来源必须完整验证。

| 反馈来源 | 行为 |
|---|---|
| 0 ENCODER | 原有编码器控制 |
| 1 ENCODER_WITH_OBSERVER（对比/影子） | 编码器继续控制；独立观测估计并对比，不向观测器输入编码器真值；观测失效显示缺失诊断，公共保护仍有效 |
| 2 SENSORLESS（纯无感） | 估计角/速度控制，不依赖编码器在线，不自动回退到编码器或开环 |

两种算法为 **SMO+PLL** 与**磁链观测器+PLL**，每轴只执行所选一种。单/双轴接口能力以CAPS及反馈状态中的source/observer mask为准。纯无感跳过该轴周期编码器SPI读取，保留驱动状态轮询。

无感参数通过BEGIN/FIELD/FINISH/QUERY整组事务提交：固定boot、非零txn、基线revision、轴与块schema；FIELD只暂存，COMMIT校验128字节规范块CRC32与完整交叉约束，在全轴停止、无故障、邮箱空且无长任务时原子应用，变更只递增一次revision。5 s无有效事务请求丢弃暂存，STOP也中止暂存；QUERY txn=0不续期。提交失败保留候选供查询/修正，丢回执先查询，不自动重发COMMIT。参数事务只改RAM，持久化仍需显式SAVE。

显式无感启动携带模式、目标和方向；可明确允许需要时电流校准。启动假设转子静止，本硬件不能在停桥后证明已静止，不提供飞车捕获。流程：

`IDLE → CALIBRATE（按需且允许）→ ALIGN → I/f RAMP → QUALIFY → BLEND → CLOSED_LOOP`；失败为FAILED。

受理仅表示本次启动已发布，查询0x13的run_id、phase、flags和reason确认；丢失响应只查询，**不自动重试启动**。接管需连续满足电压/样本有效、反电势/磁链幅值、PLL相位/点积、方向、I/f一致性、残差和饱和门槛；到时/到速不强制接管。BLEND中质量失败立即终止，闭环失锁去抖到期停机；NaN/Inf、ADC/过流/驱动与电压时序硬错误立即关断并保留原因。不会自动再启动。

速度启动目标须与方向一致且高于接管速度；闭环工作在最低可观测速度与配置限速内，零速度退出驱动，在线反向拒绝，反转需停机重新显式启动。电流启动目标符号匹配启动方向，闭环允许反号q电流制动，但掉出工作转速/失锁后停机，不拖过零速。纯无感不开放力矩/位置控制，机械角仅本次启动积分的相对角；编码器零位有效与无感locked独立。无感活动中拒绝Flash、配置提交、辨识和换相整定。

观测电压来自最终钳位/量化CCR的相邻半周面积重构，是理想逆变器平均电压，仍含死区/压降/母线测量误差。使能/停止/维护后历史重新预热；过期、跳样或迟写使历史失效，关输出并报告故障。对比观测/纯无感的PWM写入窗口检查包含执行邮箱命令的中断；旧ISR峰值不是本轮截止时间证据。

反馈配置块引入于 payload v2。1.10.1 使用 payload v3，日志封套和反馈块的版本均为 1。启动时兼容校验 v1/v2/v3 记录，按 generation 选择。v1 的反馈配置以编码器来源和未配置模型为默认，v1/v2 的电流阻抗 Ki 以 0 为默认。迁移只更新 RAM，显式 SAVE 时写入 v3。上电后轴保持停止，运行前需重新校准电流零偏。

上位机“无感”页提供模型/算法/来源、整组事务、显式启动与阶段/失败原因。估计电角、带符号电角速度、反电势幅值、磁链幅值、PLL误差、电流预测残差、重构vα/vβ共8通道接入完整波形、ROI、冻结、统计、记录与JSON；按样本缺失显示NaN空段，不用异步状态flags替别的样本判有效。状态响应数值保持有限，以显式flags判断有效。

无感CLI语法已对照当前`devil_cli.py`分发；以下为参数格式，`<...>`替换为已核验值，示例不表示本轮串口操作：

```text
python devil_cli.py --demo sensorless status 0
python devil_cli.py -p COM11 sensorless config read 0 feedback.json
python devil_cli.py -p COM11 sensorless config apply 0 feedback.json
python devil_cli.py -p COM11 sensorless config query 0 <txn_id>
python devil_cli.py -p COM11 sensorless start 0 current <A> --direction positive --allow-calibration
python devil_cli.py -p COM11 sensorless start 0 speed <rad/s> --direction negative
python devil_cli.py -p COM11 sensorless stop 0
```

`config apply`提交RAM而不写Flash；`--allow-calibration`只允许缺校准时执行校准，`--direction`必须显式给出。`--demo`只模拟主机交互，不能验证电机锁定。

本版限近似非凸极PMSM中高速运行，不包含HFI、零速带载保持、无感绝对位置、弱磁/MTPA或自动模型辨识。真实最低速度、启动带载能力、电流分辨率与ISR裕量仍待实物测量。API见[motor_feedback.h](<Board/Inc/motor_feedback.h>)，字段/单位/故障码见[1.5 wire契约](<docs/superpowers/specs/2026-11-19-sensorless-wire.md>)。

## 文本命令

```text
m0 status | calibrate | align | start | stop | clear | ident
m0 current <A> | torque <Nm> | speed <rad/s> | position <rad>
m0 offset <rad>
m0 adc
help
```

以上为旧文本入口，不能代替显式无感启动/配置事务。文本/二进制共享同一设备控制权。整定或批量参数操作期间不要同时用多个GUI/CLI控制电机。

## 编译与离线验证

```powershell
powershell -ExecutionPolicy Bypass -File .\tools\build_keil.ps1
powershell -ExecutionPolicy Bypass -File .\tests\run_tests.ps1
powershell -ExecutionPolicy Bypass -File ..\foc_lib\tests\run_host_tests.ps1
```

构建使用 Keil ARMCC 5.06，只生成镜像。各变体日志位于对应的 `build/<变体>/keil_build.log`。版本化内容包括源码和工程配置。镜像、编译目录和本地调试会话由各开发环境生成。

上位机目录内可运行模拟测试、参数事务测试和 CSV 离线分析。阶跃脚本默认只读，显式传入 `--execute` 才会执行；软件 STOP 依赖控制链路。

## 首次重新上电验证前置清单

1. 断电核验实物版本、分流阻值/增益、接线相序、编码器方向；毫欧级阻值用合适四线测量方式。
2. 先保持功率输出禁用，验证母线测量、故障引脚、驱动读回、零偏和噪声。10%~90%零偏窗口只判断明显异常，不证明标定正确。
3. 准备限能供电、机械防护和独立断电，调查nFAULT而非只屏蔽；先核查保护链，再制定低能量通流流程。
4. 用独立适当带宽的电流测量验证ADC比例与极性。用同一遥测推算R不能独立证明该比例正确。
5. 校准/对齐/辨识均需操作者确认条件；完成后再核验状态，不把ACK当完成。对齐电流达标不等于机械对齐已验证。
6. 确认PWM更新裕量，再分别评估电流环、速度环、位置环。不要沿用其它板卡的“推荐安全增益”。

普通运行USB掉线不触发固件自动停机；完整整定另有2 s查询租约。尚缺完整温度保护、制动管理和受控板级故障恢复。板级锁存故障应先定位原因，普通clear不能解决全部故障。

## 1.8 运行中增益调节

新增能力 bit11 和独立增益 SET/GET：按当前算法一次提交一个环路的完整三参数组，下一 ADC 控制边界应用，保留积分、观测器状态和外环分频相位。电流环同时作用于 d/q；纯无感运行暂不支持，阻抗模式只允许电流环增益。算法选择、限幅、校准及其它配置仍须停机。

SET 的 QUEUED 仅表示排队，须 GET 核实 APPLIED、请求 ID 和当前读回；停止/故障会取消待应用请求。只改 RAM，保存仍须显式停机 SAVE。保留状态不保证无输出跳变，也不保证任意电机稳定。完整协议、适用条件和限制见 [在线增益契约](docs/superpowers/specs/2026-11-22-runtime-gains-wire.md)，离线验证见 [执行记录](docs/superpowers/plans/2026-11-22-runtime-gains.md)。

## 历史调试记录（非本轮验证结果）

旧文档记载单轴ISR稳态最坏6.4µs、命令19~22.8µs、编码器41万帧零错误、辨识极对数约7、母线8.7V跌到5.4V。这些数值本轮未重新测量，不用于保证新固件时序、电流标定或故障原因；所有本轮结果均限定为软件级验证。

## 电流单位保持与阻尼

模式 5 `CURRENT_IMPEDANCE` 以安培为输出，Kt=0 时也可使用。控制律为 `Iq=Kp×最短角差+Ki×位置误差积分+Kd×(速度前馈−实际速度)+电流前馈`。每个电流拍应用电流限幅和允许制动的速度包络，积分只在误差未将输出继续推入同向限幅时累加。`0x0132` 按轴设置 Ki，默认 0，此时使用原 PD 公式。固定位置和正刚度提供柔顺保持。刚度、积分增益及两项前馈均为零，且阻尼为正时，只抵抗转动。

能力位为 12，SET 为 0x1F/41 字节、GET 为 0x20/5 字节、STATUS 为 0x92/60 字节。完整目标需回读确认并显式 START。同模式目标更新保留电流控制器及位置积分状态。停止、故障、配置应用或退出模式时清除目标及积分。Nm 阻抗目标与电流阻抗目标互斥。目标报文字段和回执规则见 [电流阻抗协议](docs/superpowers/specs/2026-11-22-current-haptics-wire.md)。
