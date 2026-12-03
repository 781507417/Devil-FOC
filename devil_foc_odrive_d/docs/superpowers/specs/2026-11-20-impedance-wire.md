# 混合位置／速度／力矩控制线协议（2026-11-20）

固件版本为 **1.6.0**，二进制帧版本仍为 **1**。主机到设备的最大载荷从
16 字节扩为 64 字节，设备到主机仍为 128 字节。帧头、CRC-16/XMODEM、
请求序号回显和原有命令长度不变；旧 STATUS、DIAG、遥测等字段不增加。
能力位 `MOTOR_CAP_IMPEDANCE = 1 << 9` 表示支持本接口，模式码 **4** 为
`IMPEDANCE`。旧 `SET_TARGET (0x04)` 只接受模式 0～3，模式 4 必须使用
完整的专用 SET 命令。

下表偏移均从 payload[0] 起算，整数和 IEEE-754 binary32 均为小端。
响应逐字段编码，不允许直接发送 C 结构体。板级快照接口在
`Board/Inc/motor_impedance.h`。

## 命令与响应

| 命令 | ID | 精确载荷长度 | 成功响应 |
|---|---|---:|---|
| IMPEDANCE_SET | 0x1A | 41 | IMPEDANCE_STATUS 0x8F |
| IMPEDANCE_GET | 0x1B | 5 | IMPEDANCE_STATUS 0x8F |

SET 载荷：

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 0 | u32 | boot，当前上电会话 |
| 4 | u32 | request_id，请求 ID |
| 8 | u32 | expected_revision，当前 RAM 配置修订号 |
| 12 | u8 | motor，电机轴号 |
| 13 | f32 | position_rad，目标单圈机械角，rad |
| 17 | f32 | velocity_rad_s，期望机械速度／速度前馈，rad/s |
| 21 | f32 | torque_ff_nm，力矩前馈，Nm |
| 25 | f32 | stiffness_nm_rad，刚度 Kp，Nm/rad |
| 29 | f32 | damping_nm_s_rad，阻尼 Kd，Nm/(rad/s) |
| 33 | f32 | velocity_limit_rad_s，独立的助力速度上限，rad/s |
| 37 | f32 | torque_limit_nm，独立的命令力矩上限，Nm |

GET 载荷为 `boot:u32@0, motor:u8@4`。GET 只读取快照，不改变目标、模式
或电机启停状态。

成功响应 0x8F 的载荷固定为 60 字节，帧头 seq 回显请求 seq：

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 0 | u32 | boot_id，当前上电会话 |
| 4 | u32 | revision，当前 RAM 配置修订号 |
| 8 | u32 | last_request_id，最近成功接受的混合控制请求 ID |
| 12 | u8 | motor |
| 13 | u8 | 当前控制模式 |
| 14 | u8 | 当前状态：0 STOPPED、1 CALIBRATING、2 ALIGNING、3 RUNNING、4 FAULTED |
| 15 | u8 | flags，含义见下表 |
| 16～40 | 7 个 f32 | 已应用目标，顺序与 SET 的七个浮点字段相同 |
| 44 | f32 | position_error_rad，最短弧位置误差，rad |
| 48 | f32 | q_target_a，实际限幅后的 q 轴电流目标，A |
| 52 | f32 | torque_command_nm，实际限幅后的命令力矩，Nm |
| 56 | f32 | speed_rad_s，实际机械速度，rad/s |

| flags 位 | 含义 |
|---:|---|
| 0 | 完整混合目标有效 |
| 1 | 当前模式为 IMPEDANCE 且处于 RUNNING |
| 2 | 已完成电流校准 |
| 3 | 已完成对齐 |
| 4～7 | 保留为 0 |

目标无效时，七个目标浮点字段全为 0；未处于活动混合控制时，四个运行量全为
0。所有状态浮点值均有限，主机必须结合 flags 判断含义。停止后保留的
`last_request_id` 只用于确认历史接收结果，不能代表目标仍有效或电机仍在运行。
SET 的七个目标字段反映刚接受的命令，四个运行量反映最近一次 ADC 控制拍；
它们可能比新目标落后一个控制周期，不能把 SET 响应当作机械运动已经完成。

## 生效条件和故障回复

SET 由板层在锁内校验并原子应用七个参数，接受状态为 STOPPED 或 RUNNING。
接受后切换到混合控制模式；停机时 SET 只准备目标，启动仍使用显式 START。
不允许逐字段更新，不自动校准、对齐或启动。纯无感不支持本模式；编码器模式
和编码器与观测器对比模式可用，并要求有效的正力矩常数 Kt。

所有字段须有限；Kp、Kd 在 [0,10000]，速度上限和力矩上限须大于 0。
`abs(velocity_rad_s) <= velocity_limit_rad_s <= 全局速度上限`，
`abs(torque_ff_nm) <= torque_limit_nm <= Kt * current_limit`。
目标位置接受后归一化到 [0,2π)，实际输出仍执行力矩和电流双重限幅。

错误使用已有 NAK 0x84，载荷保持 `[请求seq:u8, code:u8]`：

| code | 含义 |
|---:|---|
| 1 | 当前状态／任务冲突，忙或不允许操作 |
| 2 | 轴号非法 |
| 3 | 不支持的命令或模式 |
| 4 | 参数、请求 ID 或同 ID 的请求内容不合法 |
| 6 | 载荷长度不匹配，分发前拒绝 |
| 8 | RAM 配置修订号冲突 |
| 9 | 上电会话冲突或无有效会话 |

长度大于 64 的帧头由应用解析器丢弃；其后可继续解析新帧。范围、状态、会话
和修订号检查由板层负责，协议层不得在失败后使用未初始化的快照构造成功响应。

## 请求核对和生命周期

主机先从能力／配置状态取得 boot 和 revision，为完整目标生成非零 request_id。
同一轴保留最近成功请求的 ID 与请求内容（含原始 expected_revision）；再次收到
相同 ID 和完全相同内容时只返回当前快照，相同 ID 配不同内容则拒绝。
去重记录不等于长期请求历史。

SET 响应丢失或超时后，主机应使用 GET 核对 `last_request_id`、已应用参数、
模式、状态和 flags，**不自动重发 SET**。核对期间不得仅因 ID 相同而显示为
运行成功。STOP 后仍保留 ID，但完整目标失效，后续需要重新下发完整目标。
故障、校准／对齐、配置变更或离开混合模式也会使目标失效。

七个运行目标和请求记录仅存于 RAM，属于运行命令；本接口不写 Flash，也不把
运行目标加入持久配置。旧配置 schema、Flash 格式和已有协议载荷保持不变。
SET 不递增 RAM 配置修订号，修订号用于确认该命令所依据的电机与限制参数。

## 控制含义

`tau = Kp * wrap_pi(position_target - position_actual)`
`      + Kd * (velocity_target - velocity_actual) + torque_feedforward`

速度前馈与速度限制分别生效：前者进入阻尼项，后者在达到上限时阻止继续同向
加速的驱动力矩，允许制动力矩。限速不等于轨迹规划，也不保证外力驱动下的
物理速度绝不超限。位置采用单圈最短弧，不提供多圈轨迹或无感位置保持。

## 离线验证

`tests/test_app.c` 运行真实 USB 应用解析器和协议编解码，只替换板级硬件边界。
单轴、双轴构建覆盖 SET41／GET5／STATUS60 字节固定夹具、七字段解码、
序号回显、无效目标／非活动状态快照、全部字段的 NaN／±Inf、错误码传递、
错误长度、64 字节接收上限、65 字节帧头恢复和旧 SET_TARGET 对模式 4 的拒绝。
既有 INFO5／STATUS88／DIAG47／CAPS20／JOB28／CONFIG24 等兼容用例继续执行。
本验证不代替设备上的环路增益、力矩标定和带载调试。
