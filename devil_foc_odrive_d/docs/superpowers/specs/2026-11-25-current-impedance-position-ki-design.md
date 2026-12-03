# 柔顺位置保持的电流阻抗积分增益设计

## 范围

固件和上位机版本升级到 1.9.2，在现有 mode 5 电流单位阻抗控制器中新增一个积分增益。
目标是消除低刚度、固定位置、恒定负载保持时观察到的位置静差。

本次修改仅限 mode 5。不在本次范围内修改或诊断以下内容：

- 串级位置控制发散
- Nm 阻抗 mode 4
- 内电流环算法增益
- 运行时增益事务
- mode 5 目标校验
- 现有速度包络和电流包络计算

`Ki = 0` 是默认值，必须在每个控制周期和每个不依赖积分状态的有限输入/状态组合下，
保持与 1.9.1 相同的 mode 5 行为。

## 参数与状态

新增协议参数：

| 名称 | ID | 类型 | 单位 | 范围 | 默认值 |
|---|---:|---|---|---:|---:|
| `MOTOR_PARAM_CURRENT_IMPEDANCE_KI` | `0x0132` | 有限 `float` | `A/(rad*s)` | `[0, 1000]` | `0` |

在 `foc_config_t` 中新增 `current_impedance_ki_a_s_rad`。
它是直接持久化的配置字段，不是外环 `foc_ctrl_cfg_t` 增益。
`foc_default_config` 将其设为 `0.0f`；`foc_config_valid` 拒绝超出范围或非有限值。

在 `foc_motor_t` 中新增 `current_impedance_integral_rad_s`。
它保存位置积分，单位是 `rad*s`。该字段是控制器状态，不通过协议序列化，
也不进入 Flash 配置数据。

参数总数从 49 变为 50：27 个环路参数和 23 个直接参数。
同步更新相关注释和上位机 `PARAMS` 表。

## 控制律

对于处于活动状态的电流阻抗目标：

```text
error = shortest_wrap(target_position_rad - measured_position_rad)
proportional = stiffness_a_rad * error
damping = damping_a_s_rad * (velocity_ff_rad_s - measured_speed_rad_s)
```

`current_limit` 取目标电流限制和配置轴电流限制中的较小值。
速度包络是对称的，在已经到达某一方向的速度边界后，抑制继续朝该方向加速的电流；
制动电流仍然可用。

### `Ki = 0` 兼容性

当 `current_impedance_ki_a_s_rad == 0.0f` 时，清除积分状态，并使用 1.9.1 的现有公式和
运算顺序：

```text
current = stiffness_a_rad * error
        + damping_a_s_rad * (velocity_ff_rad_s - measured_speed_rad_s)
        + current_ff_a
```

现有有限值检查、电流限幅、速度包络、遥测发布和故障行为保持不变。
该分支不得由任何抗饱和逻辑改变输出。

### `Ki > 0`

使用逐周期后向积分：

```text
old_integral = current_impedance_integral_rad_s
candidate_integral = old_integral + error * current_period_s
candidate_raw = proportional
               + current_impedance_ki_a_s_rad * candidate_integral
               + damping
               + current_ff_a
```

在限幅之前，要求以下值全部为有限值：

- `old_integral`
- `candidate_integral`
- `Ki * candidate_integral` 乘积
- `candidate_raw`

任一值非有限时，通过正常故障路径锁存 `FOC_FAULT_NUMERIC`。
绝不能仅通过钳位一个非有限值来修复输出。

先将 `candidate_raw` 钳位到 `[-current_limit, current_limit]`，再应用现有速度包络。
只有当钳位确实在该方向上改变了候选值时，才认为电流限制有效：

```text
positive_current_limit = candidate_raw > current_limit
negative_current_limit = candidate_raw < -current_limit
positive_velocity_envelope =
    measured_speed >= velocity_limit && clipped_candidate > 0
negative_velocity_envelope =
    measured_speed <= -velocity_limit && clipped_candidate < 0
```

仅当误差正在推动输出进一步进入同方向的当前有效约束时，才拒绝本次积分更新：

```text
reject =
    (error > 0 && (positive_current_limit || positive_velocity_envelope)) ||
    (error < 0 && (negative_current_limit || negative_velocity_envelope))
```

当 `reject` 为真时：

1. 保留 `old_integral`。
2. 使用 `old_integral` 重新计算电流。
3. 应用相同的有限值检查、电流限幅和速度包络。
4. 发布该结果，但不提交 `candidate_integral`。

当 `reject` 为假时：

1. 提交 `candidate_integral`。
2. 发布已经计算并完成限幅、速度包络处理的候选电流。

与误差方向相反的当前有效限制不会阻止积分，因为本次更新正在使输出远离该限制。
不使用反算增益，也不无条件冻结积分。

位置误差始终使用 `[-pi, pi]` 范围内的最短单圈误差。
位置跨圈和同模式目标刷新都不清除积分。
不引入多圈位置状态。

## 积分生命周期

在每一个使电流阻抗运行状态失效或重新开始的边界处，清除
`current_impedance_integral_rad_s`：

- `foc_init` 初始化
- `foc_latch_fault`
- `foc_stop`
- `foc_clear_fault`
- `foc_start`
- `foc_apply_config`
- 电流校准和对齐
- 首次进入 mode 5
- 从 mode 5 切换到任何其他模式
- 将 `Ki` 设置为零
- `motor_board_emergency_stop`，包括通过 `board_fault_set` 的每次调用

`motor_board_emergency_stop` 必须直接清除该字段，因为它在 FOC 核心必然读取板级故障之前
就已使电流阻抗意图失效。

当一个有效的 `CURRENT_IMPEDANCE_SET` 刷新已处于活动状态的 mode 5 目标的任意字段时，
保留积分。校验失败且没有副作用的请求不改变积分。
普通遥测读取、命令轮询和保留的重复回执都不修改积分。

通过板级参数 API 设置 `Ki` 仍然是停止、无故障、输出关闭条件下的配置事务。
应用该配置会通过 `foc_apply_config` 清除积分。
当活动配置的 `Ki = 0` 时，控制周期也会强制将积分清零。

## 持久化迁移

固件配置版本改为 `MOTOR_CONFIG_SCHEMA = 3`。
日志封套保持 `MOTOR_CONFIG_JOURNAL_SCHEMA = 1`；v1、v2 和 v3 数据共存于该封套中。

令 `N` 等于 `BOARD_MOTOR_COUNT`。

| 数据版本 | 每轴参数数 | 每轴记录长度 | 精确数据长度 |
|---|---:|---:|---:|
| v1 | 44 | `4 + 44*6 = 268` | `8 + 268*N` |
| v2 | 44 | `4 + 44*6 = 268` | `8 + 268*N + 128*N` |
| v3 | 45 | `4 + 45*6 = 274` | `8 + 274*N + 128*N` |

v3 头部包含数据版本 `3`、轴数 `N`、有序 ID 数量 `45` 和全局速度滤波 float。
每个轴随后包含一个有效字节、三个保留零字节以及 45 个有序 `(u16 id, f32 value)` 对。
128 字节反馈块在 v2/v3 的所有轴记录之后保持不变。

v3 的有序 ID 为 `0x0101..0x0130`，排除只读 ID `0x012B..0x012E`，再追加 `0x0132`。
`0x0131` 仍是唯一的全局头部字段，不重复写入每轴记录。

双轴情况下，长度为 v1 `544` 字节、v2 `800` 字节、v3 `812` 字节，均低于 960 字节存储上限。

解码器必须：

- 只接受 v1、v2 或 v3
- 要求长度与所选版本及板级轴数精确匹配
- 要求 v1/v2 的有序 ID 数量为 44，v3 为 45
- 拒绝未知版本、轴数不匹配、长度错误、未知 ID、重复 ID 和乱序 ID
- 在应用旧版有序字段之前，将每个 v1/v2 轴的
  `current_impedance_ki_a_s_rad = 0.0f` 显式解码，而不是继承当前 RAM 值
- 要求 v3 中 `0x0132` 恰好出现一次
- 在发布完整候选配置之前完成校验

加载有效的 v1/v2 记录只更新 RAM，不得自动写入 Flash。
Boot load 必须保留现有的规范化行为：解码旧格式后，将规范化后的 RAM 快照重新编码为 v3
并缓存为已保存数据，同时保留已保存的 generation 和
`saved_revision == config_revision`。这样格式升级不会表现为 dirty。
后续显式 SAVE 才会将 v3 写入 Flash。

联合 LOAD 一个旧格式记录时，在显式 SAVE 之前同样不得修改 Flash。
默认配置和其他所有配置任务使用 v3 编码器。

## 协议与上位机兼容性

协议帧格式和现有电流阻抗消息保持不变：

- SET `0x1F` 仍为 41 字节
- GET `0x20` 仍为 5 字节
- STATUS `0x92` 仍为 60 字节
- `CurrentImpedanceTarget` 仍为现有 7 个字段
- 能力位 12 仍是 mode 5 开关

`Ki` 只能通过 `PARAM_GET`/`PARAM_SET` 访问。
不新增帧、状态字段、运行时遥测字段或能力位。

将 `MOTOR_PROTO_FW_PATCH` 设置为 `2`，上位机 `FW_VERSION` 设置为 `(1, 9, 2)`。
`MOTOR_PROTO_VERSION` 保持 `1`，因为帧格式和命令版本未改变。

当存在能力位 12 时，固件 1.9.0 及更高版本仍可使用 mode 5。
上位机只对 1.9.2 及更高版本显示 Ki 编辑器，并且不向旧固件发送 `0x0132`。
连接旧固件时，现有 mode 5 目标工作流必须保持完整可用。

## 上位机调参事务

Ki 字段在编辑期间是草稿。轴运行时用户仍可编辑草稿，但上位机必须明确提示：
写入要求所有轴停止、无故障且输出关闭。
不得在周期性刷新时发送参数写入，也不得将数值直接动画到设备。

推荐事务流程：

```text
STOP
-> 通过现有参数事务 Apply Ki
-> 收到未取消的 ACK
-> 精确 PARAM_GET 回读并比较 float32
-> 读取递增后的 RAM revision
-> 使用该 revision 重新 Apply 完整电流阻抗目标
-> 要求目标 GET 精确回读
-> 显式 START
```

仅有 ACK 不能清除 Ki 草稿，必须完成精确回读。
STOP、任务/作业锁冲突、重连、revision 不匹配、超时、取消或响应失败都会使草稿保持未确认，
且不得自动重放。恢复过程保持只读，直到用户再次 Apply。
完整 mode 5 目标必须在新 revision 下重新发送，START 必须始终是显式操作员动作，
不能作为自动继续执行。

Ki 编辑参与现有的中央写入/作业/反馈/运行时增益锁和 STOP 取消机制。
模式目标草稿和 Ki 草稿都按轴保存。
现有 7 字段电流目标 SET 的去重和回执规则不变。

## 验证要求

只有固件核心、板级/配置存储、协议/上位机和上位机 GUI 测试全部覆盖本次改动后，
实现才算完成。硬件验证是在电机安全固定并得到操作员明确确认后单独执行的有界步骤；
单元测试不能证明闭环稳定性。

### 控制器测试

- 建立修改前基准向量，验证每个周期及每个被测输入在 `Ki = 0` 时产生相同的限幅/包络输出，
  包括正误差、负误差、零误差、前馈、速度边界和电流限制。
- 将非零积分切换到 `Ki = 0`，验证下一周期清除状态并返回旧路径。
- 模拟具备足够电流能力的低刚度恒定负载位置保持，验证积分作用将剩余位置误差推向零。
- 验证正负误差，包括目标或测量跨越 `+/-pi` 边界的场景。
- 验证正负电流限制条件下的条件积分抗饱和。
- 验证正负速度包络条件下的条件积分抗饱和，包括保留制动电流。
- 验证反方向饱和不会阻止由误差驱动的积分更新。
- 验证被拒绝的更新保留旧积分并重新计算输出，而不是发布被拒绝的候选值。
- 注入非有限的旧积分、候选积分、`Ki` 乘积和总电流；每种情况都必须锁存
  `FOC_FAULT_NUMERIC` 并关闭输出。
- 覆盖生命周期章节中的每一个积分清除边界。
- 验证同模式目标刷新保留积分，而首次进入和离开 mode 5 会清除积分。
- 验证 mode 0..4 和所有内电流环算法除新增配置字段外行为不变。

### 参数与持久化测试

- 验证参数 `0x0132` 的 GET/SET、默认值 `0`、单位元数据、范围 `[0, 1000]`、
  精确 float32 回读，以及拒绝 `NaN`、无穷值、负值和大于 `1000` 的值。
- 验证参数表包含 27 个环路参数和 23 个直接参数，参数总数为 50。
- 验证双轴 `Ki` 的 v3 往返、v1/v2 解码长度、v2/v3 反馈块以及双轴数据长度 `812`。
- 在 RAM 中预置非零 `Ki`，解码 v1 和 v2 测试数据，验证两轴都精确变为 `0`。
- 验证 v1/v2 的 boot load 会规范化缓存的已保存数据，但不推进已保存 generation，
  也不报告虚假的 dirty 状态。
- 验证旧格式加载后的显式 SAVE 会写入 v3，且在 SAVE 前没有自动写入。
- 拒绝未知版本、错误长度、错误轴数、错误有序 ID 数、缺失/重复 `0x0132`、
  未知 ID、重复 ID、乱序 ID 和格式错误的反馈块。
- 分别以单轴和双轴编译板级/配置测试。

### 协议与上位机测试

- 验证 SET `0x1F`、GET `0x20` 和 STATUS `0x92` 的长度及字段顺序保持不变。
- 验证固件 INFO 报告 1.9.2，且上位机协议常量一致。
- 验证 mode 5 功能门控仍使用固件 `>= 1.9.0` 加能力位 12。
- 验证 Ki 编辑器在 1.9.0/1.9.1 下禁用，在 1.9.2 下启用。
- 验证旧固件不会收到任何 `0x0132` 访问。
- 验证草稿保留、ACK 后精确回读、STOP 取消、超时/不重放、重连失效，
  以及所有轴停止、无故障、输出关闭的写入前置条件。
- 验证成功写入 Ki 会推进 revision，并强制在新 revision 下重新 Apply 完整电流目标后才 START。
- 验证参数事务或目标事务绝不会自动发送 START。

### 有界硬件验收

在离线测试通过，并且实现已单独获准在连接板卡上执行后：

- 在电机安全固定、所有输出关闭的条件下，验证 1.9.2 握手和上电配置迁移。
- 确认旧版 v1/v2 加载后从 Ki 为零开始，再进行保持测试。
- 从较低的目标电流、速度、刚度和非零 Ki 开始。
- 在相同固定负载和位置目标下比较 Ki 为零与小正 Ki，
  记录位置误差、q 目标/电流、速度、母线、饱和状态和故障状态。
- 清理时使用 STOP 并恢复之前保存的配置。
- 不得根据短时电流阻抗测试宣称整体稳定性，也不得宣称解决串级位置控制发散。
