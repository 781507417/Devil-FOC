# 混合阻抗控制（固件 1.6 / 仅离线验证）

控制页每个轴新增“混合阻抗”编辑组，原有电流、力矩、速度、位置四种单模式目标保留。新的模式 4 同时给定位置、速度前馈、力矩前馈、刚度、阻尼、速度限幅和力矩限幅。速度前馈与速度限幅是两个独立输入。

控制关系：`τ = Kp × wrap(position_des − position) + Kd × (velocity_ff − velocity) + torque_ff`。位置使用单圈最短角差；这不是多圈绝对位置控制。Kp/Kd 分别具有 Nm/rad 与 Nm·s/rad 单位，均允许为零。位置不变时，调节刚度改变抗位移能力，调节阻尼改变速度误差的力矩响应，力矩前馈提供额外偏置。

位置固定且速度前馈非零时，`Kd × velocity_ff` 会成为额外力矩偏置，可能使静态平衡位置偏移；不能要求一个固定位置同时保持非零实际速度。若需要沿轨迹运动，应由上层随时间同步更新位置与速度参考。本版本提供独立参数接口，不自动生成该轨迹。

速度限幅抑制达到边界后继续加速的力矩，保留反向制动力矩。它不是参考轨迹规划器，也不能保证外力、惯性或可用制动力矩不足时绝不超速。力矩限幅须不超过 `Kt × 配置电流限幅`；速度限幅须不超过设备配置。两项前馈的绝对值也须不超过对应限幅。

## 控制页流程

1. 完成校准、对齐，并配置有效的 Kt（Nm/A）。仅编码器模式与编码器对比模式支持混合阻抗，纯无感不支持。
2. 点击“读取状态 / 限幅”，读取轴状态、反馈来源、混合目标快照、Kt 和设备限幅。
3. 编辑七项完整目标。“取当前位置”只更改位置草稿，其他六项保留。编辑不发送命令。
4. 点击“应用完整目标”，一次原子更新七项；它不会发送 START 或 STOP。停止时为待启动目标，运行中可以直接应用。
5. 根据“设备回读”判断目标是否存在和当前是否处于阻抗运行。“最近请求”与设备回读、草稿相互独立。停止、故障、校准、对齐或切换到其他模式会清除混合目标；下次使用需重新应用。

新功能需要 capability bit 9。旧固件仍可使用原有四模式。状态或反馈来源超过 1.5 秒未更新时禁止新应用；配置修订号变化或参数写入会使限幅缓存失效，需重新读取。请求未确认期间，其他动作/配置写入被锁定，软件 STOP 保持可用。

## CLI

```text
python devil_cli.py -p COMx impedance status 0
python devil_cli.py -p COMx impedance apply 0 1.25 2.0 0.03 0.4 0.02 10.0 0.2
```

`apply` 后的参数顺序为 `motor position_rad velocity_ff_rad_s torque_ff_Nm Kp_Nm_rad Kd_Nm_s_rad velocity_limit_rad_s torque_limit_Nm`。七项全部显式输入，CLI 先读能力、配置、反馈来源、Kt/限幅和轴状态。CLI 不自动启动，也不保存 Flash。示例值仅用于解释参数顺序，不代表某台电机的推荐值。

## 接口和丢回复恢复

| 消息 | 码 | 长度 | 载荷 |
|---|---:|---:|---|
| SET_IMPEDANCE | 0x1A | 41 | boot u32, request_id u32, revision u32, motor u8, 七项 f32 |
| GET_IMPEDANCE | 0x1B | 5 | boot u32, motor u8 |
| IMPEDANCE | 0x8F | 60 | boot u32, revision u32, last_request u32, motor/mode/state/flags u8, 七项 f32, 四项实时 f32 |

所有字段小端。七项顺序与 CLI 相同（不含 motor）。四项实时字段为 position_error_rad、q_target_a、torque_command_nm、speed_rad_s，表示最近控制拍，因此可能落后刚接受的新目标一个控制周期。flags bit0 目标有效，bit1 阻抗运行，bit2 已校准，bit3 已对齐；其他位必须为零。无效目标七项为零，未运行时四项实时字段为零。

SET 只发送一次；无响应时只用 GET 恢复。只有 boot、请求号、配置修订号和全部七项回读符合时才确认已应用；last_request 相同而目标无效表示已清除，不能解释为成功或重新启动。位置在 host 发出前转为 float32 单圈规范值，其他字段也按 float32 比较。相同 boot 重连保留未知请求并查询，新 boot 清除旧会话身份。软件 STOP 确认后，可通过停止或故障态下的无效目标快照解除未知状态；故障本身仍需处理和显式清除，不会因此自动解除故障。

目标不进入 Flash，不增加配置修订号。host→device 最大载荷扩展为 64 字节，旧消息长度、88 字节 STATUS、26 个波形通道不变。旧 SET_TARGET 不接受模式 4，混合模式必须使用新的完整目标接口。

## 离线验证

显式白名单 `run_offline_tests.py` 加入 `test_impedance.py`、`test_impedance_gui.py`、`test_impedance_cli.py`，覆盖布局/身份检查、非法浮点、前馈与限幅、同轴串行、丢回复只读恢复、STOP 清除、同 boot 重连、新 boot 失效、参数缓存失效、GUI 草稿不发送和 CLI 不隐式启动。

`preview_impedance.py` 只构造内存状态并渲染到 `ui_preview_impedance/`，不枚举端口、不连接设备。当前结果仅证明离线代码路径与协议/UI 行为；未实机验证闭环稳定性或实际速度/力矩响应。
