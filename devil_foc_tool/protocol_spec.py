# -*- coding: utf-8 -*-
"""协议数据定义（纯数据，无编解码逻辑）——与固件 App/Inc/motor_protocol.h 严格对应。

本文件只放"协议长什么样"：
  - MESSAGES  消息表：一条消息一行，字段用 Field(name, fmt) 声明，载荷布局只写这一处
  - CHANNELS  遥测通道表：掩码位 -> 键名/标签/单位
  - PARAMS    参数表：ID -> 名称/单位/范围/分组/枚举/只读/整数
  - *_NAMES   枚举与错误码的文本表

新增协议内容时只需在此加行；编解码由 protocol.py 的通用逻辑自动驱动。
帧格式（小端）:
    0xAA 0x55 | seq u8 | cmd u8 | len u8 | payload[len] | crc16_lo crc16_hi
    CRC-16/XMODEM (多项式 0x1021, 初值 0)，覆盖 cmd+len+payload。
"""
from typing import NamedTuple, Optional, Tuple

# ---------------------------------------------------------------------------
# 帧格式常量
# ---------------------------------------------------------------------------
SOF0 = 0xAA
SOF1 = 0x55
PROTOCOL_VERSION = 1
FW_VERSION = (1, 10, 1)
MAX_RX_PAYLOAD = 128   # 设备 -> 主机帧的最大 payload
MAX_TX_PAYLOAD = 64    # 主机 -> 设备帧的最大 payload（旧命令长度保持不变）

# ---------------------------------------------------------------------------
# 消息表
# ---------------------------------------------------------------------------

class Field(NamedTuple):
    """载荷字段：名称 + struct 格式字符（B/H/I/f，小端）。"""
    name: str
    fmt: str


class Message(NamedTuple):
    """一条消息的声明。

    to_device: True = 主机命令（CMD_*），False = 设备响应（RSP_*）
    variadic:  仅 TELEMETRY 使用——载荷尾部按 mask 展开每通道一个 f32
    """
    name: str
    code: int
    to_device: bool
    fields: Tuple[Field, ...]
    note: str = ''
    variadic: Optional[str] = None


# RSP_STATUS 载荷中 18 个 float 的字段顺序（对应固件 foc_telemetry_t）
STATUS_FLOAT_KEYS = (
    'ia_a', 'ib_a', 'ic_a', 'id_a', 'iq_a', 'iq_target',
    'vd_v', 'vq_v', 'vbus', 'angle_mech', 'speed', 'pos_target',
    'pos_error', 'angle_elec', 'torque', 'duty_a', 'duty_b', 'duty_c',
)


def _floats(keys):
    return tuple(Field(key, 'f') for key in keys)


MESSAGES = (
    # ---- 主机 -> 设备 ----
    Message('PING', 0x01, True, (), '握手，设备返回 INFO'),
    Message('GET_STATUS', 0x02, True, (Field('motor', 'B'),),
            '查询完整状态，设备返回 STATUS'),
    Message('MOTOR_ACTION', 0x03, True,
            (Field('motor', 'B'), Field('action', 'B')),
            '停止/校准/对齐/启动/清错/辨识，返回 ACK/NAK'),
    Message('SET_TARGET', 0x04, True,
            (Field('motor', 'B'), Field('mode', 'B'), Field('value', 'f')),
            '设置电流/力矩/速度/位置目标，返回 ACK/NAK'),
    Message('TELEM_CONFIG', 0x05, True,
            (Field('motor', 'B'), Field('mask', 'I'), Field('divider', 'B')),
            '配置遥测通道掩码与分频，mask=0 停止，返回 ACK/NAK'),
    Message('PARAM_GET', 0x06, True,
            (Field('motor', 'B'), Field('param', 'H')),
            '读参数，设备返回 PARAM_VALUE'),
    Message('PARAM_SET', 0x07, True,
            (Field('motor', 'B'), Field('param', 'H'), Field('value', 'f')),
            '写参数，返回 ACK/NAK'),
    Message('GET_DIAG', 0x08, True, (Field('motor', 'B'),),
            '读板级诊断，设备返回 DIAG'),

    # ---- 设备 -> 主机 ----
    Message('INFO', 0x81, False,
            (Field('proto', 'B'), Field('motors', 'B'), Field('fw_major', 'B'),
             Field('fw_minor', 'B'), Field('fw_patch', 'B')),
            '对 PING 的应答'),
    Message('STATUS', 0x82, False,
            (Field('motor', 'B'), Field('state', 'B'), Field('mode', 'B'),
             Field('faults', 'I'), Field('flags', 'B'),
             Field('command_count', 'I'))
            + _floats(STATUS_FLOAT_KEYS)
            + (Field('saturation_count', 'I'),),
            '完整状态快照（flags: bit0 已校准 bit1 已对齐 bit2 上条命令成功）'),
    Message('ACK', 0x83, False, (Field('seq', 'B'), Field('code', 'B')),
            '命令已接收/排队'),
    Message('NAK', 0x84, False, (Field('seq', 'B'), Field('code', 'B')),
            '命令被拒绝，code 见 CODE_NAMES'),
    Message('TELEMETRY', 0x85, False,
            (Field('motor', 'B'), Field('tseq', 'H'), Field('state', 'B'),
             Field('mode', 'B'), Field('faults', 'H'), Field('mask', 'I')),
            '遥测帧：定长头之后按 mask 每通道一个 f32（位序从小到大）',
            variadic='channels'),
    Message('PARAM_VALUE', 0x86, False,
            (Field('motor', 'B'), Field('param', 'H'), Field('value', 'f')),
            '对 PARAM_GET 的应答'),
    Message('DIAG', 0x87, False,
            (Field('motor', 'B'), Field('board_fault', 'I'),
             Field('isr_max_cycles', 'I'), Field('isr_max_steady', 'I'),
             Field('sample_count', 'I'), Field('driver_status1', 'H'),
             Field('driver_status2', 'H'), Field('ident_state', 'B'),
             Field('ident_reason', 'B'),
             Field('ident_pole_pairs', 'f'), Field('ident_offset_rad', 'f'),
             Field('elec_offset_rad', 'f'), Field('offset_b', 'f'),
             Field('offset_c', 'f'), Field('raw_b', 'H'), Field('raw_c', 'H')),
            '对 GET_DIAG 的应答（板级故障位见 BOARD_FAULT_NAMES）'),
)

# Protocol 1.4 additions. RESULT's two page layouts share one response code.
def _fields(names, formats):
    return tuple(Field(name, fmt) for name, fmt in zip(names.split(), formats))


MESSAGES += (
    Message('GET_TRANSPORT_STATS',0x1C,True,(Field('boot','I'),),'只读传输诊断'),
    Message('TRANSPORT_STATS',0x90,False,_fields(
        'boot backend flags reserved rx_bytes tx_completed_bytes rx_overflow_bytes '
        'control_rejected telemetry_dropped queue_high_water queue_depth completed_batches usb_reset_count',
        'IBBHIIIIIHHII'),'40字节传输计数；USB完成不代表主机已处理'),
    Message('RUNTIME_GAINS_SET',0x1D,True,_fields(
        'boot request_id expected_revision motor loop algorithm reserved value0 value1 value2',
        'IIIBBBBfff'),'在线更新当前算法的三项增益；不切换算法、不启动、不保存'),
    Message('RUNTIME_GAINS_GET',0x1E,True,_fields('boot request_id motor loop','IIBB'),
        '读取当前增益或指定请求回执'),
    Message('RUNTIME_GAINS_STATUS',0x91,False,_fields(
        'boot request_id expected_revision applied_revision current_revision applied_sample_count '
        'motor loop current_algo request_state reason flags requested_algo reserved '
        'requested0 requested1 requested2 current0 current1 current2',
        'IIIIIIBBBBBBBBffffff'),'56字节增益回执与当前值'),
)
CAP_RUNTIME_GAINS = 1 << 11


RESULT_SUMMARY_FIELDS = _fields(
    'boot request_id page candidate_count old_pp old_dir old_valid new_pp new_dir new_valid '
    'old_offset new_offset estimated_pp error_rms speed_rms current_rms peak_current samples',
    'IIBBBbBBbBfffffffI')
RESULT_CANDIDATE_FIELDS = _fields(
    'boot request_id page candidate_count index valid reason reserved offset error_rms '
    'speed_rms current_rms peak_current saturation_ratio samples elapsed_ms',
    'IIBBBBBBffffffII')
MESSAGES += (
    Message('GET_CAPS', 0x09, True, ()),
    Message('AUTOTUNE_START', 0x0A, True, _fields('boot motor request_id preset flags revision', 'IBIBBI')),
    Message('GET_JOB', 0x0B, True, _fields('boot request_id', 'II')),
    Message('CANCEL_JOB', 0x0C, True, _fields('boot request_id', 'II')),
    Message('GET_JOB_RESULT', 0x0D, True, _fields('boot request_id page', 'IIB')),
    Message('CONFIG_STATUS', 0x0E, True, ()),
    Message('CONFIG_SAVE', 0x0F, True, _fields('boot request_id revision', 'III')),
    Message('CONFIG_LOAD', 0x10, True, _fields('boot request_id revision', 'III')),
    Message('CONFIG_DEFAULTS', 0x11, True, _fields('boot request_id revision', 'III')),
    Message('APPLY_ALGORITHMS', 0x12, True, _fields('boot motor current speed position revision', 'IBBBBI')),
    Message('CAPS', 0x88, False, _fields('boot contract feature_bits tune_mask config_mask max_candidates presets schema init_reason reserved', 'IBIBBBIHBB')),
    Message('JOB', 0x89, False, _fields('boot request_id kind motor state stage reason candidate_index candidate_total progress elapsed_ms ram_revision result_flags', 'IIBBBBBBBBIII')),
    Message('JOB_RESULT', 0x8A, False, RESULT_SUMMARY_FIELDS),
    Message('CONFIG', 0x8B, False, _fields('boot schema flags boot_load_result ram_revision saved_revision generation last_save_result busy reserved', 'IHBBIIIBBH')),
)
CAP_AUTOTUNE, CAP_FLASH, CAP_PROFILES, CAP_CANCEL, CAP_DEDUP = 1, 2, 4, 8, 16
JOB_STATE_NAMES = {0: '空闲', 1: '运行中', 2: '取消中', 3: '成功', 4: '失败', 5: '已取消'}
JOB_STAGE_NAMES = dict(enumerate(('空闲', '预检', '电流校准', '辨识', '零位保持', '13点细扫', '双向复验', '提交RAM', '保存Flash', '恢复原配置')))
JOB_REASON_NAMES = dict(enumerate(('无', '忙', '参数非法', '反馈过期', '过流', '超速', '行程超限', '超时', '未跟随', '估计不确定', '未停稳', '不收敛', '搜索边缘', '复验失败', '用户取消', '主机续期超时', '修订号冲突', 'Flash失败', '维护恢复失败', '已过取消点', '会话冲突', 'Flash空白', '配置非法', '驱动故障', '母线异常', 'ADC异常', '数值异常')))
STORE_RESULT_NAMES = dict(enumerate(('正常', '已一致', '空白', '损坏', '不兼容', '配置非法', '读写错误', '参数非法', '缓冲区不足')))
JOB_REASON_NAMES.update({27: '有效样本不足', 28: '返回锚点失败'})

# ---------------------------------------------------------------------------
# 遥测通道表: bit -> (key, 名称, 单位)
# ---------------------------------------------------------------------------

class Channel(NamedTuple):
    bit: int
    key: str
    label: str
    unit: str


CHANNELS = (
    Channel(0,  'iq_a',       'Iq 电流',   'A'),
    Channel(1,  'id_a',       'Id 电流',   'A'),
    Channel(2,  'iq_target',  'Iq 目标',   'A'),
    Channel(3,  'speed',      '机械速度',  'rad/s'),
    Channel(4,  'angle_mech', '机械角度',  'rad'),
    Channel(5,  'angle_elec', '电角度',    'rad'),
    Channel(6,  'vbus',       '母线电压',  'V'),
    Channel(7,  'torque',     '力矩',      'Nm'),
    Channel(8,  'ia_a',       'Ia 相电流', 'A'),
    Channel(9,  'ib_a',       'Ib 相电流', 'A'),
    Channel(10, 'ic_a',       'Ic 相电流', 'A'),
    Channel(11, 'vd_v',       'Vd 电压',   'V'),
    Channel(12, 'vq_v',       'Vq 电压',   'V'),
    Channel(13, 'duty_a',     '占空比 A',  ''),
    Channel(14, 'duty_b',     '占空比 B',  ''),
    Channel(15, 'duty_c',     '占空比 C',  ''),
    Channel(16, 'pos_target', '位置目标',  'rad'),
    Channel(17, 'pos_error',  '位置误差',  'rad'),
)

# Frozen feedback contract 1.5 (dynamic pages use dedicated codecs).
MESSAGES += (
    Message('FEEDBACK_STATUS', 0x13, True, _fields('boot motor', 'IB')),
    Message('FEEDBACK_CFG_BEGIN', 0x14, True, _fields('boot txn revision motor schema', 'IIIBB')),
    Message('FEEDBACK_CFG_FIELD', 0x15, True, _fields('boot txn field value_bits', 'IIHI')),
    Message('FEEDBACK_CFG_FINISH', 0x16, True, _fields('boot txn op crc', 'IIBI')),
    Message('FEEDBACK_CFG_QUERY', 0x17, True, _fields('boot txn', 'II')),
    Message('FEEDBACK_CFG_READ', 0x18, True, _fields('boot revision motor page', 'IIBB')),
    Message('SENSORLESS_START', 0x19, True, _fields('boot revision motor mode target flags', 'IIBBfB')),
    Message('FEEDBACK_STATE', 0x8C, False, ()),
    Message('FEEDBACK_RECEIPT', 0x8D, False, ()),
    Message('FEEDBACK_PAGE', 0x8E, False, ()),
)
CHANNELS += (
    Channel(18, 'observer_angle', '估计电角', 'rad'),
    Channel(19, 'observer_speed', '估计电角速度', 'rad/s'),
    Channel(20, 'observer_emf', '反电势幅值', 'V'),
    Channel(21, 'observer_flux', '磁链幅值', 'Wb'),
    Channel(22, 'observer_phase_error', 'PLL 相位误差', 'rad'),
    Channel(23, 'observer_residual', '观测电流残差', 'A'),
    Channel(24, 'observer_v_alpha', '重构 Vα', 'V'),
    Channel(25, 'observer_v_beta', '重构 Vβ', 'V'),
    # 1.10.0 optional startup diagnostics: NaN unless a sensorless run is
    # active. Legacy masks and payload lengths stay byte-identical.
    Channel(26, 'sensorless_control_angle', '无感控制角', 'rad'),
    Channel(27, 'sensorless_handover_error', '无感交接角差', 'rad'),
)

# ---------------------------------------------------------------------------
# Runtime-only impedance contract 1.6. Legacy SET_TARGET still accepts 0..3.
IMPEDANCE_TARGET_KEYS = ('position_rad', 'velocity_rad_s', 'torque_ff_nm',
    'stiffness_nm_rad', 'damping_nm_s_rad', 'velocity_limit_rad_s', 'torque_limit_nm')
MESSAGES += (
    Message('SET_IMPEDANCE', 0x1A, True,
        _fields('boot request_id revision motor', 'IIIB') + _floats(IMPEDANCE_TARGET_KEYS)),
    Message('GET_IMPEDANCE', 0x1B, True, _fields('boot motor', 'IB')),
    Message('IMPEDANCE', 0x8F, False,
        _fields('boot revision last_request motor mode state flags', 'IIIBBBB')
        + _floats(IMPEDANCE_TARGET_KEYS)
        + _floats(('position_error_rad', 'q_target_a', 'torque_command_nm', 'speed_rad_s'))),
)

# FW 1.9 current-unit hold/damping; distinct from the unchanged Nm contract.
CURRENT_IMPEDANCE_KEYS = ('position_rad', 'velocity_rad_s', 'current_ff_a',
    'stiffness_a_rad', 'damping_a_s_rad', 'velocity_limit_rad_s', 'current_limit_a')
MESSAGES += (
    Message('SET_CURRENT_IMPEDANCE', 0x1F, True,
        _fields('boot request_id revision motor', 'IIIB') + _floats(CURRENT_IMPEDANCE_KEYS)),
    Message('GET_CURRENT_IMPEDANCE', 0x20, True, _fields('boot motor', 'IB')),
    Message('CURRENT_IMPEDANCE', 0x92, False,
        _fields('boot revision last_request motor mode state flags', 'IIIBBBB')
        + _floats(CURRENT_IMPEDANCE_KEYS)
        + _floats(('position_error_rad', 'q_target_a', 'current_command_a', 'speed_rad_s'))),
)

ELECTRICAL_POINT_FIELDS = (
    'hz', 'samples', 'peak_tick', 'voltage_cos', 'voltage_sin',
    'current_cos', 'current_sin', 'phase_peak_a', 'peak_b_a', 'peak_c_a',
)
MESSAGES += (
    Message('ELECTRICAL_START', 0x21, True,
        _fields('boot revision request_id motor level', 'IIIBB'),
        '受保护的电气扫频，受理后查询终态'),
    Message('ELECTRICAL_STATUS', 0x22, True, _fields('boot', 'I'),
        '查询电气扫频状态'),
    Message('ELECTRICAL', 0x93, False,
        _fields('boot request_id motor state reason level', 'IIBBBB')
        + tuple(Field(f'p{i}_{name}', fmt)
                for i in range(3)
                for name, fmt in zip(ELECTRICAL_POINT_FIELDS, 'HHHfffffff')),
        '114字节扫频状态及三组基波投影'),
)

# 参数表: id -> 属性（与固件 motor_protocol.h 0x0101~0x0132 一一对应）
# name 名称 / unit 单位 / lo,hi 取值范围 / desc 说明 / group 分组
# enum 枚举映射(值->标签) / readonly 只读 / integer 必须为整数
# ---------------------------------------------------------------------------


def _p(name, unit, lo, hi, desc, group, enum=None, readonly=False,
       integer=False, lo_open=False):
    return {'name': name, 'unit': unit, 'lo': lo, 'hi': hi, 'desc': desc,
            'group': group, 'enum': enum, 'readonly': readonly,
            'integer': integer, 'lo_open': lo_open}


MOTOR_PARAM_CURRENT_IMPEDANCE_KI = 0x0132

PARAMS = {
    # -- 电流环 --
    0x0101: _p('电流环 Kp', 'V/A', 0.0, 1000.0, 'PID/SMC 共用比例参数；SMC 层内增益为 Kp+k_switch/phi', '电流环'),
    0x0102: _p('电流环 Ki', '', 0.0, 1000.0, '电流环积分增益', '电流环'),
    0x0113: _p('电流环 Kd', '', 0.0, 10000.0, '微分增益(基于测量)，0=纯 PI', '电流环'),
    0x0116: _p('电流环算法', '', 0.0, 2.0, 'PID / LADRC / SMC，停机切换；不自动换算或整定增益', '电流环', enum={0: 'PID', 1: 'LADRC', 2: 'SMC'}, integer=True),
    0x0119: _p('电流环 b0', 'A/(V·s)', 0.0001, 1000000.0, 'LADRC 输入增益，约 1/L（L 用 H）；不是 PID Kp，须结合电机与延迟验证', '电流环'),
    0x011C: _p('电流环 wc', 'rad/s', 0.1, 100000.0, 'LADRC 闭环带宽', '电流环'),
    0x011F: _p('电流环 wo', 'rad/s', 0.1, 100000.0, 'LADRC 观测器带宽；增大可放大噪声，需校核滤波与 PWM 延迟', '电流环'),
    0x0122: _p('电流环 k_switch', 'V', 0.0, 10000.0, 'SMC 边界层外切换电压；无积分，恒值扰动下可能有残差', '电流环'),
    0x0125: _p('电流环 phi', 'A', 0.0001, 1000.0, 'SMC 边界层半宽；越小则层内增益越高，仍可能抖振', '电流环'),
    # -- 速度环 --
    0x0103: _p('速度环 Kp', 'A·s/rad', 0.0, 1000.0, 'PID/SMC 共用比例参数；SMC 层内增益为 Kp+k_switch/phi', '速度环'),
    0x0104: _p('速度环 Ki', '', 0.0, 1000.0, '速度环积分增益', '速度环'),
    0x0114: _p('速度环 Kd', '', 0.0, 10000.0, '微分增益(基于测量)，0=纯 PI', '速度环'),
    0x0117: _p('速度环算法', '', 0.0, 2.0, 'PID / LADRC / SMC，停机切换；不自动换算或整定增益', '速度环', enum={0: 'PID', 1: 'LADRC', 2: 'SMC'}, integer=True),
    0x011A: _p('速度环 b0', 'rad/(A·s²)', 0.0001, 1000000.0, 'LADRC 输入增益，约 Kt/J；还需考虑内电流环与测速滞后', '速度环'),
    0x011D: _p('速度环 wc', 'rad/s', 0.1, 100000.0, 'LADRC 闭环带宽', '速度环'),
    0x0120: _p('速度环 wo', 'rad/s', 0.1, 100000.0, 'LADRC 观测器带宽；需低于内环能力，并校核测速更新与滤波滞后', '速度环'),
    0x0123: _p('速度环 k_switch', 'A', 0.0, 10000.0, 'SMC 边界层外切换电流；无积分，恒值负载下可能有残差', '速度环'),
    0x0126: _p('速度环 phi', 'rad/s', 0.0001, 1000.0, 'SMC 边界层半宽；越小则层内增益越高，仍可能抖振', '速度环'),
    # -- 位置环 --
    0x0111: _p('位置环 Kp', '1/s', 0.0, 1000.0, 'PID/SMC 共用比例参数；SMC 层内增益为 Kp+k_switch/phi', '位置环'),
    0x0112: _p('位置环 Ki', '', 0.0, 1000.0, '位置环积分增益', '位置环'),
    0x0115: _p('位置环 Kd', '', 0.0, 10000.0, '微分增益(基于测量)，0=纯 PI', '位置环'),
    0x0118: _p('位置环算法', '', 0.0, 2.0, 'PID / LADRC / SMC，停机切换；不自动换算或整定增益', '位置环', enum={0: 'PID', 1: 'LADRC', 2: 'SMC'}, integer=True),
    0x011B: _p('位置环 b0', '1', 0.0001, 1000000.0, 'LADRC 输入增益（无量纲）；理想速度内环跟踪时约 1，须校核内环滞后', '位置环'),
    0x011E: _p('位置环 wc', 'rad/s', 0.1, 100000.0, 'LADRC 闭环带宽', '位置环'),
    0x0121: _p('位置环 wo', 'rad/s', 0.1, 100000.0, 'LADRC 观测器带宽；须低于速度内环跟踪能力', '位置环'),
    0x0124: _p('位置环 k_switch', 'rad/s', 0.0, 10000.0, 'SMC 边界层外切换速度；无积分，内环残差可能影响位置', '位置环'),
    0x0127: _p('位置环 phi', 'rad', 0.0001, 1000.0, 'SMC 边界层半宽；越小则层内增益越高，仍可能抖振', '位置环'),
    # -- 电机与保护 --
    0x0105: _p('电流限幅', 'A', 0.0, 100.0, 'q 轴电流目标限幅，须 ≤ 过流阈值', '电机与保护'),
    0x0106: _p('过流阈值', 'A', 0.0, 100.0, '软件过流保护，须 ≥ 电流限幅', '电机与保护'),
    0x0107: _p('速度限幅', 'rad/s', 0.0, 2000.0, '位置模式下的速度上限', '电机与保护'),
    0x0108: _p('力矩常数 Kt', 'Nm/A', 0.0, 100.0, '0 表示未配置，力矩命令将被拒绝', '电机与保护'),
    MOTOR_PARAM_CURRENT_IMPEDANCE_KI: _p('电流阻抗 Ki', 'A/(rad*s)', 0.0, 1000.0,
        '模式 5 位置积分增益，默认 0；写入要求所有轴停止、无故障且输出关闭', '电机与保护'),
    0x0109: _p('极对数', '', 1.0, 100.0, '整数；必须与实际电机一致', '电机与保护', integer=True),
    0x010A: _p('编码器方向', '', -1.0, 1.0, '仅允许 +1 或 -1', '电机与保护', enum={1: '+1', -1: '-1'}, integer=True),
    0x010D: _p('调制限制', '', 0.05, 0.85, '与采样窗口绑定，默认 0.65', '电机与保护'),
    0x010E: _p('母线欠压阈值', 'V', 0.1, 60.0, '至少 0.1 V，须小于过压阈值', '电机与保护'),
    0x010F: _p('母线过压阈值', 'V', 0.0, 60.0, '须大于欠压阈值', '电机与保护'),
    # -- 校准与采样 --
    0x010B: _p('对齐电流', 'A', 0.0, 20.0, '对齐 d 轴电流，须 ≤ 电流限幅', '校准与采样'),
    0x010C: _p('对齐电压上限', 'V', 0.0, 5.0, '对齐电压限幅，须 ≤ 母线配置上限', '校准与采样'),
    0x0110: _p('电流滤波系数', '', 0.0, 1.0, '一阶滤波 alpha，严格 >0 且 ≤1', '校准与采样', lo_open=True),
    0x0128: _p('电流采样系数', 'A/LSB', 0.0000001, 1.0,
               'A/ADC 码 = 3.3/(4095×R分流×增益)，换分流/增益时修改', '校准与采样'),
    0x0129: _p('速度环分频', '', 1.0, 200.0, '速度环节拍 = 电流环周期×此值(20=1kHz)', '校准与采样', integer=True),
    0x012A: _p('电角度零位', 'rad', 0.0, 6.2832, 'align/ident 结果；写入即标记已对齐', '校准与采样'),
    0x012F: _p('校准采样数', '', 1000.0, 65535.0, '零偏校准的平均采样点数，最多 65535', '校准与采样', integer=True),
    0x0130: _p('对齐步数', '', 1000.0, 100000.0, '对齐阶段持续 tick 数(20kHz)', '校准与采样', integer=True),
    0x0131: _p('速度滤波系数', '', 0.0, 1.0,
               '速度反馈一阶滤波 α，越小越平滑但滞后越大（默认 0.2）', '校准与采样'),
    # -- 实时诊断(只读) --
    0x012B: _p('电流零偏 B', 'LSB', 0.0, 4095.0, 'B 相校准零偏(只读)', '实时诊断', readonly=True),
    0x012C: _p('电流零偏 C', 'LSB', 0.0, 4095.0, 'C 相校准零偏(只读)', '实时诊断', readonly=True),
    0x012D: _p('ADC 原始码 B', 'LSB', 0.0, 4095.0, 'B 相最新采样值(只读)', '实时诊断', readonly=True),
    0x012E: _p('ADC 原始码 C', 'LSB', 0.0, 4095.0, 'C 相最新采样值(只读)', '实时诊断', readonly=True),
}

# 参数分组显示顺序
PARAM_GROUP_ORDER = ['电流环', '速度环', '位置环', '电机与保护', '校准与采样', '实时诊断']

# ---------------------------------------------------------------------------
# 动作 / 模式码
# ---------------------------------------------------------------------------
ACTIONS = {'STOP': 0x00, 'CALIBRATE': 0x01, 'ALIGN': 0x02,
           'START': 0x03, 'CLEAR': 0x04, 'IDENTIFY': 0x05}
TARGET_MODES = {'CURRENT': 0x00, 'TORQUE': 0x01, 'SPEED': 0x02,
                'POSITION': 0x03}

# ---------------------------------------------------------------------------
# 枚举与错误码文本
# ---------------------------------------------------------------------------
CODE_QUEUED = 0x00
CODE_BUSY = 0x01
CODE_MOTOR = 0x02
CODE_CMD = 0x03
CODE_VALUE = 0x04
CODE_PARAM = 0x05
CODE_LENGTH = 0x06
CODE_READONLY = 0x07

CODE_NAMES = {
    CODE_QUEUED: '已接收/排队',
    CODE_BUSY: '忙（邮箱满/板级故障/运行中）',
    CODE_MOTOR: '电机号无效',
    CODE_CMD: '命令或模式无效',
    CODE_VALUE: '数值非法',
    CODE_PARAM: '参数 ID 无效或取值被拒',
    CODE_LENGTH: '载荷长度错误',
    CODE_READONLY: '参数只读',
}
CODE_NAMES.update({8: '配置修订号冲突', 9: '启动会话冲突', 10: '任务/结果不存在', 11: '已过取消边界'})

MODE_NAMES = {0: '电流', 1: '恒力矩', 2: '速度', 3: '位置', 4: '混合阻抗', 5: '电流保持 / 阻尼'}
STATE_NAMES = {0: '停止', 1: '校准中', 2: '对齐中', 3: '运行', 4: '故障'}
FAULT_NAMES = {
    1 << 0: '配置', 1 << 1: 'ADC', 1 << 2: '母线', 1 << 3: '编码器',
    1 << 4: '过流', 1 << 5: '驱动器', 1 << 6: '数值',
}

# 算法选择枚举（与 foc_ctrl.h / MOTOR_ALGO_* 一致）
ALGO_PID, ALGO_LADRC, ALGO_SMC = 0, 1, 2
ALGO_NAMES = {ALGO_PID: 'PID', ALGO_LADRC: 'LADRC', ALGO_SMC: 'SMC'}
ALGO_ENUM = {0: 'PID', 1: 'LADRC', 2: 'SMC'}
DIR_ENUM = {1: '+1', -1: '-1'}

# 板级共享急停故障位（motor_board.h BOARD_FAULT_BIT_*）
BOARD_FAULT_NAMES = {
    1 << 0: 'nFAULT 拉低',
    1 << 1: 'ADC 错误',
    1 << 2: '母线数据过期',
    1 << 3: '采样超时',
    1 << 4: 'ISR 超时',
    1 << 5: '驱动器故障',
    1 << 6: '初始化失败',
}

IDENT_STATE_NAMES = {0: '空闲', 1: '辨识中', 2: '完成', 3: '中止'}
IDENT_REASON_NAMES = {
    0: '—', 1: '母线电压异常', 2: '使能失败', 3: '过流', 4: '转子未跟随', 5: '用户停止',
}
