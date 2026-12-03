"""Frozen 1.5 feedback contract; pure types/codecs shared by GUI and CLI."""
from dataclasses import dataclass
import math
import struct
import zlib

CAP_FEEDBACK_CONFIG, CAP_SMO, CAP_FLUX, CAP_SENSORLESS = 32, 64, 128, 256
SOURCE_NAMES = {0: '编码器', 1: '编码器 + 观测对比', 2: '纯无感'}
OBSERVER_NAMES = {0: 'SMO + PLL', 1: '磁链 + PLL'}
PHASE_NAMES = dict(enumerate(('空闲', '电流校准', '强制对齐', 'I/f 加速', '连续资格检查', '平滑交接', '闭环', '失败')))
FAILURE_NAMES = dict(enumerate(('无', 'STOP', '模型不完整', '启动超时', '交接失败', '失锁', '电压时序', '输入无效', '数值异常', '方向不符', '低于最低速度', '公共保护')))
TXN_NAMES = dict(enumerate(('空闲', '暂存', '已应用', '无变化', '已中止', '已过期', '已拒绝')))
REASON_NAMES = dict(enumerate(('无', '忙', '数值', '启动会话', '修订号冲突', '事务不符', 'CRC', '完整配置非法', 'STOP', '过期', '轴号', 'schema', '字段', '提交操作')))
# ID = index + 3. Rs/Ls/flux are intentionally zero until measured.
FIELDS = (
    ('rs', '每相 Rs', 'Ω'), ('ls', '每相 Ls', 'H'), ('flux', '永磁磁链', 'Wb'),
    ('smo_gain', 'SMO 注入增益', 'V'), ('smo_boundary', 'SMO 边界层', 'A'),
    ('emf_cutoff', '反电势滤波截止', 'Hz'), ('flux_gain', '磁链校正增益', '1/s'),
    ('pll_bandwidth', 'PLL 带宽', 'rad/s'), ('pll_damping', 'PLL 阻尼', ''),
    ('align_current', '对齐电流', 'A'), ('align_time', '对齐时间', 's'),
    ('align_voltage', '对齐电压上限', 'V'), ('if_current', 'I/f 电流', 'A'),
    ('if_accel', '启动电角加速度', 'rad/s²'), ('takeover_speed', '接管电角速度', 'rad/s'),
    ('min_speed', '最低运行电角速度', 'rad/s'), ('qualify_time', '连续合格时间', 's'),
    ('blend_time', '交接时间', 's'), ('start_timeout', '启动总超时', 's'),
    ('unlock_time', '失锁去抖', 's'), ('min_emf', '最低反电势', 'V'),
    ('pll_phase_max', 'PLL 最大相位误差', 'rad'), ('freq_error_max', '相对频率误差', ''),
    ('residual_max', '最大电流残差', 'A'), ('if_angle_max', 'I/f 最大电角差', 'rad'),
    ('flux_error_max', '磁链相对幅值误差', ''), ('saturation_max', '饱和比例上限', ''),
    ('q_slew', 'q 电流斜率', 'A/s'), ('angle_slew', '角修正率', 'rad/s'),
    ('bus_change_max', '母线相对变化上限', ''),
)
STATUS_KEYS = ('observer_angle', 'observer_speed', 'observer_emf', 'observer_flux',
    'observer_phase_error', 'observer_residual', 'observer_v_alpha', 'observer_v_beta',
    'reference_angle', 'reference_speed', 'angle_error', 'speed_error', 'relative_angle')
FLAG_NAMES = {1: '估计有效', 2: '锁定', 4: '参考有效', 8: '对比有效', 16: '相对角',
    32: '电压有效', 64: '运行中', 128: '电流已校准'}
# Field guidance for tooltips; Rs/Ls/psi_f must still be measured independently.
FIELD_HELP = {
    'rs': '每相定子电阻（Ω）。需实测（毫欧表/直流压降），线间值除以 2。',
    'ls': '每相定子电感（H），Ld≈Lq 近似。需实测（LCR 表，线间值除以 2）。',
    'flux': '永磁磁链 ψf（Wb）。可由实测 Kt 或反电势常数换算，仍须独立核验。',
    'smo_gain': 'SMO 注入增益（V）。越大跟踪越快、噪声越大；须大于最低反电势。',
    'smo_boundary': 'SMO 边界层电流（A）。越大越平滑、低速抖动越大。',
    'emf_cutoff': 'SMO 反电势低通截止（Hz）。相位已被离散补偿；过高会放大噪声。',
    'flux_gain': '磁链观测器幅值校正增益（1/s）。把估计磁链拉回 ψf。',
    'pll_bandwidth': 'PLL 跟踪带宽（rad/s）。越大响应越快、噪声越敏感。',
    'pll_damping': 'PLL 阻尼比（典型 0.707）。过小会欠阻尼振荡。',
    'align_current': '对齐阶段 d 轴电流（A）。需足以把转子拉到对齐位置。',
    'align_time': '对齐持续时间（s）。需覆盖电流斜坡与机械稳定。',
    'align_voltage': '对齐阶段电压上限（V）。过低会饿死电流环（对齐失败）。',
    'if_current': 'I/f 启动电流（A）。需克服负载静摩擦把转子拖起来。',
    'if_accel': 'I/f 电角加速度（rad/s²）。过快转子跟不上，过慢占启动预算。',
    'takeover_speed': '接管电角速度（rad/s）。I/f 加速终点，须高于最低可观测速度。',
    'min_speed': '最低运行电角速度（rad/s）。低于该速度反电势不可靠，会失锁。',
    'qualify_time': '资格检查需连续合格的时间（s）。中断即重新累计。',
    'blend_time': 'I/f→闭环平滑交接时间（s）。期间任何质量门失败立即终止。',
    'start_timeout': '启动总超时（s，不含电流校准）。超时按主导原因分类失败。',
    'unlock_time': '闭环失锁去抖（s）。估计短暂失效超过该时间即停机。',
    'min_emf': '最低反电势门槛（V）。低于此判定估计不可用。',
    'pll_phase_max': 'PLL 相位误差门槛（rad）。角度跟踪发散保护。',
    'freq_error_max': '相对频率误差门槛（比例）。估计速度偏离 I/f 参考的保护。',
    'residual_max': '电流预测残差门槛（A）。模型失配/噪声保护。',
    'if_angle_max': 'I/f 阶段估计角与强制角最大差（rad）。',
    'flux_error_max': '磁链相对幅值误差门槛（比例）。磁链估计偏离 ψf 的保护。',
    'saturation_max': 'PWM 饱和比例上限。持续饱和说明电压不足。',
    'q_slew': 'q 电流斜率（A/s）。交接与闭环的电流限速。',
    'angle_slew': '交接角修正率（rad/s）。控制角逼近估计角的速度上限。',
    'bus_change_max': '母线相对变化单步上限。电压重构一致性保护。',
}
MODEL_KEYS = ('rs', 'ls', 'flux')
# Troubleshooting hints; informational only, never a substitute for protection.
FAILURE_HINTS = {
    2: '模型不完整：核验 Rs/Ls/ψf 与极对数已填且为正',
    3: '启动超时：按方向/速度分类检查负载、母线与质量门槛',
    4: '交接失败：可提高 if_current、降低 if_accel 或适度放宽质量门槛',
    5: '失锁：检查负载突变，适当提高 min_emf 余量或 unlock_time',
    6: '电压时序：检查 PWM 反馈窗口、迟写与母线采样',
    7: '输入无效：对齐电流未建立，提高 align_voltage / align_time',
    8: '数值异常：核验模型参数量级与电流比例（A/count）',
    9: '方向不符：估计转向与请求相反，检查相序与启动方向',
    10: '低于最低速度：提高 takeover_speed 或核查 min_speed 与实际工况',
    11: '公共保护：查看诊断页板级故障与过流/母线状态',
}


def flux_from_torque_constant(torque_constant_nm_per_a, pole_pairs):
    """psi_f = Kt / (1.5*p) for a non-salient PMSM with Kt measured on Iq."""
    if not (math.isfinite(torque_constant_nm_per_a) and torque_constant_nm_per_a > 0
            and isinstance(pole_pairs, int) and pole_pairs > 0):
        raise ValueError('Kt 须为正数，极对数须为正整数')
    return torque_constant_nm_per_a / (1.5 * pole_pairs)


def flux_from_bemf(bemf_line_line_rms_v, speed_rad_s, pole_pairs):
    """psi_f from a line-line RMS back-EMF measurement at mechanical speed."""
    if not (math.isfinite(bemf_line_line_rms_v) and bemf_line_line_rms_v > 0
            and math.isfinite(speed_rad_s) and speed_rad_s > 0
            and isinstance(pole_pairs, int) and pole_pairs > 0):
        raise ValueError('反电势与机械转速须为正数，极对数须为正整数')
    return bemf_line_line_rms_v * math.sqrt(2.0) / (math.sqrt(3.0) * pole_pairs * speed_rad_s)


def quality_gates(status, config):
    """Live gate evaluation for diagnostics; NOT a substitute for firmware gates.

    Returns (available, rows) where rows are (label, value, op, limit, ok, unit).
    Saturation, bus-step and I/f angle gates need telemetry/status fields the
    0x8C response does not carry, so they stay on the waveform page.
    """
    if not isinstance(status, dict) or not isinstance(config, FeedbackConfig):
        return False, ()
    values = dict(zip(STATUS_KEYS, (status.get(key, 0.0) for key in STATUS_KEYS)))
    if not all(math.isfinite(values[key]) for key in STATUS_KEYS):
        return False, ()
    estimate_ok = bool(status.get('flags', 0) & 1)
    flux_config = config.values[FIELDS_IDX['flux']]
    flux_dev = abs(values['observer_flux'] / flux_config - 1.0) if flux_config > 0 else float('inf')
    rows = (
        ('最低反电势', values['observer_emf'], '≥', config.values[FIELDS_IDX['min_emf']],
         values['observer_emf'] >= config.values[FIELDS_IDX['min_emf']], 'V'),
        ('PLL 相位误差', abs(values['observer_phase_error']), '≤', config.values[FIELDS_IDX['pll_phase_max']],
         abs(values['observer_phase_error']) <= config.values[FIELDS_IDX['pll_phase_max']], 'rad'),
        ('电流残差', values['observer_residual'], '≤', config.values[FIELDS_IDX['residual_max']],
         values['observer_residual'] <= config.values[FIELDS_IDX['residual_max']], 'A'),
        ('磁链幅值偏差', flux_dev, '≤', config.values[FIELDS_IDX['flux_error_max']],
         flux_dev <= config.values[FIELDS_IDX['flux_error_max']], ''),
        ('运行电角速度', abs(values['observer_speed']), '≥', config.values[FIELDS_IDX['min_speed']],
         abs(values['observer_speed']) >= config.values[FIELDS_IDX['min_speed']], 'rad/s'),
    )
    return estimate_ok, rows


FIELDS_IDX = {item[0]: index for index, item in enumerate(FIELDS)}


def status_summary(status, config=None):
    """Human-readable summary lines shared by CLI and GUI diagnostics."""
    lines = []
    phase = PHASE_NAMES.get(status.get('phase'), str(status.get('phase')))
    reason = FAILURE_NAMES.get(status.get('reason'), str(status.get('reason')))
    lines.append('阶段: %s · 原因: %s · 运行 #%d · 已进行 %d ms · 连续锁定 %d ms' %
                 (phase, reason, status.get('run_id', 0), status.get('elapsed_ms', 0),
                  status.get('locked_ms', 0)))
    flags = status.get('flags', 0)
    lines.append('标志: %s' % (' · '.join(name for bit, name in FLAG_NAMES.items()
                                          if flags & bit) or '无'))
    available, rows = quality_gates(status, config) if config else (False, ())
    if flags & 1:
        lines.append('估计: 电角 %.4f rad · 电角速度 %.2f rad/s · 反电势 %.3f V · 磁链 %.5f Wb' %
                     (status.get('observer_angle', 0.0), status.get('observer_speed', 0.0),
                      status.get('observer_emf', 0.0), status.get('observer_flux', 0.0)))
        lines.append('      PLL 相位误差 %.4f rad · 残差 %.4f A' %
                     (status.get('observer_phase_error', 0.0), status.get('observer_residual', 0.0)))
        if flags & 8:
            lines.append('对比: 编码器参考电角差 %.4f rad · 速度差 %.3f rad/s' %
                         (status.get('angle_error', 0.0), status.get('speed_error', 0.0)))
    else:
        lines.append('估计: 不可用（当拍估计无效）')
    if available:
        parts = ['%s %s%s %s%s%s' % (label, _fmt_gate(value), op, _fmt_gate(limit),
                                      ' ' + unit if unit else '', ' ✓' if ok else ' ✗')
                 for label, value, op, limit, ok, unit in rows]
        lines.append('质量门: ' + ' · '.join(parts))
    return lines


def _fmt_gate(value):
    return '%.4g' % value

@dataclass(frozen=True)
class FeedbackConfig:
    source: int = 0
    observer: int = 0
    values: tuple = (0.0,) * 30

    def __post_init__(self):
        if type(self.source) is not int or type(self.observer) is not int or self.source not in SOURCE_NAMES or self.observer not in OBSERVER_NAMES:
            raise ValueError('反馈来源或观测器非法')
        if len(self.values) != 30 or any(not isinstance(v, (int, float)) or not math.isfinite(v) for v in self.values):
            raise ValueError('配置必须包含 30 个有限浮点数')
        # Round once to the actual wire representation; prevent f32 overflow.
        try:
            object.__setattr__(self, 'values', struct.unpack('<30f', struct.pack('<30f', *self.values)))
        except (OverflowError, struct.error) as exc:
            raise ValueError('配置超出 f32 范围') from exc

    def pack(self):
        return struct.pack('<BBBBHH30f', 1, self.source, self.observer, 0, 128, 0, *self.values)

    @classmethod
    def unpack(cls, data):
        if len(data) != 128 or data[0] != 1 or data[3:8] != b'\0\x80\0\0\0':
            raise ValueError('配置块长度、schema 或保留字段非法')
        return cls(data[1], data[2], struct.unpack_from('<30f', data, 8))

    @property
    def crc(self):
        return zlib.crc32(self.pack()) & 0xffffffff

    def fields(self):
        yield 1, self.source
        yield 2, self.observer
        for index, value in enumerate(self.values, 3):
            yield index, struct.unpack('<I', struct.pack('<f', value))[0]

    def to_dict(self):
        return dict(source=self.source, observer=self.observer,
                    **{item[0]: value for item, value in zip(FIELDS, self.values)})

    @classmethod
    def from_dict(cls, values):
        expected = {'source', 'observer'} | {f[0] for f in FIELDS}
        if set(values) != expected:
            raise ValueError('配置 JSON 必须且只能包含 source、observer 和 30 个命名字段')
        return cls(values['source'], values['observer'], tuple(values[f[0]] for f in FIELDS))

def parse_status(data):
    # This is a board feedback snapshot, including encoder/SHADOW operation.
    # Mode 4 must remain observable; source-specific actuation guards live in
    # the start/impedance APIs rather than hiding an existing motor state.
    if len(data) != 84:
        raise ValueError('FEEDBACK_STATUS 长度错误')
    names = ('boot', 'revision', 'run_id', 'motor', 'source', 'observer', 'phase', 'flags',
             'reason', 'mode', 'source_mask', 'observer_mask', 'r0', 'r1', 'r2', 'elapsed_ms', 'locked_ms')
    values = dict(zip(names, struct.unpack_from('<III12BII', data)))
    values.update(zip(STATUS_KEYS, struct.unpack_from('<13f', data, 32)))
    if (values['motor'] > 1 or values['source'] > 2 or values['observer'] > 1 or
        values['phase'] > 7 or values['reason'] > 11 or values['mode'] > 5 or
        values['source_mask'] & ~7 or values['observer_mask'] & ~3 or
        any(values[f'r{i}'] for i in range(3)) or
        any(not math.isfinite(values[k]) for k in STATUS_KEYS)):
        raise ValueError('FEEDBACK_STATUS 字段非法')
    return values

def parse_receipt(data):
    if len(data) != 32:
        raise ValueError('FEEDBACK_RECEIPT 长度错误')
    names = ('boot', 'txn', 'base_revision', 'current_revision', 'candidate_crc',
             'received_bitmap', 'state', 'reason', 'motor', 'schema')
    values = dict(zip(names, struct.unpack('<IIIIIQBBBB', data)))
    if values['state'] > 6 or values['reason'] > 13 or values['motor'] > 1 or values['schema'] != 1 or values['received_bitmap'] >> 32:
        raise ValueError('FEEDBACK_RECEIPT 字段非法')
    return values

def parse_page(data):
    if len(data) < 14:
        raise ValueError('FEEDBACK_PAGE 长度不足')
    values = dict(zip(('boot', 'revision', 'motor', 'schema', 'page', 'pages', 'length', 'reserved'), struct.unpack_from('<IIBBBBBB', data)))
    expected = 96 if values['page'] == 0 else 32
    if (values['page'] > 1 or values['pages'] != 2 or values['schema'] != 1 or
        values['motor'] > 1 or values['reserved'] or values['length'] != expected or len(data) != 14 + expected):
        raise ValueError('FEEDBACK_PAGE 字段或长度非法')
    values['data'] = bytes(data[14:])
    return values

class ConfigPages:
    def __init__(self, boot, revision, motor):
        self.identity = boot, revision, motor
        self.pages = {}

    def add(self, page):
        if (page['boot'], page['revision'], page['motor']) != self.identity:
            raise ValueError('分页会话、修订号或轴号不一致')
        self.pages[page['page']] = page['data']
        return FeedbackConfig.unpack(self.pages[0] + self.pages[1]) if len(self.pages) == 2 else None

def start_payload(boot, revision, motor, mode, target, direction, allow_calibration):
    if (not boot or motor not in (0, 1) or mode not in (0, 2) or direction not in (-1, 1)
        or not math.isfinite(target) or abs(target) > 3.4028234663852886e38 or target == 0 or target * direction <= 0):
        raise ValueError('启动要求电流/速度模式、非零匹配方向目标和明确方向')
    return struct.pack('<IIBBfB', boot, revision, motor, mode, target,
                       int(direction < 0) | (int(bool(allow_calibration)) << 1))

def reply_matches(request_cmd, request, response_cmd, payload):
    try:
        if response_cmd == 0x8c and request_cmd in (0x13, 0x19):
            values = parse_status(payload)
            return (values['boot'] == struct.unpack_from('<I', request)[0] and
                    values['motor'] == request[4 if request_cmd == 0x13 else 8] and
                    (request_cmd != 0x19 or values['revision'] == struct.unpack_from('<I', request, 4)[0]))
        if response_cmd == 0x8d and request_cmd in (0x14, 0x15, 0x16, 0x17):
            values = parse_receipt(payload)
            boot, txn = struct.unpack_from('<II', request)
            return (values['boot'] == boot and (not txn or values['txn'] == txn) and
                    (request_cmd != 0x14 or (values['base_revision'] == struct.unpack_from('<I', request, 8)[0] and values['motor'] == request[12])))
        if response_cmd == 0x8e and request_cmd == 0x18:
            values = parse_page(payload)
            return (values['boot'], values['revision'], values['motor'], values['page']) == struct.unpack('<IIBB', request)
    except (ValueError, IndexError, struct.error):
        return False
    return False
