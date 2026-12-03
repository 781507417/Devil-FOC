# -*- coding: utf-8 -*-
"""协议编解码（纯逻辑）——载荷布局、参数表、通道表等数据全部在 protocol_spec.py。

本文件只放"怎么编解码"：
  - build_frame / FrameParser / MixedStreamDecoder   帧层
  - encode / decode                                  由 MESSAGES 表驱动的通用载荷编解码
  - parse_* / payload_*                              兼容薄封装（一行转调 encode/decode）
  - fault_text / param_display 等展示辅助

帧格式与全部字节布局不变，外部接口（CMD_*、RSP_*、parse_*、payload_*、
PARAMS、TELEM_CHANNELS……）保持兼容。
"""
import struct
import math
from functools import lru_cache
from binascii import crc_hqx
from protocol_spec import (RESULT_SUMMARY_FIELDS, RESULT_CANDIDATE_FIELDS,
    CAP_AUTOTUNE, CAP_FLASH, CAP_PROFILES, CAP_CANCEL, CAP_DEDUP, CAP_RUNTIME_GAINS,
    JOB_STATE_NAMES, JOB_STAGE_NAMES, JOB_REASON_NAMES, STORE_RESULT_NAMES)

from protocol_spec import (
    SOF0, SOF1, PROTOCOL_VERSION, FW_VERSION,
    MAX_RX_PAYLOAD, MAX_TX_PAYLOAD,
    Field, Message, Channel,
    MESSAGES, CHANNELS, PARAMS, PARAM_GROUP_ORDER, MOTOR_PARAM_CURRENT_IMPEDANCE_KI,
    STATUS_FLOAT_KEYS, ACTIONS, TARGET_MODES,
    CODE_QUEUED, CODE_BUSY, CODE_MOTOR, CODE_CMD, CODE_VALUE, CODE_PARAM,
    CODE_LENGTH, CODE_READONLY,
    CODE_NAMES, MODE_NAMES, STATE_NAMES, FAULT_NAMES,
    ALGO_PID, ALGO_LADRC, ALGO_SMC, ALGO_NAMES, ALGO_ENUM, DIR_ENUM,
    BOARD_FAULT_NAMES, IDENT_STATE_NAMES, IDENT_REASON_NAMES,
)

# ---------------------------------------------------------------------------
# 由消息表生成的索引与兼容常量（数据驱动，无需手写）
# ---------------------------------------------------------------------------
MESSAGES_BY_CODE = {message.code: message for message in MESSAGES}
MESSAGES_BY_NAME = {message.name: message for message in MESSAGES}

for _message in MESSAGES:
    globals()[('CMD_' if _message.to_device else 'RSP_') + _message.name] = \
        _message.code
for _name, _code in ACTIONS.items():
    globals()['ACTION_' + _name] = _code
for _name, _code in TARGET_MODES.items():
    globals()['TARGET_' + _name] = _code

# Response name alias matches the frozen firmware header.
RSP_FEEDBACK_STATUS = RSP_FEEDBACK_STATE

# 兼容别名（旧名称）
TELEM_CHANNELS = list(CHANNELS)               # scope_tab 等按元组解包使用
TELEM_KEY_BY_BIT = {channel.bit: channel.key for channel in CHANNELS}
TELEM_MASK_ALL = (1 << len(CHANNELS)) - 1
PARAMS_SORTED = sorted(PARAMS, key=lambda pid: (
    PARAM_GROUP_ORDER.index(PARAMS[pid]['group']), pid))
PARAM_READONLY = {pid for pid, p in PARAMS.items() if p['readonly']}


def param_supported(pid, firmware):
    if pid != MOTOR_PARAM_CURRENT_IMPEDANCE_KI:
        return True
    if isinstance(firmware, dict):
        firmware = firmware.get('fw')
    if isinstance(firmware, str):
        try:
            firmware = tuple(map(int, firmware.split('.')))
        except ValueError:
            return False
    return (isinstance(firmware, tuple) and len(firmware) == 3 and
            ((1, 9, 2) <= firmware < (1, 10, 0) or firmware >= (1, 10, 1)))


def ki_readback_matches(expected, actual):
    return (actual is not None and math.isfinite(actual) and
            struct.pack('<f', expected) == struct.pack('<f', actual))


def message(code_or_name):
    """按码值或名称取消息定义。"""
    if isinstance(code_or_name, str):
        return MESSAGES_BY_NAME[code_or_name]
    return MESSAGES_BY_CODE[code_or_name]


# ---------------------------------------------------------------------------
# 通用载荷编解码（表驱动）
# ---------------------------------------------------------------------------

@lru_cache(maxsize=64)
def _message_layout(code):
    msg = MESSAGES_BY_CODE[code]
    return struct.Struct('<' + ''.join(field.fmt for field in msg.fields)), tuple(field.name for field in msg.fields)


@lru_cache(maxsize=64)
def _channel_layout(mask):
    # Limited cache: arbitrary on-wire masks cannot grow process memory.
    selected = tuple((c.key, c.bit < 18) for c in CHANNELS if mask & (1 << c.bit))
    return struct.Struct('<%df' % len(selected)), selected

def encode(target, values):
    """按消息表把字段值编码为载荷字节。

    target: 消息名（'SET_TARGET'）或码值
    values: dict（按字段名）或按字段顺序的可迭代对象
    """
    msg = message(target)
    layout, names = _message_layout(msg.code)
    if isinstance(values, dict):
        data = [values[field.name] for field in msg.fields]
    else:
        data = list(values)
    if len(data) != len(msg.fields):
        raise ValueError('%s 需要 %d 个字段，得到 %d'
                         % (msg.name, len(msg.fields), len(data)))
    return layout.pack(*data)


def decode(code, payload):
    """按消息表把载荷解码为字段字典；TELEMETRY 的变长通道一并展开。"""
    if code == 0x92:
        from current_impedance_codec import parse_snapshot
        return parse_snapshot(payload)
    if code == 0x91:
        from runtime_gains import parse_status
        return parse_status(payload)
    if code == 0x90:
        from transport_stats import parse_stats
        return parse_stats(payload)
    if code == 0x8f:
        from impedance_codec import parse_snapshot
        return parse_snapshot(payload)
    if code in (0x8c, 0x8d, 0x8e):
        import sensorless_codec as feedback
        return {0x8c: feedback.parse_status, 0x8d: feedback.parse_receipt, 0x8e: feedback.parse_page}[code](payload)
    if code == RSP_JOB_RESULT:
        return parse_job_result(payload)
    msg = MESSAGES_BY_CODE.get(code)
    if msg is None:
        raise ValueError('未知消息码 0x%02X' % code)
    layout, names = _message_layout(code)
    size = layout.size
    if code >= 0x88 and len(payload) != size:
        raise ValueError('%s 载荷长度错误' % msg.name)
    if len(payload) < size:
        raise ValueError('%s 载荷长度不足: %d < %d' % (msg.name, len(payload), size))
    values = dict(zip(names, layout.unpack_from(payload)))
    if msg.variadic == 'channels':
        mask = values['mask']
        if mask & ~TELEM_MASK_ALL:
            raise ValueError('TELEMETRY 未知通道')
        floats_layout, selected = _channel_layout(mask)
        if len(payload) != size + floats_layout.size:
            raise ValueError('TELEMETRY 载荷长度错误')
        floats = floats_layout.unpack_from(payload, size)
        for (key, require_finite), value in zip(selected, floats):
            if not math.isfinite(value) and (require_finite or math.isinf(value)):
                raise ValueError('TELEMETRY 非法数值')
            values[key] = value
    if code == RSP_JOB:
        if (values['kind'] > 4 or values['motor'] > 1 or values['state'] > 5 or
                values['stage'] > 9 or values['reason'] > 28 or values['progress'] > 100 or
                values['candidate_total'] > 13 or
                (values['candidate_index'] != 255 and values['candidate_index'] >= values['candidate_total']) or
                values['result_flags'] & ~31):
            raise ValueError('JOB 非法字段')
    if code == RSP_CAPS and (values['contract'] != 1 or values['max_candidates'] > 13 or values['reserved']):
        raise ValueError('CAPS 非法字段')
    if code == RSP_CONFIG and (values['flags'] & ~7 or values['busy'] > 1 or values['reserved']):
        raise ValueError('CONFIG 非法字段')
    return values


def parse_job_result(payload):
    if len(payload) < 9 or payload[8] > 13:
        raise ValueError('RESULT 页码错误')
    fields = RESULT_CANDIDATE_FIELDS if payload[8] else RESULT_SUMMARY_FIELDS
    fmt = '<' + ''.join(f.fmt for f in fields)
    if len(payload) != struct.calcsize(fmt):
        raise ValueError('RESULT 载荷长度错误')
    result = dict(zip((f.name for f in fields), struct.unpack(fmt, payload)))
    if result['candidate_count'] > 13 or any(not math.isfinite(v) for v in result.values() if isinstance(v, float)):
        raise ValueError('RESULT 非法数值')
    if payload[8] and (result['index'] != payload[8] - 1 or result['valid'] > 1):
        raise ValueError('RESULT 候选索引错误')
    if payload[8] and (result['reserved'] or result['reason'] > 28 or not 0 <= result['saturation_ratio'] <= 1):
        raise ValueError('RESULT 候选数值错误')
    if not payload[8] and (result['old_dir'] not in (-1, 1) or result['new_dir'] not in (-1, 0, 1) or
            (result['new_valid'] and (result['new_dir'] == 0 or not 1 <= result['new_pp'] <= 100)) or
            result['old_valid'] > 1 or result['new_valid'] > 1):
        raise ValueError('RESULT 参数错误')
    return result


def job_reply_matches(request_cmd, request, response_cmd, payload):
    """Strict identity check shared by the asynchronous tracker and CLI."""
    try:
        values = decode(response_cmd, payload)
        if response_cmd == RSP_CAPS:
            return values['contract'] == 1 and values['max_candidates'] <= 13
        if response_cmd == RSP_CONFIG:
            return not request or values['boot'] == int.from_bytes(request[:4], 'little')
        if response_cmd not in (RSP_JOB, RSP_JOB_RESULT) or len(request) < 8:
            return False
        expected_id = int.from_bytes(request[5:9] if request_cmd == CMD_AUTOTUNE_START else request[4:8], 'little')
        return (values['boot'] == int.from_bytes(request[:4], 'little')
                and (expected_id == 0 or values['request_id'] == expected_id)
                and (response_cmd != RSP_JOB_RESULT or values['page'] == request[8]))
    except (ValueError, KeyError, IndexError, struct.error):
        return False


# ---------------------------------------------------------------------------
# 帧层
# ---------------------------------------------------------------------------

def build_frame(cmd, payload=b'', seq=0):
    """编码一帧。"""
    if len(payload) > 255:
        raise ValueError('payload 超长')
    body = bytes([cmd & 0xFF, len(payload) & 0xFF]) + bytes(payload)
    crc = crc_hqx(body, 0)
    return bytes([SOF0, SOF1, seq & 0xFF]) + body + struct.pack('<H', crc)


class FrameParser:
    """增量式帧解析器：feed(字节流) 依次产出 (seq, cmd, payload) 元组。"""

    def __init__(self, max_payload=MAX_RX_PAYLOAD):
        self._buf = bytearray()
        self._max_payload = max_payload

    def feed(self, data):
        self._buf.extend(data)
        frames = []
        while True:
            frame = self._try_extract()
            if frame is None:
                break
            frames.append(frame)
        return frames

    def _try_extract(self):
        buf = self._buf
        while True:
            start = -1
            for i in range(len(buf) - 1):
                if buf[i] == SOF0 and buf[i + 1] == SOF1:
                    start = i
                    break
            if start < 0:
                # 没有完整帧头：只保留末尾可能作为帧头前半的 0xAA，
                # 否则逐字节到达（read(1)）时会把 AA 55 拆散丢掉。
                if buf and buf[-1] == SOF0:
                    del buf[:-1]
                else:
                    buf.clear()
                return None
            if start:
                del buf[:start]
            if len(buf) < 7:
                return None
            length = buf[4]
            if length > self._max_payload:
                del buf[:2]  # 坏长度：跳过帧头继续找
                continue
            if len(buf) < length + 7:
                return None  # 等待更多数据
            body = bytes(buf[3:5 + length])
            crc_rx = buf[5 + length] | (buf[6 + length] << 8)
            if crc_hqx(body, 0) == crc_rx:
                seq, cmd = buf[2], buf[3]
                payload = bytes(buf[5:5 + length])
                del buf[:length + 7]
                return (seq, cmd, payload)
            del buf[:2]  # CRC 失败：从下一个可能帧头继续
        # unreachable


class MixedStreamDecoder:
    """Incremental ASCII/binary demultiplexer with bounded retained state.

    feed() returns ordered ('frame', (seq, cmd, payload)) / ('text', str)
    events. Call expire() during idle periods to abandon stalled candidates.
    A damaged/expired unknown-length frame is quarantined until the next
    frame or newline: a damaged text line may be lost rather than exposing
    arbitrary binary payload as console text. No protocol can unambiguously
    classify arbitrary corrupted bytes without an independent delimiter.
    FrameParser remains available unchanged for binary-only callers.
    """
    def __init__(self, max_payload=MAX_RX_PAYLOAD, partial_timeout=0.25):
        if not 0 <= max_payload <= 255 or partial_timeout <= 0:
            raise ValueError('invalid decoder bounds')
        self.max_payload = max_payload
        self.partial_timeout = partial_timeout
        self._buf = bytearray()
        self._since = None
        self._quarantine = False
        self.crc_errors = 0
        self.length_errors = 0
        self.partial_timeouts = 0
        self.discarded_bytes = 0
        self.frames = 0

    @property
    def buffered_bytes(self):
        return len(self._buf)

    def _ascii(self, data, events):
        if self._quarantine:
            boundary = data.find(b'\n')
            if boundary < 0:
                self.discarded_bytes += len(data)
                return
            self.discarded_bytes += boundary + 1
            data = data[boundary + 1:]
            self._quarantine = False
        text = ''.join(chr(b) for b in data if 32 <= b <= 126 or b in (9, 10, 13))
        if text:
            events.append(('text', text))

    def _parse(self, now, events):
        buf = self._buf
        cursor = 0
        # Compact once per input chunk, not after every frame. No memoryview
        # survives this call, so the retained bytearray can safely be resized.
        while cursor < len(buf):
            start = buf.find(b'\xaa\x55', cursor)
            if start < 0:
                keep = 1 if buf[-1] == SOF0 else 0
                end = len(buf) - keep
                if end > cursor:
                    self._ascii(bytes(buf[cursor:end]), events)
                cursor = end
                if keep:
                    if self._since is None:
                        self._since = now
                else:
                    self._since = None
                break
            if start > cursor:
                self._ascii(bytes(buf[cursor:start]), events)
                cursor = start
                self._since = None
            if self._since is None:
                self._since = now
            if len(buf) - cursor < 5:
                break
            length = buf[cursor + 4]
            if length > self.max_payload:
                self.length_errors += 1
                self.discarded_bytes += 2
                cursor += 2
                self._quarantine = True
                self._since = None
                continue
            size = length + 7
            if len(buf) - cursor < size:
                break
            end = cursor + size
            expected = buf[end - 2] | (buf[end - 1] << 8)
            if crc_hqx(memoryview(buf)[cursor + 3:end - 2], 0) != expected:
                self.crc_errors += 1
                # Recover a following/nested marker without leaking the bad
                # candidate's printable payload. If none exists, drop its
                # known extent and resume at the next byte boundary.
                nested = buf.find(b'\xaa\x55', cursor + 2, end)
                skip = nested if nested >= 0 else end
                self.discarded_bytes += skip - cursor
                cursor = skip
                self._since = None
                if nested >= 0:
                    self._quarantine = True
                continue
            event = (buf[cursor + 2], buf[cursor + 3], bytes(buf[cursor + 5:end - 2]))
            cursor = end
            self._since = None
            self._quarantine = False
            self.frames += 1
            events.append(('frame', event))
        if cursor:
            del buf[:cursor]

    def expire(self, now=None):
        import time
        now = time.perf_counter() if now is None else now
        events = []
        if self._since is not None and now - self._since >= self.partial_timeout:
            self.partial_timeouts += 1
            next_frame = self._buf.find(b'\xaa\x55', 2)
            skip = next_frame if next_frame >= 0 else len(self._buf)
            self.discarded_bytes += skip
            del self._buf[:skip]
            self._since = None
            self._quarantine = True
            self._parse(now, events)
        return events

    def feed(self, data, now=None):
        import time
        now = time.perf_counter() if now is None else now
        events = self.expire(now)
        # Never retain an arbitrarily large caller chunk. After each pass at
        # most max_payload+6 bytes remain (an incomplete binary candidate).
        for offset in range(0, len(data), 1024):
            self._buf.extend(data[offset:offset + 1024])
            self._parse(now, events)
        return events


# ---------------------------------------------------------------------------
# 兼容薄封装：parse_*（设备响应 -> 字典/元组）与 payload_*（命令构造）
# ---------------------------------------------------------------------------

def parse_info(payload):
    values = decode(RSP_INFO, payload)
    return {'proto': values['proto'], 'motors': values['motors'],
            'fw': '%d.%d.%d' % (values['fw_major'], values['fw_minor'],
                                values['fw_patch'])}


def parse_status(payload):
    values = decode(RSP_STATUS, payload)
    flags = values.pop('flags')
    values['calibrated'] = bool(flags & 1)
    values['aligned'] = bool(flags & 2)
    values['last_command_ok'] = bool(flags & 4)
    return values


def parse_telemetry(payload):
    return decode(RSP_TELEMETRY, payload)


def parse_param_value(payload):
    values = decode(RSP_PARAM_VALUE, payload)
    return values['motor'], values['param'], values['value']


def parse_diag(payload):
    if len(payload) < 47:
        raise ValueError('DIAG 载荷长度不足: %d' % len(payload))
    return decode(RSP_DIAG, payload)


def payload_get_status(motor):
    return encode('GET_STATUS', {'motor': motor})


def payload_get_diag(motor):
    return encode('GET_DIAG', {'motor': motor})


def payload_motor_action(motor, action):
    return encode('MOTOR_ACTION', {'motor': motor, 'action': action})


def payload_set_target(motor, mode, value):
    return encode('SET_TARGET', {'motor': motor, 'mode': mode, 'value': value})


def payload_telem_config(motor, mask, divider):
    return encode('TELEM_CONFIG',
                  {'motor': motor, 'mask': mask & 0xFFFFFFFF,
                   'divider': divider})


def payload_param_get(motor, param_id):
    return encode('PARAM_GET', {'motor': motor, 'param': param_id})


def payload_param_set(motor, param_id, value):
    return encode('PARAM_SET',
                  {'motor': motor, 'param': param_id, 'value': value})


# ---------------------------------------------------------------------------
# 展示辅助
# ---------------------------------------------------------------------------

def param_display(pid, value):
    """把参数值格式化为显示文本（枚举转标签，整数去掉小数点）。"""
    p = PARAMS[pid]
    if p['enum'] is not None and value in p['enum']:
        return '%s (%g)' % (p['enum'][value], value)
    if p['integer'] and float(value).is_integer():
        return '%d' % int(value)
    if pid == MOTOR_PARAM_CURRENT_IMPEDANCE_KI:
        return '%.9g' % value
    return '%.6g' % value


def param_parse_input(pid, text):
    """把用户输入解析为参数值；支持枚举标签；返回 float 或抛 ValueError。"""
    p = PARAMS[pid]
    if p['enum'] is not None:
        stripped = text.strip()
        for value, label in p['enum'].items():
            if stripped == label or stripped == str(value):
                return float(value)
        raise ValueError('仅允许: %s' % ' / '.join(p['enum'].values()))
    value = float(text)
    if not math.isfinite(value):
        raise ValueError('必须是有限数值')
    if p['integer'] and not value.is_integer():
        raise ValueError('必须为整数')
    if pid == 0x0128 and not (1e-7 < value <= 1.0):
        raise ValueError('采样系数必须 >1e-7 且 <=1.0')
    if not p['lo'] <= value <= p['hi'] or p.get('lo_open') and value <= p['lo']:
        raise ValueError('数值超出固件允许范围')
    return value


def _bits_text(faults, names):
    if faults == 0:
        return '无'
    hits = [name for bit, name in names.items() if faults & bit]
    return '0x%08X(%s)' % (faults, '|'.join(hits))


def fault_text(faults):
    return _bits_text(faults, FAULT_NAMES)


def board_fault_text(faults):
    return _bits_text(faults, BOARD_FAULT_NAMES)


def response_matches(request_cmd, request, response_cmd, payload):
    """Dispatch explicitly by response family; new feedback never enters jobs."""
    if response_cmd == 0x92:
        from current_impedance_codec import reply_matches
        return reply_matches(request_cmd, request, response_cmd, payload)
    if response_cmd == 0x91:
        from runtime_gains import reply_matches
        return reply_matches(request_cmd, request, response_cmd, payload)
    if response_cmd == 0x90:
        from transport_stats import reply_matches
        return reply_matches(request_cmd, request, response_cmd, payload)
    if response_cmd == RSP_IMPEDANCE:
        from impedance_codec import reply_matches
        return reply_matches(request_cmd, request, response_cmd, payload)
    if response_cmd in (RSP_CAPS, RSP_JOB, RSP_JOB_RESULT, RSP_CONFIG):
        return job_reply_matches(request_cmd, request, response_cmd, payload)
    if response_cmd in (RSP_FEEDBACK_STATE, RSP_FEEDBACK_RECEIPT, RSP_FEEDBACK_PAGE):
        from sensorless_codec import reply_matches
        return reply_matches(request_cmd, request, response_cmd, payload)
    return False
