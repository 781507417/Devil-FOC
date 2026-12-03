"""FW 1.8 atomic gain groups and a GET-only reconciliation lifecycle.

SET is issued once. A queued or uncertain result is resolved with bounded
receipt reads; it never permits another write until reconciled or disconnected.
"""
import math
import secrets
import struct
import time
from PyQt5.QtCore import QObject, QTimer, pyqtSignal
from protocol_spec import PARAMS, JOB_REASON_NAMES

CAP_RUNTIME_GAINS = 1 << 11
CMD_SET, CMD_GET, RSP_STATUS = 0x1d, 0x1e, 0x91
NONE, QUEUED, APPLIED, REJECTED, CANCELLED = range(5)
ACTIVE, UNCHANGED, CURRENT_MATCHES = 1, 2, 4
LOOP_NAMES = {0: '电流环', 1: '速度环', 2: '位置环'}
STATE_NAMES = {NONE: '无请求', QUEUED: '排队中', APPLIED: '已应用',
               REJECTED: '已拒绝', CANCELLED: '已取消'}
STATUS_LAYOUT = struct.Struct('<6I8B6f')
STATUS_KEYS = ('boot', 'request_id', 'expected_revision', 'applied_revision',
               'current_revision', 'applied_sample_count', 'motor', 'loop',
               'current_algo', 'request_state', 'reason', 'flags',
               'requested_algo', 'reserved')
MUTATING_COMMANDS = frozenset((3, 4, 7, 0x0a, 0x0c, 0x0f, 0x10, 0x11, 0x12,
                              0x14, 0x15, 0x16, 0x17, 0x19, 0x1a, 0x1f, CMD_SET))


def parameter_ids(loop, algorithm):
    if type(loop) is not int or loop not in range(3) or type(algorithm) is not int or algorithm not in range(3):
        raise ValueError('控制环或算法非法')
    kp = (0x101, 0x103, 0x111)[loop]
    if algorithm == 0:
        return kp, (0x102, 0x104, 0x112)[loop], 0x113 + loop
    if algorithm == 1:
        return 0x119 + loop, 0x11c + loop, 0x11f + loop
    return kp, 0x122 + loop, 0x125 + loop


def _u32(value, nonzero=False):
    return type(value) is int and int(nonzero) <= value <= 0xffffffff


def _identity(boot, request_id, motor, loop):
    if (not _u32(boot, True) or not _u32(request_id) or type(motor) is not int
        or motor not in (0, 1) or type(loop) is not int or loop not in range(3)):
        raise ValueError('启动会话、请求号、轴号或控制环非法')


def _pack_values(values):
    try:
        values = tuple(float(value) for value in values)
        if len(values) != 3 or not all(math.isfinite(value) for value in values):
            raise ValueError('增益组必须包含三个有限数值')
        packed = struct.pack('<3f', *values)
        if not all(math.isfinite(value) for value in struct.unpack('<3f', packed)):
            raise ValueError('增益超出 float32 范围')
        return packed
    except (TypeError, OverflowError, struct.error) as exc:
        raise ValueError('增益组必须包含三个有限 float32 数值') from exc


def validate_values(loop, algorithm, values):
    packed = _pack_values(values)
    canonical = struct.unpack('<3f', packed)
    for pid, value in zip(parameter_ids(loop, algorithm), canonical):
        spec = PARAMS[pid]
        low, high = struct.unpack('<2f', struct.pack('<2f', spec['lo'], spec['hi']))
        if not low <= value <= high:
            raise ValueError('%s 须在 %g..%g 内' % (spec['name'], spec['lo'], spec['hi']))
    return canonical


def set_payload(boot, request_id, revision, motor, loop, algorithm, values):
    _identity(boot, request_id, motor, loop)
    if not request_id or not _u32(revision):
        raise ValueError('写入需要非零请求号和有效修订号')
    values = validate_values(loop, algorithm, values)
    return struct.pack('<IIIBBBB3f', boot, request_id, revision, motor, loop,
                       algorithm, 0, *values)


def get_payload(boot, request_id, motor, loop):
    _identity(boot, request_id, motor, loop)
    return struct.pack('<IIBB', boot, request_id, motor, loop)


def parse_status(payload):
    if len(payload) != STATUS_LAYOUT.size:
        raise ValueError('在线增益状态必须为 56 字节')
    raw = STATUS_LAYOUT.unpack(payload)
    result = dict(zip(STATUS_KEYS, raw[:14]))
    _identity(result['boot'], result['request_id'], result['motor'], result['loop'])
    if (result['current_algo'] not in range(3) or result['requested_algo'] not in range(3)
        or result['request_state'] not in range(5) or result['reason'] not in JOB_REASON_NAMES
        or result['reserved'] or result['flags'] & ~7):
        raise ValueError('在线增益状态枚举或标志非法')
    if bool(result['request_id']) != (result['request_state'] != NONE):
        raise ValueError('在线增益回执状态与请求号矛盾')
    if not all(math.isfinite(value) for value in raw[14:]):
        raise ValueError('在线增益状态含非有限数值')
    result['requested_values'] = tuple(raw[14:17])
    result['current_values'] = tuple(raw[17:20])
    return result


def reply_matches(request_cmd, request, response_cmd, payload):
    try:
        if response_cmd != RSP_STATUS or request_cmd not in (CMD_SET, CMD_GET):
            return False
        if len(request) != (28 if request_cmd == CMD_SET else 10):
            return False
        result = parse_status(payload)
        boot, request_id = struct.unpack_from('<II', request)
        offset = 12 if request_cmd == CMD_SET else 8
        motor, loop = request[offset:offset + 2]
        return (result['boot'] == boot and result['motor'] == motor and result['loop'] == loop
                and (request_id == 0 and request_cmd == CMD_GET or result['request_id'] == request_id))
    except (ValueError, struct.error, IndexError):
        return False


def _firmware_version(firmware):
    value = firmware.get('fw') if isinstance(firmware, dict) else firmware
    try:
        parts = tuple(int(part) for part in value.split('.')) if isinstance(value, str) else tuple(value)
        return parts if len(parts) == 3 and all(type(v) is int and v >= 0 for v in parts) else ()
    except (TypeError, ValueError):
        return ()


class RuntimeGainsClient(QObject):
    changed = pyqtSignal()
    busy_changed = pyqtSignal(bool)
    applied = pyqtSignal(object)
    POLL_INTERVAL_S = .5
    MAX_RECOVERY_READS = 6
    RECOVERY_TIMEOUT_S = 12.0

    def __init__(self, tracker, parent=None, clock=time.perf_counter):
        super().__init__(parent)
        self.tracker, self.clock = tracker, clock
        self.caps = self.config = self.firmware = None
        self.locked = False
        self.pending = self.receipt = None
        self.notice = '在线增益需要固件 1.8 及能力确认；先读取当前增益'
        self.statuses, self.status_times = {}, {}
        self._read_verified = set()
        self._generation = self._boot = self._current_revision = None
        self._last_busy = False
        tracker.response.connect(self.on_response)
        tracker.command_event.connect(self.on_event)
        self.timer = QTimer(self)
        self.timer.setInterval(250)
        self.timer.timeout.connect(self.poll)
        self.timer.start()

    @property
    def busy(self):
        return self.pending is not None

    def _emit(self):
        if self.busy != self._last_busy:
            self._last_busy = self.busy
            self.busy_changed.emit(self.busy)
        self.changed.emit()

    def _clear_session(self):
        self.pending = None
        self.statuses.clear()
        self.status_times.clear()
        self._read_verified.clear()
        self._current_revision = None

    def set_context(self, caps, config, firmware, locked=False):
        caps = dict(caps) if caps else None
        config = dict(config) if config and caps and config['boot'] == caps['boot'] else None
        firmware = dict(firmware) if isinstance(firmware, dict) else firmware
        generation = self.tracker.generation
        boot = caps['boot'] if caps else None
        context = (caps, config, firmware, bool(locked), generation)
        previous = (self.caps, self.config, self.firmware, self.locked, self._generation)
        if context == previous:
            return
        if ((self._generation is not None and generation != self._generation)
            or (self._boot is not None and boot is not None and boot != self._boot)):
            uncertain = self.pending is not None
            self._clear_session()
            self.notice = ('会话已更换；旧请求结果未知，先读取新会话增益' if uncertain
                           else '会话已更换；先读取新会话增益')
        elif config and self.config and config['ram_revision'] != self.config['ram_revision']:
            if config['ram_revision'] != self._current_revision:
                self._read_verified.clear()
        self.caps, self.config, self.firmware, self.locked = caps, config, firmware, bool(locked)
        self._generation = generation
        if boot is not None:
            self._boot = boot
        self._emit()

    def supports(self, motor):
        count = self.firmware.get('motors', 2) if isinstance(self.firmware, dict) else 2
        return bool(type(motor) is int and motor in (0, 1) and motor < count
            and self.tracker.online and self._generation == self.tracker.generation
            and _firmware_version(self.firmware) >= (1, 8, 0)
            and self.caps and self.caps.get('boot') and not self.caps.get('init_reason', 0)
            and self.caps.get('contract', 1) == 1
            and self.caps.get('feature_bits', 0) & CAP_RUNTIME_GAINS
            and self.caps.get('config_mask', 0) & (1 << motor))

    def error(self, motor, loop, algorithm, values):
        if not self.supports(motor):
            return '需固件 1.8 及在线增益能力；当前未确认'
        try:
            validate_values(loop, algorithm, values)
        except ValueError as exc:
            return str(exc)
        if self.busy:
            return '已有增益请求待确认；仅可查询回执或断开'
        if self.locked or not self.config or self.config.get('busy'):
            return '设备任务或配置占用；仅可读取'
        if len(self.tracker.pending) >= self.tracker.NORMAL_LIMIT:
            return '本机命令窗口繁忙；尚未发送增益，请稍后应用'
        if any(item['cmd'] in MUTATING_COMMANDS for item in self.tracker.pending.values()):
            return '已有控制或配置请求在途；等待结果后再应用'
        key = (motor, loop)
        value = self.statuses.get(key)
        if (key not in self._read_verified or not value
            or value['current_revision'] != self._current_revision):
            return '先读取当前控制环的增益、算法和修订号'
        if value['request_state'] == QUEUED:
            return '设备已有增益请求排队；先读取终态'
        if value['current_algo'] != algorithm:
            return '算法已变化；在线增益不能切换算法，请重新读取'
        return None

    def apply(self, motor, loop, algorithm, values, request_id=None):
        try:
            values = tuple(values)
        except TypeError:
            self.notice = '增益组必须包含三个有限数值'
            self._emit()
            return False
        error = self.error(motor, loop, algorithm, values)
        if error:
            self.notice = error
            self._emit()
            return False
        request_id = secrets.randbelow(0xffffffff) + 1 if request_id is None else request_id
        revision = self.statuses[(motor, loop)]['current_revision']
        try:
            payload = set_payload(self.caps['boot'], request_id, revision, motor, loop, algorithm, values)
        except ValueError as exc:
            self.notice = str(exc)
            self._emit()
            return False
        intent = dict(boot=self.caps['boot'], generation=self._generation, request_id=request_id,
                      motor=motor, loop=loop, algorithm=algorithm, revision=revision,
                      values=struct.unpack_from('<3f', payload, 16), payload=payload,
                      polls=0, next_poll=self.clock() + self.POLL_INTERVAL_S,
                      deadline=self.clock() + self.RECOVERY_TIMEOUT_S, exhausted=False)
        self.pending = intent
        self.notice = '增益组已请求；等待采样边界回执与当前值确认，不自动保存'
        self._emit()
        if self.pending is not intent or not self.supports(motor):
            return False
        return self.tracker.submit(CMD_SET, payload, label='在线增益组') is not None

    def read(self, motor, loop):
        if not self.supports(motor):
            return False
        item = self.pending
        request_id = (item['request_id'] if item and 'nak_code' not in item
                      and (motor, loop) == (item['motor'], item['loop']) else 0)
        try:
            payload = get_payload(self.caps['boot'], request_id, motor, loop)
        except ValueError:
            return False
        return self.tracker.submit(CMD_GET, payload, label='读取在线增益回执', quiet=True) is not None

    def _query_pending(self):
        item = self.pending
        if not item or not self.supports(item['motor']):
            return
        now = self.clock()
        if item['polls'] >= self.MAX_RECOVERY_READS or now >= item['deadline']:
            if not item['exhausted']:
                item['exhausted'] = True
                self.notice = '增益结果仍未知；自动查询已结束，仍锁定写入，请手动读取回执或断开'
                self._emit()
            return
        payload = get_payload(item['boot'], 0 if 'nak_code' in item else item['request_id'],
                              item['motor'], item['loop'])
        if any(t['cmd'] == CMD_GET and t['payload'] == payload for t in self.tracker.pending.values()):
            return
        item['polls'] += 1
        item['next_poll'] = now + self.POLL_INTERVAL_S
        self.read(item['motor'], item['loop'])

    def on_response(self, event):
        if (event.get('response_cmd') != RSP_STATUS or event.get('generation') != self._generation
            or not reply_matches(event.get('cmd'), event.get('payload', b''), RSP_STATUS,
                                 event.get('response_payload', b''))):
            return
        if event['cmd'] == CMD_SET and (self.pending is None
                or event['payload'] != self.pending['payload']):
            # A receipt GET may already have resolved this SET. Its delayed
            # queued reply cannot replace that newer readback or a new intent.
            return
        value = parse_status(event['response_payload'])
        if not self.supports(value['motor']) or value['boot'] != self.caps['boot']:
            return
        value['generation'] = self._generation
        key = (value['motor'], value['loop'])
        self.statuses[key], self.status_times[key] = value, self.clock()
        self._current_revision = value['current_revision']
        if event['cmd'] == CMD_GET:
            self._read_verified.add(key)
        item = self.pending
        if (item and 'nak_code' in item and key == (item['motor'], item['loop'])
            and event['cmd'] == CMD_GET and event.get('seq') == item.get('nak_read_seq')):
            # An authoritative SET NAK proves this write was rejected. It may
            # have no retained receipt, so reconcile with a *new* current GET.
            # Preserve the NAK namespace instead of inventing a firmware reason.
            self.receipt = dict(boot=item['boot'], generation=item['generation'],
                request_id=item['request_id'], motor=item['motor'], loop=item['loop'],
                request_state=REJECTED, requested_algo=item['algorithm'],
                requested_values=item['values'], expected_revision=item['revision'],
                nak_code=item['nak_code'], detail=item['nak_detail'], current_status=dict(value))
            self.pending = None
            self.notice = '设备已拒绝增益：%s；当前值已回读，可修改草稿后重新应用' % item['nak_detail']
            self._emit()
            return
        if item and (value['boot'], value['request_id'], *key) == (
                item['boot'], item['request_id'], item['motor'], item['loop']):
            self.receipt = dict(value)
            same_intent = (value['expected_revision'] == item['revision']
                and value['requested_algo'] == item['algorithm']
                and _pack_values(value['requested_values']) == item['payload'][16:])
            state = value['request_state']
            if same_intent and state == APPLIED:
                expected_revision = (item['revision'] + (0 if value['flags'] & UNCHANGED else 1)) & 0xffffffff
                confirmed = (value['flags'] & CURRENT_MATCHES and value['reason'] == 0
                    and value['applied_revision'] == expected_revision
                    and value['current_algo'] == item['algorithm']
                    and _pack_values(value['current_values']) == item['payload'][16:])
                if confirmed:
                    self.pending = None
                    self.notice = '在线增益已在 RAM 应用并回读确认；未保存到 Flash'
                    self.applied.emit(dict(value))
                else:
                    self.notice = '增益回执与当前值不一致；结果待核实，未重发'
            elif same_intent and state in (REJECTED, CANCELLED):
                self.pending = None
                self.notice = '%s：%s；当前值已回读' % (STATE_NAMES[state], JOB_REASON_NAMES[value['reason']])
            elif same_intent and state == QUEUED:
                self.notice = '增益已排队；尚未在采样边界确认应用'
            else:
                self.notice = '增益请求身份或内容不一致；仍锁定写入，未重发'
            self._emit()
            if self.pending is item and same_intent and state == QUEUED:
                self._query_pending()
            return
        if not item:
            self.notice = '当前增益与修订号已读取；修改草稿后可应用增益组'
        self._emit()

    def on_event(self, event):
        if event.get('generation') != self._generation:
            return
        cmd, phase = event['cmd'], event['phase']
        if cmd in MUTATING_COMMANDS - {CMD_SET} and phase == 'queued':
            self._read_verified.clear()
        item = self.pending
        if not item:
            return
        query = get_payload(item['boot'], 0 if 'nak_code' in item else item['request_id'],
                            item['motor'], item['loop'])
        if cmd == CMD_GET and phase == 'queued' and 'nak_code' in item and event.get('payload') == query:
            # A current read already in flight before the NAK is insufficient.
            item['nak_read_seq'] = event['seq']
        if cmd == CMD_SET and event.get('payload') == item['payload'] and phase in (
                'nak', 'timeout', 'cancelled', 'send_failed'):
            if phase == 'nak':
                item['nak_code'] = event['response_payload'][1]
                item['nak_detail'] = event.get('detail', '设备拒绝')
            self.notice = '增益结果未确认：%s；只查询回执，不重发增益' % event.get('detail', phase)
            self._emit()
            self._query_pending()
        elif cmd == CMD_GET and event.get('payload') == query and phase in (
                'nak', 'timeout', 'cancelled', 'send_failed'):
            prefix = '设备已拒绝增益 (%s)；' % item['nak_detail'] if 'nak_code' in item else ''
            self.notice = prefix + '回执未取得：%s；写入仍锁定' % event.get('detail', phase)
            self._emit()

    def poll(self):
        if self.pending and self.clock() >= self.pending['next_poll']:
            self._query_pending()

    def disconnected(self):
        uncertain = self.pending is not None
        self._clear_session()
        self.caps = self.config = self.firmware = None
        self._generation = self._boot = None
        self.notice = ('连接断开；旧增益请求结果未知，重连须重新读取' if uncertain
                       else '连接断开；当前增益证明已失效，重连须重新读取')
        self._emit()
