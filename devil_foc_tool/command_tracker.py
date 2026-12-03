"""GUI-thread request correlation and bounded command lifecycle; no motor retries."""
from collections import Counter, deque
import struct
import time
from PyQt5.QtCore import QObject, QTimer, pyqtSignal
import protocol

NAMES = {protocol.CMD_PING: 'PING', protocol.CMD_GET_STATUS: '状态',
         protocol.CMD_MOTOR_ACTION: '动作', protocol.CMD_SET_TARGET: '目标',
         protocol.CMD_TELEM_CONFIG: '遥测配置', protocol.CMD_PARAM_GET: '读参数',
         protocol.CMD_PARAM_SET: '写参数', protocol.CMD_GET_DIAG: '诊断'}
REPLIES = {protocol.CMD_PING: protocol.RSP_INFO,
           protocol.CMD_GET_STATUS: protocol.RSP_STATUS,
           protocol.CMD_PARAM_GET: protocol.RSP_PARAM_VALUE,
           protocol.CMD_GET_DIAG: protocol.RSP_DIAG}
READS = frozenset(REPLIES)
REPLIES.update({protocol.CMD_GET_CAPS: protocol.RSP_CAPS,
                protocol.CMD_CONFIG_STATUS: protocol.RSP_CONFIG,
                protocol.CMD_APPLY_ALGORITHMS: protocol.RSP_CONFIG,
                protocol.CMD_GET_JOB_RESULT: protocol.RSP_JOB_RESULT})
REPLIES.update({cmd: protocol.RSP_JOB for cmd in (
    protocol.CMD_AUTOTUNE_START, protocol.CMD_GET_JOB, protocol.CMD_CANCEL_JOB,
    protocol.CMD_CONFIG_SAVE, protocol.CMD_CONFIG_LOAD, protocol.CMD_CONFIG_DEFAULTS)})
READS = frozenset(REPLIES)
REPLIES.update({0x13: 0x8c, 0x14: 0x8d, 0x15: 0x8d, 0x16: 0x8d, 0x17: 0x8d, 0x18: 0x8e, 0x19: 0x8c})
REPLIES.update({0x1a: 0x8f, 0x1b: 0x8f})
REPLIES.update({0x1c: 0x90})
REPLIES.update({0x1d: 0x91, 0x1e: 0x91})
REPLIES.update({0x1f: 0x92, 0x20: 0x92})
READS = frozenset(REPLIES)
FINAL = frozenset(('reply', 'ack', 'nak', 'timeout', 'cancelled', 'send_failed'))


class CommandTracker(QObject):
    command_event = pyqtSignal(dict)
    response = pyqtSignal(dict)  # matched request, response cmd/payload, timings
    NORMAL_LIMIT = 6
    TOTAL_LIMIT = 8

    def __init__(self, send, parent=None, clock=time.perf_counter, timeout=1.2):
        super().__init__(parent)
        self.send = send
        self.clock = clock
        self.timeout = timeout
        self.strict_seq = False
        self.online = False
        self.generation = 0
        self.session_started = 0.0
        self.pending = {}
        self.recent = {}
        self.history = deque(maxlen=512)
        self.stats = Counter()
        self.rtts = deque(maxlen=512)
        self._seq = 0
        self.timer = QTimer(self)
        self.timer.setInterval(50)
        self.timer.timeout.connect(self.expire)
        self.timer.start()

    def begin_session(self, generation):
        self.online = False
        self.cancel_all('连接会话更换；在途命令结果可能未知')
        self.generation = generation
        self.online = True
        self.strict_seq = False
        self.session_started = self.clock()
        self.recent.clear()
        self.stats.clear()
        self.rtts.clear()

    def end_session(self, reason='连接断开；不保证电机已停止'):
        self.online = False
        self.cancel_all(reason)

    def _emit(self, item, phase, detail='', **extra):
        event = dict(item, phase=phase, detail=detail, event_at=self.clock(), **extra)
        self.history.append(event)
        self.command_event.emit(event)
        return event

    def _allocate(self, emergency=False):
        now = self.clock()
        self.recent = {seq: until for seq, until in self.recent.items() if until > now}
        ordinary = [(self._seq + i) & 255 for i in range(1, 257)
                    if ((self._seq + i) & 255) < 254]
        # Reserve two sequence IDs as well as two pending slots for supported axes.
        candidates = [254, 255] + ordinary if emergency else ordinary
        for seq in candidates:
            if seq not in self.pending and seq not in self.recent:
                self._seq = seq
                return seq
        return None

    @staticmethod
    def key(cmd, payload):
        if cmd == 0x1d:
            return 'runtime_gains',  # one atomic gain write across all axes/loops
        if cmd == 0x1e:
            return cmd, bytes(payload)
        if cmd in (0x1a, 0x1f):
            return 'motion', bytes(payload[12:13])
        if cmd in (0x1b,0x1c,0x20):
            return cmd, bytes(payload)
        if 0x09 <= cmd <= 0x19:
            return cmd, bytes(payload)
        if cmd == protocol.CMD_PING:
            return cmd,
        if cmd in (protocol.CMD_PARAM_GET, protocol.CMD_PARAM_SET):
            return cmd, bytes(payload[:3])
        # Serialize motion commands per axis: never silently reorder START/target.
        if cmd in (protocol.CMD_MOTOR_ACTION, protocol.CMD_SET_TARGET):
            return 'motion', bytes(payload[:1])
        return cmd, bytes(payload[:1])

    def submit(self, cmd, payload=b'', label=None, quiet=False, priority=False):
        payload = bytes(payload)
        key = self.key(cmd, payload)
        item = dict(cmd=cmd, payload=payload, label=label or NAMES.get(cmd, hex(cmd)),
                    motor=payload[0] if payload and cmd != protocol.CMD_PING else None,
                    quiet=quiet, generation=self.generation, queued_at=self.clock(),
                    sent_at=None, seq=None, key=key)
        if cmd in (0x1a, 0x1b, 0x1f, 0x20):
            offset = 12 if cmd in (0x1a, 0x1f) else 4
            item['motor'] = payload[offset] if len(payload) > offset else None
        elif cmd==0x1c:
            item['motor']=None
        elif cmd in (0x1d, 0x1e):
            offset = 12 if cmd == 0x1d else 8
            item['motor'] = payload[offset] if len(payload) > offset else None
        if not self.online:
            self._emit(item, 'send_failed', '未连接/未建立通信会话')
            return None
        stop = (cmd == protocol.CMD_MOTOR_ACTION and len(payload) == 2
                and payload[1] == protocol.ACTION_STOP)
        if any(t['key'] == key for t in self.pending.values()) and not stop:
            if not quiet:
                self._emit(item, 'send_failed', '相同轴/请求尚未回复，未重复下发')
            return None
        if len(self.pending) >= (self.TOTAL_LIMIT if stop else self.NORMAL_LIMIT):
            self.stats['backpressure'] += 1
            if not quiet:
                self._emit(item, 'send_failed', '在途命令窗口已满，未下发；稍后重试读取')
            return None
        seq = self._allocate(emergency=stop)
        if seq is None:
            self.stats['backpressure'] += 1
            self._emit(item, 'send_failed', '序号短期保留窗口耗尽，未下发')
            return None
        item['seq'] = seq
        self.pending[seq] = item
        self._emit(item, 'queued', '本机排队，尚未确认写入串口')
        # Qt direct slots may synchronously disconnect/cancel during this signal.
        if not self.online or item['generation'] != self.generation or self.pending.get(seq) is not item:
            return None
        try:
            actual = self.send(cmd, payload, priority=priority or stop, seq=seq)
        except Exception as exc:
            self._finish(seq, 'send_failed', str(exc))
            return None
        if actual is None:
            self._finish(seq, 'send_failed', '串口队列拒绝/已断开；未确认发送')
            return None
        return seq

    def on_transmitted(self, generation, seq, cmd, when):
        if generation != self.generation:
            return
        item = self.pending.get(seq)
        if (item is not None and item['cmd'] == cmd and when >= item['queued_at']
                and item['sent_at'] is None):
            item['sent_at'] = when
            self.stats['sent'] += 1
            self._emit(item, 'sent', '串口写入完成，等待设备回复',
                       queue_ms=max(0.0, (when - item['queued_at']) * 1000))

    def on_cancelled(self, generation, seq, cmd):
        item = self.pending.get(seq)
        if generation == self.generation and item is not None and item['cmd'] == cmd:
            self._finish(seq, 'cancelled', '链路关闭或STOP取消了尚未写入的命令')

    @staticmethod
    def _valid_reply(item, cmd, payload):
        request = item['payload']
        if cmd in (0x88, 0x89, 0x8a, 0x8b, 0x8c, 0x8d, 0x8e, 0x8f, 0x90, 0x91, 0x92):
            return protocol.response_matches(item['cmd'], request, cmd, payload)
        if cmd == protocol.RSP_PARAM_VALUE:
            return len(payload) == 7 and payload[:3] == request[:3]
        if cmd == protocol.RSP_STATUS:
            return len(payload) in (72, 88) and payload[:1] == request[:1]
        if cmd == protocol.RSP_DIAG:
            return len(payload) == 47 and payload[:1] == request[:1]
        if cmd == protocol.RSP_INFO:
            return len(payload) == 5
        return False

    def on_frame(self, generation, seq, cmd, payload, when):
        if generation != self.generation or not self.online or when < self.session_started:
            return False
        payload = bytes(payload)
        if cmd in (protocol.RSP_ACK, protocol.RSP_NAK):
            if len(payload) != 2 or (self.strict_seq and seq != payload[0]):
                self.stats['unmatched'] += 1
                return False
            item = self.pending.get(payload[0])
            if item is None or (cmd == protocol.RSP_ACK and item['cmd'] in READS):
                self.stats['unmatched'] += 1
                return False
        else:
            candidates = [self.pending[seq]] if self.strict_seq and seq in self.pending else (
                [] if self.strict_seq else list(self.pending.values()))
            item = next((t for t in candidates
                         if REPLIES.get(t['cmd']) == cmd and self._valid_reply(t, cmd, payload)), None)
            if item is None:
                self.stats['unmatched'] += 1
                return False
        if item['sent_at'] is None or when < item['sent_at']:
            self.stats['unmatched'] += 1
            return False
        phase = 'nak' if cmd == protocol.RSP_NAK else ('ack' if cmd == protocol.RSP_ACK else 'reply')
        detail = ('设备拒绝: ' + protocol.CODE_NAMES.get(payload[1], str(payload[1]))) if phase == 'nak' else (
            'ACK 已受理；不代表电机动作完成' if phase == 'ack' else '数据响应已匹配')
        done = self._finish(item['seq'], phase, detail, response_cmd=cmd,
                            response_payload=payload, received_at=when,
                            rtt_ms=max(0.0, (when - (item['sent_at'] or item['queued_at'])) * 1000))
        self.response.emit(done)
        return True

    def _finish(self, seq, phase, detail, **extra):
        item = self.pending.pop(seq, None)
        if item is None:
            return None
        # No reuse within two reply deadlines. Not a substitute for device session IDs.
        self.recent[seq] = self.clock() + 2 * self.timeout
        self.stats[phase] += 1
        if 'rtt_ms' in extra:
            self.rtts.append(extra['rtt_ms'])
        return self._emit(item, phase, detail, **extra)

    def expire(self):
        now = self.clock()
        for seq, item in list(self.pending.items()):
            sent = item['sent_at']
            if now - (sent if sent is not None else item['queued_at']) > self.timeout:
                self._finish(seq, 'timeout', '等待回复超时，结果未知；未自动重试' if sent is not None
                             else '发送队列超时，结果未知；不得据此认为命令未执行')

    def cancel_all(self, reason):
        for seq in list(self.pending):
            self._finish(seq, 'cancelled', reason)

    def snapshot(self):
        values = sorted(self.rtts)
        return dict(self.stats, pending=len(self.pending), generation=self.generation,
                    strict_seq=self.strict_seq,
                    rtt_p50_ms=values[len(values) // 2] if values else None,
                    rtt_p95_ms=values[min(len(values) - 1, int(len(values) * .95))] if values else None)
