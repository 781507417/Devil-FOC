"""Bounded, single-flight parameter requests; never retry an ambiguous write."""
from collections import deque
import math
from PyQt5.QtCore import QObject, QTimer, pyqtSignal
import protocol


class ParamTransactions(QObject):
    value_received = pyqtSignal(int, int, float)
    write_confirmed = pyqtSignal(int, int, float, object)
    failed = pyqtSignal(int, int, str)
    busy_changed = pyqtSignal(bool)
    MAX_PENDING = 96

    def __init__(self, send, parent=None, timeout_ms=1200):
        super().__init__(parent)
        self.send = send
        self.strict_seq = False
        self.queue = deque()
        self.active = None
        self.timer = QTimer(self)
        self.timer.setSingleShot(True)
        self.timer.setInterval(timeout_ms)
        self.timer.timeout.connect(self._timeout)

    @property
    def busy(self):
        return self.active is not None or bool(self.queue)

    @property
    def ki_write(self):
        return self.active if self.active and 'boot' in self.active else None

    def enqueue(self, motor, pid, value=None, token=None, **context):
        if value is None and any(t['motor'] == motor and t['pid'] == pid
                                 and t['value'] is None
                                 for t in list(self.queue) + ([self.active] if self.active else [])):
            return True
        if len(self.queue) + bool(self.active) >= self.MAX_PENDING:
            self.failed.emit(motor, pid, '参数队列已满；未发送')
            return False
        self.queue.append(dict(motor=motor, pid=pid, value=value, token=token, **context))
        self._next()
        return True

    def _next(self):
        if self.active or not self.queue:
            self.busy_changed.emit(self.busy)
            return
        t = self.active = self.queue.popleft()
        self.busy_changed.emit(True)
        if self.active is t:
            phase = 'before' if self.ki_write else 'ack' if t['value'] is not None else 'read'
            self._send(phase)

    def _send(self, phase):
        t = self.active
        t['phase'] = phase
        t['seq'] = None
        if phase == 'ack':
            cmd = protocol.CMD_PARAM_SET
            payload = protocol.payload_param_set(t['motor'], t['pid'], t['value'])
        elif phase == 'revision':
            cmd, payload = protocol.CMD_CONFIG_STATUS, b''
        else:
            cmd = protocol.CMD_PARAM_GET
            payload = protocol.payload_param_get(t['motor'], t['pid'])
        t['seq'] = self.send(cmd, payload)
        if self.active is not t:
            return
        if t['seq'] is None:
            self.cancel('未连接或发送失败；写入结果未确认')
        else:
            self.timer.start()

    def on_ack(self, seq, ok, code):
        t = self.active
        if not t or seq != t['seq']:
            return
        if not ok:
            self.cancel('设备拒绝: ' + protocol.CODE_NAMES.get(code, str(code)))
        elif t['phase'] == 'ack':
            if self.ki_write and code != protocol.CODE_QUEUED:
                self.cancel('Ki 的 ACK 状态异常；请重新应用')
                return
            self.timer.stop()
            self._send('read')

    def on_value(self, seq, motor, pid, value):
        t = self.active
        if (not t or t['phase'] not in ('before', 'read') or (motor, pid) != (t['motor'], t['pid'])
                or ((self.strict_seq or pid == protocol.MOTOR_PARAM_CURRENT_IMPEDANCE_KI) and seq != t['seq'])):
            return
        if not math.isfinite(value):
            self.cancel('设备回读为非有限数值')
            return
        self.timer.stop()
        if self.ki_write:
            if t['phase'] == 'before':
                limits = protocol.PARAMS[pid]
                if not limits['lo'] <= value <= limits['hi']:
                    self.cancel('Ki 写入前的设备值超出范围')
                    return
                # The firmware leaves the revision unchanged for an identical float32 write.
                changed = not protocol.ki_readback_matches(t['value'], value)
                t['expected_revision'] = (t['revision'] + changed) & 0xffffffff
                self._send('ack')
            elif protocol.ki_readback_matches(t['value'], value):
                t['readback'] = value
                self._send('revision')
            else:
                self.cancel('Ki 的 float32 回读不一致；请重新应用')
            return
        if t['value'] is not None:
            if not math.isclose(value, t['value'], rel_tol=2e-6, abs_tol=1e-9):
                self.cancel('回读不一致：期望 %.9g，收到 %.9g' % (t['value'], value))
                return
        self._complete(t, value)

    def on_revision(self, seq, config):
        t = self.ki_write
        if not t or t['phase'] != 'revision' or seq != t['seq']:
            return
        if (config['boot'] != t['boot'] or config['busy']
                or config['ram_revision'] != t['expected_revision']):
            self.cancel('Ki 的 RAM 修订号未确认；请重新应用')
            return
        self.timer.stop()
        self._complete(t, t['readback'])

    def _complete(self, t, value):
        if t['value'] is not None:
            self.write_confirmed.emit(t['motor'], t['pid'], value, t['token'])
        self.value_received.emit(t['motor'], t['pid'], value)
        if self.active is t:
            self.active = None
        self._next()

    def _timeout(self):
        self.cancel('参数事务超时；结果未知，未重试，剩余批次已取消')

    def cancel(self, reason='参数事务已取消'):
        self.timer.stop()
        pending = ([self.active] if self.active else []) + list(self.queue)
        self.active = None
        self.queue.clear()
        for t in pending:
            self.failed.emit(t['motor'], t['pid'], reason)
        self.busy_changed.emit(False)

    def read(self, motor, pid):
        return self.enqueue(motor, pid)

    def write(self, motor, pid, value, token=None):
        if pid == protocol.MOTOR_PARAM_CURRENT_IMPEDANCE_KI:
            raise ValueError('Ki 写入需要当前 boot 和 RAM 修订号')
        return self.enqueue(motor, pid, value, token)

    def write_ki(self, motor, value, token, boot, revision):
        if self.busy:
            return False
        pid = protocol.MOTOR_PARAM_CURRENT_IMPEDANCE_KI
        value = protocol.param_parse_input(pid, str(value))
        return self.enqueue(motor, pid, value, token, boot=boot, revision=revision)
