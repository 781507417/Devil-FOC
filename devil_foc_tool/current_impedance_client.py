"""Current-unit haptics lifecycle: one SET, exact readback, GET-only recovery."""
import math
import secrets
import time
from PyQt5.QtCore import QObject, QTimer, pyqtSignal
from current_impedance_codec import (CAP_CURRENT_IMPEDANCE, set_payload,
    get_payload, parse_snapshot, classify_snapshot)


class CurrentImpedanceClient(QObject):
    changed = pyqtSignal()
    busy_changed = pyqtSignal(bool)
    applied = pyqtSignal(object)

    def __init__(self, tracker, parent=None, clock=time.perf_counter):
        super().__init__(parent)
        self.tracker, self.clock = tracker, clock
        self.caps = self.config = self.firmware = None
        self.pending = None
        self.parameters, self.axis_context = {}, {}
        self.snapshots, self.snapshot_times, self.notices = {}, {}, {}
        self.locked = self._last_busy = False
        self._target_get_required = set()
        self._generation = self._boot = self._revision = None
        self._last_poll = 0.
        tracker.response.connect(self.on_response)
        tracker.command_event.connect(self.on_event)
        self.timer = QTimer(self); self.timer.setInterval(500)
        self.timer.timeout.connect(self.poll); self.timer.start()

    @property
    def busy(self): return self.pending is not None

    def _emit(self):
        if self.busy != self._last_busy:
            self._last_busy = self.busy; self.busy_changed.emit(self.busy)
        self.changed.emit()

    def _invalidate(self):
        self.pending = None
        self._target_get_required.clear()
        self.parameters.clear(); self.axis_context.clear()
        self.snapshots.clear(); self.snapshot_times.clear()

    def set_context(self, caps, config, firmware, locked=False):
        caps, config = dict(caps) if caps else None, dict(config) if config else None
        firmware = dict(firmware) if isinstance(firmware, dict) else firmware
        generation, boot = self.tracker.generation, caps.get('boot') if caps else None
        if (caps, config, firmware, bool(locked), generation) == (self.caps, self.config, self.firmware, self.locked, self._generation):
            return
        if ((self._generation is not None and generation != self._generation) or
                (self._boot is not None and boot is not None and boot != self._boot)):
            self._invalidate()
        if config and self._revision != config['ram_revision']:
            self.parameters.clear()
            if (self.pending and self.pending.get('require_get') and config['boot'] == boot
                    and config['ram_revision'] != self.pending['revision']):
                self.notices[self.pending['motor']] = '配置修订号已改变；请重新应用完整目标'
                self.pending = None
        self.caps = caps
        self.config = config if caps and config and config['boot'] == caps['boot'] else None
        self.firmware, self.locked, self._generation, self._boot = firmware, bool(locked), generation, boot
        self._revision = self.config['ram_revision'] if self.config else None
        self._emit()

    def set_axis_context(self, motor, state, feedback, feedback_time):
        self.axis_context[motor] = state, feedback, feedback_time

    def require_fresh_target_readback(self, motors):
        self._target_get_required.update(motors)

    def target_readback_required(self, motor):
        return motor in self._target_get_required

    def on_parameter(self, motor, pid, value):
        if pid in (0x0105, 0x0107) and self.config and math.isfinite(value):
            self.parameters.setdefault(motor, {})[pid] = value
            self._emit()

    def supports(self, motor):
        version = self.firmware.get('fw') if isinstance(self.firmware, dict) else self.firmware
        try: supported = tuple(map(int, version.split('.'))) >= (1, 9, 0)
        except (ValueError, AttributeError): supported = False
        return bool(supported and motor in (0, 1) and self.tracker.online and self.caps
            and self.caps['boot'] and not self.caps.get('init_reason', 0)
            and self.caps['feature_bits'] & CAP_CURRENT_IMPEDANCE
            and self.caps['config_mask'] & (1 << motor))

    def error(self, motor, target):
        if not self.supports(motor): return '需要固件 1.9 电流保持/阻尼能力确认'
        if not self.config or self.config['busy'] or self.locked or self.busy:
            return '任务或待确认请求占用；可读取或停止'
        if any(item['key'] == ('motion', bytes((motor,))) for item in self.tracker.pending.values()):
            return '同轴目标 / 启停请求尚未回复'
        state, feedback, when = self.axis_context.get(motor, (None, None, None))
        if not state or not state.get('_valid', False) or self.clock() - state.get('_received_at', 0) > 1.5:
            return '先读取新鲜的轴状态'
        if state['faults'] or state['state'] not in (0, 3): return '仅无故障停止 / 运行状态可应用'
        if state['state'] == 3 and not (state.get('calibrated') and state.get('aligned')):
            return '运行状态须确认已校准且已对齐'
        if (not feedback or when is None or self.clock() - when > 1.5
            or feedback['boot'] != self.caps['boot'] or feedback['revision'] != self.config['ram_revision']):
            return '先读取反馈来源与当前配置修订号'
        if feedback['source'] not in (0, 1): return '纯无感不支持位置保持 / 阻尼'
        limits = self.parameters.get(motor, {})
        if len(limits) != 2: return '先读取电流限幅与速度限幅；不需要 Kt'
        try: target.validate(limits.get(0x0105), limits.get(0x0107))
        except (ValueError, OverflowError) as exc: return str(exc)
        return None

    def apply(self, motor, target, request_id=None):
        error = self.error(motor, target)
        if error:
            self.notices[motor] = error; self._emit(); return False
        request_id = request_id or secrets.randbelow(0xffffffff) + 1
        target = target.normalized()
        boot, revision = self.caps['boot'], self.config['ram_revision']
        payload = set_payload(boot, request_id, revision, motor, target)
        self.pending = dict(boot=boot, revision=revision, request_id=request_id,
            motor=motor, target=target, generation=self.tracker.generation, stop=False,
            require_get=self.target_readback_required(motor), requested_at=self.clock())
        self.notices[motor] = '已提交完整电流目标；等待回读，不自动启动'
        self._emit()
        return self.tracker.submit(0x1f, payload, label='电流保持 / 阻尼目标') is not None

    def read_status(self, motor):
        return bool(self.supports(motor) and self.tracker.submit(0x20,
            get_payload(self.caps['boot'], motor), quiet=True) is not None)

    def on_response(self, event):
        if event.get('response_cmd') != 0x92 or event.get('generation') != self.tracker.generation: return
        try: value = parse_snapshot(event['response_payload'])
        except ValueError: return
        if not self.caps or value['boot'] != self.caps['boot']: return
        motor = value['motor']; value['generation'] = self.tracker.generation
        self.snapshots[motor], self.snapshot_times[motor] = value, self.clock()
        item = self.pending
        if item and item['motor'] == motor and item['generation'] == self.tracker.generation:
            result = classify_snapshot(value, item['boot'], item['request_id'], item['target'])
            if item['stop'] and value['state'] in (0, 4) and not value['flags'] & 1: result = 'cleared'
            if result == 'applied' and value['revision'] != item['revision']: result = 'unknown'
            if result == 'applied' and item['require_get']:
                if item['stop'] or not self.config or self.config['ram_revision'] != item['revision']:
                    result = 'unknown'
                elif event['cmd'] != 0x20 or event['queued_at'] < item['requested_at']:
                    self.notices[motor] = '等待独立 GET 确认新修订号下的完整目标'
                    self.read_status(motor)
                    self._emit()
                    return
            self.notices[motor] = {'applied': '完整目标已回读确认；仅 RAM，不自动启动',
                'cleared': '目标已清除；再次启动前须重新应用',
                'unknown': '结果未知；只读取核对，不重发目标'}[result]
            if result != 'unknown': self.pending = None
            if result == 'applied':
                self._target_get_required.discard(motor)
                self.applied.emit(dict(value))
        self._emit()

    def on_event(self, event):
        cmd, phase, payload = event['cmd'], event['phase'], event['payload']
        if cmd == 7 and phase == 'queued' and payload:
            self.parameters.pop(payload[0], None); self._emit()
        item = self.pending
        if (item and item['require_get'] and cmd == 3 and phase == 'queued'
                and payload == bytes((item['motor'], 0))):
            item['stop'] = True
        if cmd == 3 and phase == 'ack' and len(payload) == 2 and payload[1] == 0:
            if item and item['motor'] == payload[0]: item['stop'] = True
            self.read_status(payload[0])
        if not item or cmd != 0x1f or len(payload) != 41: return
        if (payload[:8] != set_payload(item['boot'], item['request_id'], item['revision'], item['motor'], item['target'])[:8]
                or event['generation'] != item['generation']): return
        if phase == 'nak':
            self.pending = None; self.notices[item['motor']] = event['detail']; self._emit()
        elif phase in ('timeout', 'cancelled', 'send_failed'):
            self.notices[item['motor']] = '结果未确认；仅查询回读，不自动重发'
            self._emit(); self.read_status(item['motor'])

    def poll(self):
        if self.pending and self.clock() - self._last_poll >= .75:
            self._last_poll = self.clock(); self.read_status(self.pending['motor'])
        self.changed.emit()

    def disconnected(self):
        self._invalidate(); self.caps = self.config = self.firmware = None
        self.notices = {0: '连接断开；旧目标未确认，不自动重发', 1: '连接断开；旧目标未确认，不自动重发'}
        self._emit()
