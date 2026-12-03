"""Feedback transactions and runtime client. Only read queries may repeat."""
import secrets
import struct
import time
from PyQt5.QtCore import QObject, QTimer, pyqtSignal
import protocol as p
from sensorless_codec import (CAP_FEEDBACK_CONFIG, CAP_SENSORLESS, ConfigPages,
    FeedbackConfig, REASON_NAMES, TXN_NAMES, start_payload)

class SensorlessClient(QObject):
    changed = pyqtSignal()
    busy_changed = pyqtSignal(bool)

    def __init__(self, tracker, parent=None, clock=time.perf_counter):
        super().__init__(parent)
        self.tracker, self.clock = tracker, clock
        self.caps = self.config = None
        self._known_boot = None
        self._seen_revision = None
        self._confirm_revision = None
        self._readback_ok = False
        self._job_busy = False
        self._dual_start = False
        self._reconcile = None
        self.statuses, self.configs = {}, {}
        self.status_times = {}
        self.txn = None
        self.candidate = self.receipt = None
        self._fields = []
        self._expected_field = None
        self._pages = None
        self._read_motor = 0
        self._sweep_read = {}
        self._uncertain = False
        self._starting = None
        self._last_poll = 0
        self._last_locked = False
        self.notice = '未连接；等待能力查询'
        tracker.response.connect(self.on_response)
        tracker.command_event.connect(self.on_event)
        self.timer = QTimer(self)
        # 250 ms base tick; poll() throttles itself to 250 ms when busy/active
        # and 500 ms when idle so the GUI monitor tracks startup phases faster.
        self.timer.setInterval(250)
        self.timer.timeout.connect(self.poll)
        self.timer.start()

    @property
    def revision(self):
        return self.config['ram_revision'] if self.config else None

    @property
    def busy(self):
        return self.txn is not None or self._starting is not None or self._confirm_revision is not None or self._reconcile is not None

    @property
    def active(self):
        return any(status['flags'] & 64 for status in self.statuses.values())

    def _emit(self):
        locked = self.busy or self.active
        if locked != self._last_locked:
            self._last_locked = locked
            self.busy_changed.emit(locked)
        self.changed.emit()

    def set_context(self, caps, config, job_busy=False, firmware=None):
        self._job_busy = bool(job_busy)
        self._dual_start = False
        if isinstance(firmware, str):
            try:
                version = tuple(map(int, firmware.split('.')))
                self._dual_start = len(version) == 3 and version >= (1, 10, 2)
            except ValueError:
                pass
        old_boot = self._known_boot
        if caps and old_boot is not None and old_boot != caps['boot']:
            self.statuses.clear(); self.status_times.clear(); self.configs.clear()
            self.txn = self._starting = self._pages = None
            self._uncertain = False
            self._confirm_revision = None
            self._readback_ok = False
            self._reconcile = None
            self._sweep_read.clear()
            self.notice = '设备已重启；旧结果不代表当前运行或配置'
        if config and self._seen_revision is not None and self._seen_revision != config['ram_revision'] and self._confirm_revision != config['ram_revision']:
            self.configs.clear()
        if config: self._seen_revision = config['ram_revision']
        self.caps = caps
        if caps: self._known_boot = caps['boot']
        self.config = config if config and caps and config['boot'] == caps['boot'] else None
        self._finish_confirmation()
        self._emit()

    def disconnected(self):
        self.caps = self.config = None
        self.statuses.clear(); self.status_times.clear(); self.configs.clear()
        self._pages = None
        self._sweep_read.clear()
        self._uncertain = self.busy
        self.notice = '连接断开；动作/提交结果未知，未自动重发'
        self._emit()

    def supports(self, motor=0, start=False):
        bit = CAP_SENSORLESS if start else CAP_FEEDBACK_CONFIG
        return bool(self.tracker.online and self.caps and self.caps['boot'] and
                    not self.caps['init_reason'] and self.caps['feature_bits'] & bit and
                    self.caps['config_mask'] & (1 << motor))

    def ready(self, motor=0):
        return bool(self.supports(motor) and self.config and not self.config['busy'] and not self.busy and not self.active and not self._job_busy)

    def can_start(self, motor):
        if not self.supports(motor, start=True) or not self.config or self.config['busy'] or self.busy or self._job_busy:
            return False
        status = self.statuses.get(motor)
        if (not status or status['boot'] != self.caps['boot'] or status['revision'] != self.revision
            or status['source'] != 2 or status['flags'] & 64
            or (motor in self.status_times and self.clock() - self.status_times[motor] > 1.5)):
            return False
        if not self.active:
            return True
        # The target axis needs a quiet-sampling calibration before peer startup.
        if not self._dual_start or not status['flags'] & 128:
            return False
        return all(peer['phase'] == 6 and peer['source'] == 2 and peer['flags'] & 35 == 35
                   and peer['boot'] == self.caps['boot'] and peer['revision'] == self.revision
                   and self.clock() - self.status_times.get(axis, float('-inf')) <= 1.5
                   for axis, peer in self.statuses.items() if peer['flags'] & 64)

    def _send(self, cmd, values, **kwargs):
        return self.tracker.submit(cmd, p.encode(cmd, values), **kwargs)

    def read_status(self, motor=0):
        if not self.supports(motor):
            return False
        return self._send(p.CMD_FEEDBACK_STATUS, (self.caps['boot'], motor), quiet=True) is not None

    def read_config(self, motor=0, revision=None):
        if not self.supports(motor) or not self.config:
            return False
        self._pages = ConfigPages(self.caps['boot'], self.revision if revision is None else revision, motor)
        return self._send(p.CMD_FEEDBACK_CFG_READ, (*self._pages.identity, 0), quiet=True) is not None

    def apply_config(self, motor, candidate, txn=None):
        if not self.ready(motor) or not isinstance(candidate, FeedbackConfig):
            return False
        status = self.statuses.get(motor)
        if not status or candidate.source and not (status['source_mask'] & (1 << candidate.source)) or not (status['observer_mask'] & (1 << candidate.observer)):
            return False
        self.candidate = candidate
        self.txn = txn or secrets.randbelow(0xffffffff) + 1
        self._txn_boot, self._base_revision, self._txn_motor = self.caps['boot'], self.revision, motor
        self._expected_field = None
        self._fields = list(candidate.fields())
        self._uncertain = False
        self.notice = '逐字段暂存；完整候选由设备在提交时校验'
        self._emit()
        return self._send(p.CMD_FEEDBACK_CFG_BEGIN, (self._txn_boot, self.txn, self._base_revision, motor, 1)) is not None

    def _advance(self):
        if self._fields:
            field, bits = self._fields.pop(0)
            self._expected_field = field
            self._send(p.CMD_FEEDBACK_CFG_FIELD, (self._txn_boot, self.txn, field, bits))
        else:
            self._expected_field = None
            self.notice = 'COMMIT 仅发送一次；响应丢失后查询同一事务'
            self._send(p.CMD_FEEDBACK_CFG_FINISH, (self._txn_boot, self.txn, 1, self.candidate.crc))

    def query(self):
        if not self.caps:
            return False
        return self._send(p.CMD_FEEDBACK_CFG_QUERY, (self.caps['boot'], self.txn or 0), quiet=True) is not None

    def abort(self):
        if not self.txn or not self.caps:
            return False
        self._fields.clear(); self._uncertain = True
        return self._send(p.CMD_FEEDBACK_CFG_FINISH, (self._txn_boot, self.txn, 0, 0)) is not None

    def start(self, motor, mode, target, direction, allow_calibration=False):
        if not self.can_start(motor):
            return False
        status = self.statuses[motor]
        try:
            payload = start_payload(self.caps['boot'], self.revision, motor, mode, target, direction, allow_calibration)
        except ValueError as exc:
            self.notice = str(exc); self._emit(); return False
        self._starting = (motor, status['run_id'])
        self._start_queued_at = self.clock()
        self.notice = '启动仅发送一次；转子应已静止；无绝对位置/零速保持'
        self._emit()
        return self.tracker.submit(p.CMD_SENSORLESS_START, payload, label='显式无感启动') is not None

    def stop(self, motor=0):
        self._fields.clear(); self._uncertain = bool(self.txn)
        return self.tracker.submit(p.CMD_MOTOR_ACTION, p.payload_motor_action(motor, p.ACTION_STOP), priority=True, label='无感 STOP') is not None

    def on_response(self, event):
        cmd = event['response_cmd']
        if cmd not in (p.RSP_CONFIG, p.RSP_FEEDBACK_STATE, p.RSP_FEEDBACK_RECEIPT, p.RSP_FEEDBACK_PAGE):
            return
        values = p.decode(cmd, event['response_payload'])
        if not self.caps or values['boot'] != self.caps['boot']:
            return
        if cmd == p.RSP_CONFIG:
            self.config = values
            if self._reconcile is not None:
                self._reconcile['revision'] = values['ram_revision']
                self.read_config(self._reconcile['motor'])
            self._finish_confirmation()
        elif cmd == p.RSP_FEEDBACK_STATE:
            self.statuses[values['motor']] = values
            self.status_times[values['motor']] = self.clock()
            if self._reconcile is not None and values['motor'] == self._reconcile['motor']:
                self._reconcile['status_revision'] = values['revision']
                self._finish_reconciliation()
            if self._starting and values['motor'] == self._starting[0] and event['queued_at'] >= self._start_queued_at:
                self.notice = ('启动已确认' if values['run_id'] != self._starting[1] else '本次启动未确认；查询未发现新的运行序号，未自动重发')
                self._starting = None
        elif cmd == p.RSP_FEEDBACK_PAGE:
            if self._pages:
                try:
                    config = self._pages.add(values)
                except ValueError as exc:
                    self._pages = None; self.notice = str(exc); self._emit(); return
                if config:
                    self.configs[values['motor']] = config
                    self._pages = None
                    self.notice = '完整配置已回读，revision %d' % values['revision']
                    if self._reconcile is not None:
                        self._reconcile['pages_revision'] = values['revision']
                        self._finish_reconciliation()
                    if self._confirm_revision is not None:
                        self._readback_ok = bool(self.candidate and config.pack() == self.candidate.pack())
                        if not self._readback_ok: self.notice = '提交后回读与候选不符；结果未知'
                        self._finish_confirmation()
                else:
                    self._send(p.CMD_FEEDBACK_CFG_READ, (*self._pages.identity, 1), quiet=True)
        else:
            self.receipt = values
            if not self.txn or values['txn'] != self.txn or values['base_revision'] != self._base_revision or values['motor'] != self._txn_motor:
                return
            self.notice = TXN_NAMES[values['state']] + ' · ' + REASON_NAMES[values['reason']]
            if values['state'] in (2, 3):
                if values['candidate_crc'] != self.candidate.crc or values['current_revision'] != ((self._base_revision + 1) & 0xffffffff if values['state'] == 2 else self._base_revision):
                    self._uncertain = True; self.notice = '提交回执 CRC/修订不符；保持未知并回读'
                else:
                    self._confirm_revision = values['current_revision']
                    self._readback_ok = False
                    self._uncertain = False
                    self.notice = '提交终态已收到；等待当前 revision 和整组回读确认'
                    self.tracker.submit(p.CMD_CONFIG_STATUS, quiet=True)
                    self.read_config(self._txn_motor, self._confirm_revision)
            elif values['state'] in (4, 5):
                self.txn = None; self._uncertain = False
            elif values['state'] == 6:
                self.txn = None; self._uncertain = False
                self.tracker.submit(p.CMD_CONFIG_STATUS, quiet=True)
            elif values['state'] == 1 and not self._uncertain:
                if self._expected_field is None or values['received_bitmap'] & (1 << (self._expected_field-1)):
                    self._advance()
        self._emit()

    def _finish_confirmation(self):
        if (self._confirm_revision is not None and self._readback_ok and self.config and
            self.config['ram_revision'] == self._confirm_revision):
            self.notice = '已应用并确认回读 · revision %d' % self._confirm_revision
            self._confirm_revision = None
            self.txn = None
            self._uncertain = False

    def _finish_reconciliation(self):
        state = self._reconcile
        if (state and state.get('revision') is not None and
            state.get('status_revision') == state['revision'] == state.get('pages_revision')):
            self.txn = None
            self._reconcile = None
            self._confirm_revision = None
            self._uncertain = False
            self.notice = '无保留事务；原提交结果未知。已读取当前状态和整组配置；未重发动作'

    def on_event(self, event):
        if event['cmd'] not in range(0x13, 0x1a):
            return
        if (event['cmd'] == p.CMD_FEEDBACK_CFG_QUERY and event['phase'] == 'nak' and
            event.get('response_payload', b'')[-1:] == b'\x0a' and self.txn and self.caps):
            self._fields.clear(); self._uncertain = False
            self._confirm_revision = None
            self._reconcile = dict(motor=self._txn_motor)
            self.notice = '设备无保留事务；提交结果未知，正在读取当前 CONFIG / 整组配置 / STATUS'
            self.tracker.submit(p.CMD_CONFIG_STATUS, quiet=True)
            self.read_status(self._txn_motor)
            self._emit()
            return
        if event['phase'] in ('timeout', 'nak', 'send_failed', 'cancelled'):
            if event['cmd'] in (p.CMD_FEEDBACK_CFG_BEGIN, p.CMD_FEEDBACK_CFG_FIELD, p.CMD_FEEDBACK_CFG_FINISH):
                self._uncertain = True; self._fields.clear()
                self.notice = '事务结果未知/被拒绝；仅查询，不重发提交'
                if event['phase'] != 'cancelled': self.query()
            elif event['cmd'] == p.CMD_SENSORLESS_START:
                self.notice = '启动结果未知；仅查询状态，不重发 START'
                if self._starting and event['phase'] != 'cancelled': self.read_status(self._starting[0])
            self._emit()

    def poll(self):
        # Faster cadence while anything is active/busy; 0.5 s when idle.
        urgent = self.busy or self.active
        if not self.caps or self.clock() - self._last_poll < (.25 if urgent else .5):
            return
        self._last_poll = self.clock()
        if self._reconcile is not None:
            state = self._reconcile
            if state.get('revision') is None:
                self.tracker.submit(p.CMD_CONFIG_STATUS, quiet=True)
            elif state.get('pages_revision') != state['revision']:
                if self._pages is None: self.read_config(state['motor'], state['revision'])
                else:
                    page = 0 if 0 not in self._pages.pages else 1
                    self._send(p.CMD_FEEDBACK_CFG_READ, (*self._pages.identity, page), quiet=True)
            if state.get('status_revision') != state.get('revision') or state.get('revision') is None:
                self.read_status(state['motor'])
        elif self._confirm_revision is not None:
            if not self.config or self.config['ram_revision'] != self._confirm_revision:
                self.tracker.submit(p.CMD_CONFIG_STATUS, quiet=True)
            if not self._readback_ok:
                if self._pages is None:
                    self.read_config(self._txn_motor, self._confirm_revision)
                else:
                    page = 0 if 0 not in self._pages.pages else 1
                    self._send(p.CMD_FEEDBACK_CFG_READ, (*self._pages.identity, page), quiet=True)
        elif self.txn and self._uncertain: self.query()
        elif not self.txn:
            # Full-rate status for the GUI-selected axis plus any active axis;
            # other axes refresh at one fifth of the rate to keep locks fresh.
            selected = self._read_motor if self._read_motor in (0, 1) else 0
            now = self.clock()
            axes = [axis for axis in range(2) if self.caps['config_mask'] & (1 << axis)]
            for axis in axes:
                active = bool(self.statuses.get(axis, {}).get('flags', 0) & 64)
                if axis == selected or active:
                    self.read_status(axis)
                elif now - self._sweep_read.get(axis, 0.0) >= 2.5:
                    self._sweep_read[axis] = now
                    self.read_status(axis)
