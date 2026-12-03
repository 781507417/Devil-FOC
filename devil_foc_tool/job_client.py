"""Shared job identity/state plus GUI client. Actuations are never retried.

Short requests stay in CommandTracker. A separate 5 Hz query renews only the
exact active job lease, including when its acceptance response was lost.
"""
import secrets
import time
from PyQt5.QtCore import QObject, QTimer, pyqtSignal
import protocol as p

from job_state import JobSession, TERMINAL


class JobClient(QObject):
    changed = pyqtSignal()
    busy_changed = pyqtSignal(bool)
    refresh_parameters = pyqtSignal()

    def __init__(self, tracker, parent=None, clock=time.perf_counter):
        super().__init__(parent)
        self.tracker, self.clock = tracker, clock
        self.caps = self.config = self.session = None
        self.online = False
        self.external_busy = False
        self.config_poll_paused = False
        self.notice = '未连接；新功能需要能力查询'
        self._last_poll = -1e9
        self._last_config_poll = self.clock()
        self.previous_reports = []
        self._last_busy = False
        self._pages_requested = set()
        self._results_pending = []
        self._refresh_once = None
        self._page_attempts = {}
        # Host observation timing is separate from the device's elapsed_ms.
        self.status_received_at = None
        self.stage_received_at = None
        self._status_identity = None
        self._stage_identity = None
        tracker.response.connect(self.on_response)
        tracker.command_event.connect(self.on_command_event)
        self.timer = QTimer(self)
        self.timer.setInterval(200)
        self.timer.timeout.connect(self.poll)
        self.timer.start()

    @property
    def busy(self):
        return bool(self.external_busy or (self.session and self.session.active) or (self.config and self.config['busy']))

    def _emit(self):
        busy = self.busy
        if busy != self._last_busy:
            self._last_busy = busy
            self.busy_changed.emit(busy)
        self.changed.emit()

    def connected(self):
        self.online = True
        self.caps = self.config = None
        self.notice = '正在查询设备能力'
        self.tracker.submit(p.CMD_GET_CAPS, quiet=True)
        self._emit()

    def disconnected(self):
        self.online = False
        self.caps = self.config = None
        if self.session and self.session.active:
            self.session.unknown('连接断开，不能推断任务成功或电机已经停止')
        self._emit()

    def accept_caps(self, caps):
        if self.caps and self.caps['boot'] != caps['boot']:
            self.config = None
        if self.session and self.session.boot != caps['boot']:
            self.config = None
            self._results_pending.clear()
            self._pages_requested.clear()
            self._page_attempts.clear()
            self._refresh_once = None
            if not self.session.active and not self.session.message.startswith('旧启动历史结果'):
                self.session.message = '旧启动历史结果，不代表当前 RAM/Flash：' + self.session.message
        if self.session and self.session.boot != caps['boot'] and self.session.active:
            self.session.unknown('设备已重启，旧任务不能关联当前 RAM/Flash')
            self.config = None
        self.caps = caps
        self._last_config_poll = self.clock()
        self.notice = '契约%d · boot %08X · 能力 0x%X' % (caps['contract'], caps['boot'], caps['feature_bits'])
        self._emit()

    def supports(self, feature, motor=None, mask='config_mask'):
        return bool(self.online and self.caps and self.caps['boot'] and not self.caps['init_reason']
                    and self.caps['feature_bits'] & feature
                    and (motor is None or self.caps[mask] & (1 << motor)))

    def _ready_write(self, feature, motor=None, mask='config_mask'):
        return (self.supports(feature, motor, mask) and self.config is not None
                and self.config['boot'] == self.caps['boot'] and not self.busy)

    def start_tune(self, motor=0, save=False, request_id=None):
        if not self._ready_write(p.CAP_AUTOTUNE, motor, 'tune_mask') or (save and not self.supports(p.CAP_FLASH)):
            return False
        request_id = request_id or secrets.randbelow(0xffffffff) + 1
        payload = p.encode('AUTOTUNE_START', (self.caps['boot'], motor, request_id, 0, int(save), self.config['ram_revision']))
        return self._start(p.CMD_AUTOTUNE_START, payload, request_id, 1)

    def config_action(self, action, request_id=None):
        if action not in ('save', 'load', 'defaults') or not self._ready_write(p.CAP_FLASH):
            return False
        request_id = request_id or secrets.randbelow(0xffffffff) + 1
        command, kind = {'save': (p.CMD_CONFIG_SAVE, 2), 'load': (p.CMD_CONFIG_LOAD, 3), 'defaults': (p.CMD_CONFIG_DEFAULTS, 4)}[action]
        return self._start(command, p.encode(command, (self.caps['boot'], request_id, self.config['ram_revision'])), request_id, kind)

    def _start(self, command, payload, request_id, kind):
        self.session = JobSession(self.caps['boot'], request_id, kind)
        self._pages_requested.clear()
        self._results_pending.clear()
        self._page_attempts.clear()
        self._last_poll = self.clock()
        self._emit()  # Lock writes before the command enters the transport.
        seq = self.tracker.submit(command, payload, label='设备任务')
        if seq is None:
            self.session.unknown('受理未确认；先查询设备任务')
        self._emit()
        return seq is not None

    def apply_algorithms(self, motor, current, speed, position):
        if not self._ready_write(p.CAP_PROFILES, motor):
            return False
        if any(v not in (0, 1, 2) for v in (current, speed, position)):
            return False
        return self.tracker.submit(p.CMD_APPLY_ALGORITHMS,
            p.encode('APPLY_ALGORITHMS', (self.caps['boot'], motor, current, speed, position, self.config['ram_revision'])), label='原子应用三环算法') is not None

    def cancel(self):
        if not self.session or not self.session.active or self.session.cancel_sent or not self.supports(p.CAP_CANCEL):
            return False
        if self.session.boot != self.caps['boot']:
            return False
        self.session.cancel_sent = True
        result = self.tracker.submit(p.CMD_CANCEL_JOB, p.encode('CANCEL_JOB', (self.session.boot, self.session.request_id)), label='取消任务')
        self._emit()
        return result is not None

    def refresh(self):
        if self.online and self.caps:
            if not self.config_poll_paused:
                self.tracker.submit(p.CMD_CONFIG_STATUS, quiet=True)
            self.tracker.submit(p.CMD_GET_JOB, p.encode('GET_JOB', (self.caps['boot'], self.session.request_id if self.session and self.session.boot == self.caps['boot'] else 0)), quiet=True)

    def poll(self):
        if not self.online or not self.caps or self.clock() - self._last_poll < .19:
            return
        self._last_poll = self.clock()
        if self.session and self.session.active and self.session.boot == self.caps['boot']:
            self.tracker.submit(p.CMD_GET_JOB, p.encode('GET_JOB', (self.session.boot, self.session.request_id)), quiet=True)
        elif self._results_pending and self.session and self.session.boot == self.caps['boot']:
            page = self._results_pending[0]
            if self.tracker.submit(p.CMD_GET_JOB_RESULT, p.encode('GET_JOB_RESULT', (self.session.boot, self.session.request_id, page)), quiet=True) is not None:
                self._results_pending.pop(0)
                self._pages_requested.add(page)
                self._page_attempts[page] = self._page_attempts.get(page, 0) + 1
        if not self.config_poll_paused and self.clock() - self._last_config_poll >= 1.0:
            if self.tracker.submit(p.CMD_CONFIG_STATUS, quiet=True) is not None:
                self._last_config_poll = self.clock()

    def on_response(self, event):
        cmd, payload = event['response_cmd'], event['response_payload']
        if cmd == p.RSP_NAK:
            if event['cmd'] == p.CMD_GET_CAPS:
                self.notice = '固件未提供新能力，整定/Flash/组合功能不可用'
            elif payload[1] in (8, 9):
                if self.session and self.session.active:
                    self.session.unknown('配置修订或启动会话已改变')
                self.caps = self.config = None
                self.tracker.submit(p.CMD_GET_CAPS, quiet=True)
            elif event['cmd'] in (p.CMD_AUTOTUNE_START, p.CMD_CONFIG_SAVE, p.CMD_CONFIG_LOAD, p.CMD_CONFIG_DEFAULTS):
                if self.session:
                    self.session.outcome = 'rejected'
                    self.session.message = '任务未受理：' + p.CODE_NAMES.get(payload[1], str(payload[1]))
            elif event['cmd'] == p.CMD_CANCEL_JOB and self.session:
                self.session.message = '取消未执行：' + p.CODE_NAMES.get(payload[1], str(payload[1])) + '；继续查询当前任务'
            elif event['cmd'] == p.CMD_GET_JOB and payload[1] == 10 and self.session:
                self.session.outcome = 'unknown_no_retained_job'
                self.session.message = '结果未知：设备未保留此任务；正在重新读取配置，未重发动作'
                self.tracker.submit(p.CMD_CONFIG_STATUS, quiet=True)
            self._emit()
            return
        if cmd < 0x88:
            if cmd == p.RSP_ACK and self.caps and (event['cmd'] == p.CMD_PARAM_SET or
                    (event['cmd'] == p.CMD_MOTOR_ACTION and event['payload'][1] in (p.ACTION_ALIGN, p.ACTION_IDENTIFY))):
                self.config = None
                if not (event['cmd'] == p.CMD_PARAM_SET and
                        int.from_bytes(event['payload'][1:3], 'little') == p.MOTOR_PARAM_CURRENT_IMPEDANCE_KI):
                    self.tracker.submit(p.CMD_CONFIG_STATUS, quiet=True)
                self._emit()
            return
        if cmd not in (p.RSP_CAPS, p.RSP_JOB, p.RSP_JOB_RESULT, p.RSP_CONFIG):
            return
        values = p.decode(cmd, payload)
        if cmd == p.RSP_CAPS:
            self.accept_caps(values)
            self.tracker.submit(p.CMD_CONFIG_STATUS, quiet=True)
        elif cmd == p.RSP_CONFIG:
            if not self.caps or values['boot'] != self.caps['boot']:
                return
            self.config = values
            self._last_config_poll = self.clock()
            # A current boot's idle status permits new work after an old boot's
            # unresolvable outcome, while the old report stays explicitly unknown.
            if self.session and self.session.boot != values['boot'] and not values['busy']:
                self.session.outcome = 'unknown_previous_boot'
            if values['busy'] and (not self.session or self.session.boot != values['boot'] or not self.session.active):
                self.tracker.submit(p.CMD_GET_JOB, p.encode('GET_JOB', (values['boot'], 0)), quiet=True)
            self._emit()
        elif cmd == p.RSP_JOB:
            if not self.caps or values['boot'] != self.caps['boot']:
                return
            if self.session is None or self.session.boot != values['boot'] or not self.session.active and self.session.request_id != values['request_id']:
                if not values['request_id']:
                    return
                if self.session and self.session.boot != values['boot']:
                    self.previous_reports.append(self.session.report())
                    self.previous_reports = self.previous_reports[-8:]
                self.session = JobSession(values['boot'], values['request_id'], values['kind'])
            if self.session.accept(values):
                identity = (values['boot'], values['request_id'])
                stage_identity = identity + (values['state'], values['stage'], values['candidate_index'])
                self.status_received_at = self.clock()
                if stage_identity != self._stage_identity:
                    self.stage_received_at = self.status_received_at
                self._status_identity, self._stage_identity = identity, stage_identity
                if self.config:
                    self.config['ram_revision'] = values['ram_revision']
                    self.config['busy'] = int(values['state'] in (1, 2))
                if values['state'] in TERMINAL:
                    key = (values['boot'], values['request_id'])
                    if key != self._refresh_once:
                        self._refresh_once = key
                        self.tracker.submit(p.CMD_CONFIG_STATUS, quiet=True)
                        if values['kind'] == 1:
                            self._results_pending = [0]
                        if values['kind'] in (3, 4) and values['result_flags'] & 1:
                            self.refresh_parameters.emit()
                self._emit()
        elif cmd == p.RSP_JOB_RESULT and self.caps and self.session and values['boot'] == self.caps['boot'] == self.session.boot and values['request_id'] == self.session.request_id:
            self.session.pages[values['page']] = values
            if values['page'] == 0:
                self._results_pending = list(range(1, values['candidate_count'] + 1))
            self._emit()

    def on_command_event(self, event):
        if event['phase'] == 'timeout' and event['cmd'] == p.CMD_GET_JOB_RESULT and self.caps and self.session and self.session.boot == self.caps['boot']:
            request = event['payload']
            if (len(request) == 9 and int.from_bytes(request[:4], 'little') == self.session.boot
                    and int.from_bytes(request[4:8], 'little') == self.session.request_id
                    and request[8] not in self.session.pages and self._page_attempts.get(request[8], 0) < 3):
                self._results_pending.insert(0, request[8])
        if event['phase'] in ('timeout', 'send_failed', 'cancelled') and event['cmd'] == p.CMD_GET_CAPS:
            self.notice = '能力查询未确认，新功能保持禁用'
            self._emit()
        if event['phase'] == 'timeout' and event['cmd'] in (p.CMD_AUTOTUNE_START, p.CMD_CONFIG_SAVE, p.CMD_CONFIG_LOAD, p.CMD_CONFIG_DEFAULTS):
            if self.session and self.session.active:
                self.session.message = '受理响应丢失，正在查询同一任务；动作不会重发'
                self._emit()

    def observation(self):
        """Never extrapolate device progress/time from host wall-clock time."""
        current = self.session and (self.session.boot, self.session.request_id)
        if current != self._status_identity or self.status_received_at is None:
            return dict(reply_age_s=None, stage_observed_s=None)
        return dict(reply_age_s=max(0., self.clock()-self.status_received_at),
                    stage_observed_s=max(0., self.clock()-self.stage_received_at))
