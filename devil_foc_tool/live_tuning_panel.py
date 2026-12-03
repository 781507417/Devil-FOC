"""Compact waveform-adjacent controls with explicit commands and gain drafts.

The host supplies session, status and exclusivity context. This widget never
opens a device, starts polling or sends commands as a result of editing.
"""
import math
import struct
import time

from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (QFrame, QVBoxLayout, QHBoxLayout, QGridLayout,
    QLabel, QPushButton, QComboBox, QDoubleSpinBox, QLineEdit, QScrollArea,
    QWidget, QSizePolicy)

import protocol
import theme
from control_tab import MotorPanel
from current_haptics_panel import CurrentHapticsPanel
from target_confirmation import TargetConfirmation


# Each tuple is algorithm, Kp, Ki, Kd, b0, wc, wo, k_switch, phi.
LOOPS = (
    ('电流环', (0x0116, 0x0101, 0x0102, 0x0113, 0x0119, 0x011C, 0x011F, 0x0122, 0x0125)),
    ('速度环', (0x0117, 0x0103, 0x0104, 0x0114, 0x011A, 0x011D, 0x0120, 0x0123, 0x0126)),
    ('位置环', (0x0118, 0x0111, 0x0112, 0x0115, 0x011B, 0x011E, 0x0121, 0x0124, 0x0127)),
)
GAIN_FIELDS = {0: (1, 2, 3), 1: (4, 5, 6), 2: (1, 7, 8)}
FRESH_SECONDS = 1.5
HAPTIC_MODES = {100: 'hold', 101: 'damping', 102: 'position'}


def _label(text='', name=None):
    widget = QLabel(text)
    if name:
        widget.setObjectName(name)
    return widget


class LiveTuningPanel(QFrame):
    action_requested = pyqtSignal(int, int)
    target_requested = pyqtSignal(int, int, float)
    limits_requested = pyqtSignal(int)
    waveform_requested = pyqtSignal(int, int)
    motor_changed = pyqtSignal(int)
    # Reserved for a versioned runtime-gain client; PARAM_SET remains stopped-only.
    runtime_gains_requested = pyqtSignal(int, int, int, object)

    def __init__(self, motor_count=2, parent=None):
        super().__init__(parent)
        self._motor_count = max(1, int(motor_count))
        self._ready = self._link_open = self._locked = False
        self._runtime_supported = False
        self.runtime = None
        self._runtime_pending = None
        self._runtime_seen = {}
        self._runtime_read = None
        self._legacy_read = None
        self._states = {}
        self._axis_context = {}
        self._confirmed = {}
        self._drafts = {}
        self._tokens = {}
        self._submitted = {}
        self._target_drafts = {}
        self._target_modes = {}
        self._requests = {}
        self._target_proofs = {}
        self._session = self._edit_revision = 0
        self._visible_pids = []
        self._rendering = False
        self.transactions = None
        self.setMinimumWidth(320)

        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        self.scroll = QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.scroll.setFrameShape(QFrame.NoFrame)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        content = QWidget()
        self.scroll.setWidget(content)
        outer.addWidget(self.scroll)
        layout = QVBoxLayout(content)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(10)

        head = QHBoxLayout()
        head.addWidget(_label('控制与调参', 'CardTitle'))
        head.addStretch(1)
        self.motor_combo = QComboBox()
        for motor in range(self._motor_count):
            self.motor_combo.addItem('M%d' % motor, motor)
        head.addWidget(self.motor_combo)
        layout.addLayout(head)
        self.state_label = _label('未连接', 'Badge')
        layout.addWidget(self.state_label)
        self.feedback_label = _label('设备模式：—\nIq — A   速度 — rad/s\n力矩估算 — Nm', 'SmallValue')
        self.feedback_label.setWordWrap(True)
        layout.addWidget(self.feedback_label)

        target_card = QFrame()
        target_card.setObjectName('Card')
        target = QVBoxLayout(target_card)
        target.setContentsMargins(10, 10, 10, 10)
        target.setSpacing(7)
        target.addWidget(_label('运行目标', 'CardTitle'))
        self.mode_combo = QComboBox()
        for mode, name, lo, hi, step, decimals in MotorPanel.MODE_ITEMS:
            self.mode_combo.addItem('位置（串级）' if mode == 3 else name, mode)
        for mode, name in ((100, '当前位置保持（调阻力）'), (101, '阻尼旋钮（无回弹）'),
                           (102, '位置（柔顺电流）')):
            self.mode_combo.addItem(name, mode)
        target.addWidget(self.mode_combo)
        self.haptics = CurrentHapticsPanel()
        self.haptics.changed.connect(self._refresh)
        target.addWidget(self.haptics)
        row = QHBoxLayout()
        self.value_spin = QDoubleSpinBox()
        self.value_spin.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.btn_send = QPushButton('应用目标')
        self.btn_send.setObjectName('Primary')
        row.addWidget(self.value_spin, 1)
        row.addWidget(self.btn_send)
        target.addLayout(row)
        row = QHBoxLayout()
        self.btn_limits = QPushButton('读取限幅 / Kt')
        self.btn_waveform = QPushButton('查看对应波形')
        row.addWidget(self.btn_limits)
        row.addWidget(self.btn_waveform)
        target.addLayout(row)
        row = QHBoxLayout()
        self.btn_start = QPushButton('启动')
        self.btn_start.setObjectName('Primary')
        self.btn_stop = QPushButton('停止')
        self.btn_stop.setObjectName('Danger')
        row.addWidget(self.btn_start)
        row.addWidget(self.btn_stop)
        target.addLayout(row)
        self.target_hint = _label('', 'Caption')
        self.target_hint.setWordWrap(True)
        target.addWidget(self.target_hint)
        self.request_label = _label('尚未下发目标；编辑不会自动发送。', 'Caption')
        self.request_label.setWordWrap(True)
        target.addWidget(self.request_label)
        layout.addWidget(target_card)

        gain_card = QFrame()
        gain_card.setObjectName('Card')
        gains = QVBoxLayout(gain_card)
        gains.setContentsMargins(10, 10, 10, 10)
        gains.setSpacing(7)
        gains.addWidget(_label('环路增益', 'CardTitle'))
        row = QHBoxLayout()
        self.loop_combo = QComboBox()
        for name, _pids in LOOPS:
            self.loop_combo.addItem(name)
        self.algorithm_label = _label('未读取', 'SmallValue')
        row.addWidget(self.loop_combo, 1)
        row.addWidget(_label('设备算法', 'Caption'))
        row.addWidget(self.algorithm_label)
        gains.addLayout(row)
        grid = QGridLayout()
        grid.setHorizontalSpacing(6)
        for col, text in enumerate(('参数', '设备回读', '待应用')):
            grid.addWidget(_label(text, 'Caption'), 0, col)
        self.gain_labels, self.gain_actual, self.gain_edits = [], [], []
        for index in range(3):
            name, actual, edit = _label('—'), _label('—', 'SmallValue'), QLineEdit()
            edit.setMinimumWidth(75)
            edit.setMaximumWidth(130)
            edit.setPlaceholderText('先读取')
            grid.addWidget(name, index + 1, 0)
            grid.addWidget(actual, index + 1, 1)
            grid.addWidget(edit, index + 1, 2)
            edit.textChanged.connect(lambda text, row=index: self._edit_gain(row, text))
            self.gain_labels.append(name)
            self.gain_actual.append(actual)
            self.gain_edits.append(edit)
        grid.setColumnStretch(2, 1)
        gains.addLayout(grid)
        row = QHBoxLayout()
        self.btn_read_gains = QPushButton('读取环路')
        self.btn_apply_gains = QPushButton('应用修改')
        self.btn_apply_gains.setObjectName('Primary')
        row.addWidget(self.btn_read_gains)
        row.addWidget(self.btn_apply_gains)
        gains.addLayout(row)
        self.gain_hint = _label('', 'Caption')
        self.gain_hint.setWordWrap(True)
        gains.addWidget(self.gain_hint)
        self.transaction_status = _label('增益写入 RAM；设备应用 + 回读一致后确认。', 'Caption')
        self.transaction_status.setWordWrap(True)
        gains.addWidget(self.transaction_status)
        layout.addWidget(gain_card)
        footer = _label('编辑与切换轴不会下发。保持 / 阻尼以电流为单位；恒力矩需已确认 Kt。', 'Caption')
        footer.setWordWrap(True)
        layout.addWidget(footer)
        layout.addStretch(1)

        self.motor_combo.currentIndexChanged.connect(self._motor_changed)
        self.mode_combo.currentIndexChanged.connect(self._mode_changed)
        self.value_spin.valueChanged.connect(self._edit_target)
        self.loop_combo.currentIndexChanged.connect(self._render_gains)
        self.btn_send.clicked.connect(self._send_target)
        self.btn_limits.clicked.connect(self._request_limits)
        self.btn_waveform.clicked.connect(lambda: self.waveform_requested.emit(
            self.current_motor(), self.mode_combo.currentData()))
        self.btn_start.clicked.connect(self._start)
        self.btn_stop.clicked.connect(self._stop)
        self.btn_read_gains.clicked.connect(self.read_gains)
        self.btn_apply_gains.clicked.connect(self.apply_gains)
        self._mode_changed()
        self._render_gains()
        self._refresh()

    def current_motor(self):
        return self.motor_combo.currentData() or 0

    def set_motor(self, motor):
        index = self.motor_combo.findData(motor)
        if index >= 0:
            self.motor_combo.setCurrentIndex(index)

    def _motor_changed(self, *_):
        motor = self.current_motor()
        self.mode_combo.blockSignals(True)
        self.mode_combo.setCurrentIndex(self.mode_combo.findData(self._target_modes.get(motor, 0)))
        self.mode_combo.blockSignals(False)
        self._mode_changed()
        self._render_gains()
        self._refresh()
        self.motor_changed.emit(motor)

    def apply_motor_count(self, count):
        self._motor_count = max(1, int(count))
        motor = min(self.current_motor(), self._motor_count - 1)
        self.motor_combo.blockSignals(True)
        self.motor_combo.clear()
        for axis in range(self._motor_count):
            self.motor_combo.addItem('M%d' % axis, axis)
        self.motor_combo.setCurrentIndex(motor)
        self.motor_combo.blockSignals(False)
        self._motor_changed()

    def set_operational(self, ready, link_open=None):
        self._ready = bool(ready)
        self._link_open = bool(ready if link_open is None else link_open)
        if not ready:
            self._session += 1
            self._states.clear()
            self._confirmed.clear()
            self._tokens.clear()
            self._submitted.clear()
            self._runtime_pending = None
            self._runtime_seen.clear()
            self._runtime_read = self._legacy_read = None
            self._axis_context.clear()
            self._requests.clear()
            self._target_proofs.clear()
            self.haptics.reset_session()
            self.transaction_status.setText('连接未就绪；保留草稿，设备值需重新读取。')
        self._mode_changed()
        self._render_gains()
        self._refresh()

    def set_context(self, *, states=None, locked=None, target_allowed=None,
                    source=None, sensorless_active=None, runtime_supported=None):
        if states is not None:
            self._states = {motor: dict(value) for motor, value in states.items()}
        if locked is not None:
            self._locked = bool(locked)
        if runtime_supported is not None:
            self._runtime_supported = bool(runtime_supported)
        motor = self.current_motor()
        context = self._axis_context.setdefault(motor, dict(allowed=True, source=0, active=False))
        for key, value in (('allowed', target_allowed), ('source', source), ('active', sensorless_active)):
            if value is not None:
                context[key] = value
        self._runtime_changed()
        self._refresh()

    def set_target_context(self, allowed, source=0, active=False, motor=None):
        motor = self.current_motor() if motor is None else motor
        self._axis_context[motor] = dict(allowed=allowed, source=source, active=active)
        self._refresh()

    def update_status(self, state):
        value = dict(state)
        value.setdefault('_received_at', time.perf_counter())
        self._states[value['motor']] = value
        self._refresh()

    def invalidate_status(self, motor):
        self._states.pop(motor, None)
        self._refresh()

    def mark_stale(self, now=None):
        now = time.perf_counter() if now is None else now
        for state in self._states.values():
            if now - state.get('_received_at', 0.) > FRESH_SECONDS:
                state['_valid'] = False
        self._refresh()

    def _fresh_state(self, motor):
        state = self._states.get(motor)
        if state and state.get('_valid', True) and time.perf_counter() - state.get('_received_at', 0.) <= FRESH_SECONDS:
            return state
        return None

    def _mode_changed(self, *_):
        motor, mode = self.current_motor(), self.mode_combo.currentData()
        self._target_modes[motor] = mode
        self.haptics.set_motor(motor)
        self.haptics.setVisible(mode in HAPTIC_MODES)
        self.value_spin.setVisible(mode not in HAPTIC_MODES)
        self.btn_limits.setVisible(mode not in HAPTIC_MODES)
        if mode in HAPTIC_MODES:
            self.haptics.set_mode(HAPTIC_MODES[mode])
            self._refresh()
            return
        _, _, lo, hi, step, decimals = MotorPanel.MODE_ITEMS[mode]
        lo, hi = self._target_limits(mode, lo, hi)
        if round(hi, decimals) > hi and not math.isclose(round(hi, decimals), hi, rel_tol=2e-7, abs_tol=1e-9):
            hi = math.floor(hi * 10 ** decimals) / 10 ** decimals
            lo = -hi
        self.value_spin.blockSignals(True)
        self.value_spin.setDecimals(decimals)
        self.value_spin.setRange(lo, hi)
        self.value_spin.setSingleStep(step)
        self.value_spin.setValue(self._target_drafts.get((motor, mode), 0.))
        self.value_spin.blockSignals(False)
        self._refresh()

    def _target_limits(self, mode, lo, hi):
        motor = self.current_motor()
        current = self._confirmed.get((motor, 0x0105))
        speed = self._confirmed.get((motor, 0x0107))
        kt = self._confirmed.get((motor, 0x0108))
        cap = current if mode == 0 else (current * kt if mode == 1 and current and kt else speed if mode == 2 else None)
        if cap is not None and cap > 0:
            return -cap, cap
        return (-1000000., 1000000.) if mode == 3 else (lo, hi)

    def _edit_target(self, value):
        self._target_drafts[self.current_motor(), self.mode_combo.currentData()] = value
        self._refresh()

    def target_error(self):
        motor, mode = self.current_motor(), self.mode_combo.currentData()
        state = self._fresh_state(motor)
        context = self._axis_context.get(motor, dict(allowed=True, source=0, active=False))
        if not self._ready:
            return '连接未就绪'
        if not state:
            return '状态未确认或过期'
        if self.runtime is not None and self.runtime.busy:
            return '正在确认增益更新；可查询或停止'
        active_sensorless_target = (context['source'] == 2 and context['active']
                                    and context['allowed'])
        if not context['allowed'] or (self._locked and not active_sensorless_target):
            return '设备任务占用，目标已锁定'
        if state['faults'] or state['state'] not in (0, 3):
            return '仅在无故障的停止或运行状态应用目标'
        if context['source'] == 2:
            if mode not in (0, 2):
                return '纯无感仅支持电流 / 速度'
            if context['active'] and mode != state['mode']:
                return '纯无感运行中只能更新当前模式'
        if mode in HAPTIC_MODES:
            return self.haptics.error()
        if mode == 1 and (self._confirmed.get((motor, 0x0105), 0.) <= 0 or
                          self._confirmed.get((motor, 0x0108), 0.) <= 0):
            return '力矩目标需要先读取有效电流限幅与 Kt'
        return None

    def _start_error(self):
        state = self._fresh_state(self.current_motor())
        context = self._axis_context.get(self.current_motor(), {})
        if (not self._ready or self._locked or (self.transactions and self.transactions.busy)
                or (self.runtime is not None and self.runtime.busy)):
            return '连接或任务未就绪'
        if not state or state['state'] != 0 or state['faults']:
            return '启动需要新鲜、无故障的停止状态'
        if context.get('source') == 2:
            return '纯无感请从无感页启动'
        if not state['calibrated'] or not state['aligned']:
            return '先在控制页完成零偏校准和对齐'
        mode = self.mode_combo.currentData()
        if mode in HAPTIC_MODES:
            return self.haptics.start_error()
        return self._target_proofs.setdefault(self.current_motor(), TargetConfirmation()).error(
            mode, self.value_spin.value(), state)

    def _send_target(self):
        if self.target_error() is None:
            if self.mode_combo.currentData() in HAPTIC_MODES:
                self.haptics.apply()
            else:
                self.target_requested.emit(self.current_motor(), self.mode_combo.currentData(), self.value_spin.value())

    def _request_limits(self):
        if self._ready:
            self.limits_requested.emit(self.current_motor())

    def _start(self):
        if self._start_error() is None:
            self.action_requested.emit(self.current_motor(), protocol.ACTION_START)

    def _stop(self):
        if self._link_open:
            self.invalidate_target_confirmation(self.current_motor())
            self.action_requested.emit(self.current_motor(), protocol.ACTION_STOP)

    def invalidate_target_confirmation(self, motor, preserve_haptic_pending=False):
        self._target_proofs.pop(motor, None)
        self.haptics.invalidate_confirmation(motor, preserve_pending=preserve_haptic_pending)
        self._refresh()

    def bind_current_haptics(self, client):
        self.haptics.bind(client)

    def note_target(self, motor, mode, value, phase):
        self._target_proofs.setdefault(motor, TargetConfirmation()).note(mode, value, phase, self._states.get(motor))
        phases = {'queued': '已排队，等待受理', 'sent': '已发送，等待受理',
                  'ack': '设备已受理，实际模式见反馈', 'nak': '设备拒绝',
                  'timeout': '结果未知，未重发', 'cancelled': '已取消 / 结果可能未知',
                  'send_failed': '发送未确认'}
        self._requests[motor] = '%s %.6g %s · %s' % (protocol.MODE_NAMES.get(mode, '?'),
            value, ('A', 'Nm', 'rad/s', 'rad')[mode], phases.get(phase, phase))
        self._refresh()

    def show_command_message(self, motor, text):
        if motor is not None:
            self._requests[motor] = text
            self._refresh()

    def bind_transactions(self, transactions):
        if self.transactions is not None:
            raise ValueError('LiveTuningPanel already has a parameter transaction owner')
        self.transactions = transactions
        transactions.value_received.connect(self.on_parameter)
        transactions.write_confirmed.connect(self._write_confirmed)
        transactions.failed.connect(self._transaction_failed)
        transactions.busy_changed.connect(self._transaction_busy_changed)
        self._refresh()

    def _transaction_busy_changed(self, busy):
        if not busy and self._legacy_read and not self._legacy_read['remaining']:
            self.transaction_status.setText('M%d %s 回读完成；未应用草稿保留。' %
                (self._legacy_read['motor'], LOOPS[self._legacy_read['loop']][0]))
            self._legacy_read = None
        self._refresh()

    def bind_runtime(self, client):
        """Bind one RuntimeGainsClient; its context belongs to MainWindow."""
        if self.runtime is not None:
            raise ValueError('LiveTuningPanel already has a runtime gain client')
        self.runtime = client
        client.changed.connect(self._runtime_changed)
        client.busy_changed.connect(self._refresh)
        client.applied.connect(self._runtime_applied)
        self._runtime_changed()

    def _runtime_enabled(self):
        return (self._runtime_supported and self.runtime is not None
                and self.runtime.supports(self.current_motor()))

    def _accept_runtime_status(self, status):
        motor, loop, algorithm = status['motor'], status['loop'], status['current_algo']
        values = status['current_values']
        if (not 0 <= loop < len(LOOPS) or algorithm not in GAIN_FIELDS or len(values) != 3
                or not all(math.isfinite(value) for value in values)):
            return
        pids = LOOPS[loop][1]
        self._confirmed[motor, pids[0]] = float(algorithm)
        for index, value in zip(GAIN_FIELDS[algorithm], values):
            self._confirmed[motor, pids[index]] = value

    def _runtime_changed(self):
        if self.runtime is None:
            return
        if self._ready and self._runtime_supported:
            for key, status in self.runtime.statuses.items():
                if self._runtime_seen.get(key) != status:
                    self._accept_runtime_status(status)
                    self._runtime_seen[key] = dict(status)
            if self._runtime_pending and not self.runtime.busy:
                self._runtime_pending = None
                self.transaction_status.setText((self.runtime.notice or '未收到匹配的应用确认') + '；草稿保留。')
            if self._runtime_read:
                motor, loop, previous_time = self._runtime_read
                if self.runtime.status_times.get((motor, loop)) != previous_time:
                    self.transaction_status.setText('M%d %s 回读完成；未应用草稿保留。' %
                        (motor, LOOPS[loop][0]))
                    self._runtime_read = None
            self._render_gains()
        self._refresh()

    def _runtime_applied(self, receipt):
        snapshot = self._runtime_pending
        if not snapshot or snapshot['session'] != self._session:
            return
        identity = tuple(receipt.get(key) for key in ('boot', 'generation', 'request_id'))
        if (identity != snapshot.get('identity') or receipt.get('motor') != snapshot['motor']
                or receipt.get('loop') != snapshot['loop'] or receipt.get('current_algo') != snapshot['algorithm']):
            return
        try:
            matches = struct.pack('<3f', *receipt['current_values']) == snapshot['wire_values']
        except (KeyError, TypeError, ValueError, struct.error):
            return
        if not matches:
            return
        for key, token in snapshot['tokens'].items():
            if self._tokens.get(key) == token:
                self._drafts.pop(key, None)
                self._tokens.pop(key, None)
        self._runtime_pending = None
        self._runtime_read = None
        self._accept_runtime_status(receipt)
        self.transaction_status.setText('M%d %s 已应用 + 回读确认。' %
            (snapshot['motor'], LOOPS[snapshot['loop']][0]))
        self._render_gains()

    def on_parameter(self, motor, pid, value):
        if not self._ready or pid not in protocol.PARAMS or not math.isfinite(value):
            return
        self._confirmed[motor, pid] = value
        if self._legacy_read and self._legacy_read['motor'] == motor:
            self._legacy_read['remaining'].discard(pid)
        if motor == self.current_motor():
            if pid in (0x0105, 0x0107, 0x0108):
                self._mode_changed()
            self._render_gains()
        self._refresh()

    def _algorithm(self):
        pid = LOOPS[self.loop_combo.currentIndex()][1][0]
        value = self._confirmed.get((self.current_motor(), pid))
        return int(value) if value in GAIN_FIELDS else None

    def _render_gains(self, *_):
        motor, algorithm = self.current_motor(), self._algorithm()
        pids = LOOPS[self.loop_combo.currentIndex()][1]
        self.algorithm_label.setText(protocol.ALGO_NAMES[algorithm] if algorithm is not None else '未读取')
        self._visible_pids = [pids[index] for index in GAIN_FIELDS[algorithm]] if algorithm is not None else []
        self._rendering = True
        for index, edit in enumerate(self.gain_edits):
            pid = self._visible_pids[index] if index < len(self._visible_pids) else None
            spec = protocol.PARAMS[pid] if pid is not None else None
            value = self._confirmed.get((motor, pid))
            self.gain_labels[index].setText(spec['name'].split(' ', 1)[-1] if spec else '—')
            self.gain_actual[index].setText(protocol.param_display(pid, value) if value is not None else '—')
            text = self._drafts.get((motor, pid), protocol.param_display(pid, value) if value is not None else '')
            edit.setText(text)
            edit.setEnabled(pid is not None)
            if spec:
                edit.setToolTip('%s；范围 %.6g ~ %.6g %s' % (spec['desc'], spec['lo'], spec['hi'], spec['unit']))
            else:
                edit.setToolTip('先读取设备实际算法与增益')
            edit.setStyleSheet('QLineEdit { background: %s; }' %
                              (theme.WARN_BG if (motor, pid) in self._drafts else theme.CARD))
        self._rendering = False
        self._refresh()

    def _edit_gain(self, row, text):
        if self._rendering or row >= len(self._visible_pids):
            return
        key = self.current_motor(), self._visible_pids[row]
        self._edit_revision += 1
        self._drafts[key] = text
        self._tokens[key] = (id(self), self._session, self._edit_revision, key)
        self.gain_edits[row].setStyleSheet('QLineEdit { background: %s; }' % theme.WARN_BG)
        self._refresh()

    def _gain_error(self):
        if not self._ready:
            return '连接未就绪；设备值需读取确认'
        if self._locked:
            return '设备任务占用，增益写入已锁定'
        if self.transactions is None or self.transactions.busy:
            return '等待当前参数事务结束'
        if self.runtime is not None and self.runtime.busy:
            return '增益结果正在确认；可读取核对或停止'
        if self._runtime_enabled():
            motor, loop = self.current_motor(), self.loop_combo.currentIndex()
            state = self._fresh_state(motor)
            if state is None:
                return '状态未确认或过期，不能应用增益'
            if state['faults'] or state['state'] not in (0, 3):
                return '仅在无故障的停止或运行状态应用增益'
            if state['state'] == 3 and self._axis_context.get(motor, {}).get('source') == 2:
                return '纯无感运行中不支持增益更新；停止后可配置'
            if state['state'] == 3 and not (loop == 0 or
                    (loop == 1 and state['mode'] in (2, 3)) or (loop == 2 and state['mode'] == 3)):
                return '所选环路未参与当前模式；停止后可配置'
            status = self.runtime.statuses.get((motor, loop))
            if status is None or status['current_algo'] != self._algorithm():
                return '先读取所选环路的设备算法与增益'
            return self.runtime.error(motor, loop, self._algorithm(), tuple(status['current_values']))
        for motor in range(self._motor_count):
            state = self._fresh_state(motor)
            if state is None:
                return 'M%d 状态未确认或过期，不能写入增益' % motor
            if state['state'] != 0 or state['faults']:
                return '当前固件写增益需要全部轴停止且无故障'
        if self._algorithm() is None:
            return '先读取设备实际算法'
        return None

    def read_gains(self):
        if self._ready and self._runtime_enabled():
            key = self.current_motor(), self.loop_combo.currentIndex()
            self._runtime_read = (*key, self.runtime.status_times.get(key))
            if self.runtime.read(self.current_motor(), self.loop_combo.currentIndex()):
                self.transaction_status.setText('正在读取所选环路；保留未应用草稿。')
            else:
                self._runtime_read = None
                self.transaction_status.setText(self.runtime.notice or '暂不能读取环路')
            return
        if not self._ready or self.transactions is None or self.transactions.busy:
            return
        self.transaction_status.setText('正在读取所选环路；保留未应用草稿。')
        self._legacy_read = dict(motor=self.current_motor(), loop=self.loop_combo.currentIndex(),
                                 remaining=set(LOOPS[self.loop_combo.currentIndex()][1]))
        for pid in LOOPS[self.loop_combo.currentIndex()][1]:
            if not self.transactions.read(self.current_motor(), pid) or not self.transactions.busy:
                break

    def apply_gains(self):
        error = self._gain_error()
        if error:
            self.transaction_status.setText(error)
            return
        if self._runtime_enabled():
            self._apply_runtime_gains()
            return
        motor, values = self.current_motor(), []
        for pid in self._visible_pids:
            key = motor, pid
            if key not in self._drafts:
                continue
            try:
                value = protocol.param_parse_input(pid, self._drafts[key])
            except (ValueError, OverflowError) as exc:
                self.transaction_status.setText('%s：%s；本批次未发送。' % (protocol.PARAMS[pid]['name'], exc))
                return
            # A preserved draft gains a new session token only on an explicit apply.
            self._edit_revision += 1
            token = (id(self), self._session, self._edit_revision, key)
            values.append((pid, value, token))
        if not values:
            return
        self.transaction_status.setText('逐项写入 RAM，等待 ACK + 回读；失败保留草稿。')
        for pid, value, token in values:
            key = motor, pid
            self._tokens[key] = token
            self._submitted[key] = token
            if not self.transactions.write(motor, pid, value, token) or not self.transactions.busy:
                break
        self._refresh()

    def _apply_runtime_gains(self):
        motor, loop, algorithm = self.current_motor(), self.loop_combo.currentIndex(), self._algorithm()
        values, tokens = [], {}
        status = self.runtime.statuses[motor, loop]
        for index, pid in enumerate(self._visible_pids):
            key = motor, pid
            if key in self._drafts:
                try:
                    value = protocol.param_parse_input(pid, self._drafts[key])
                except (ValueError, OverflowError) as exc:
                    self.transaction_status.setText('%s：%s；未发送。' % (protocol.PARAMS[pid]['name'], exc))
                    return
                self._edit_revision += 1
                token = (id(self), self._session, self._edit_revision, key)
                self._tokens[key] = token
                tokens[key] = token
            else:
                value = status['current_values'][index]
            values.append(value)
        if not tokens:
            return
        error = self.runtime.error(motor, loop, algorithm, tuple(values))
        if error:
            self.transaction_status.setText(error)
            return
        snapshot = dict(session=self._session, motor=motor, loop=loop, algorithm=algorithm,
                        tokens=tokens, wire_values=struct.pack('<3f', *values), identity=None)
        self._runtime_pending = snapshot
        if self.runtime.apply(motor, loop, algorithm, tuple(values)):
            pending = self.runtime.pending
            if pending:
                snapshot['identity'] = tuple(pending[key] for key in ('boot', 'generation', 'request_id'))
            self.transaction_status.setText('完整增益已提交；等待设备应用与回读一致确认。')
        else:
            self._runtime_pending = None
            self.transaction_status.setText(self.runtime.notice or '增益未发送；草稿保留。')
        self._refresh()

    def _write_confirmed(self, motor, pid, value, token):
        key = motor, pid
        if self._submitted.get(key) != token:
            return
        del self._submitted[key]
        if self._tokens.get(key) == token:
            self._drafts.pop(key, None)
            self._tokens.pop(key, None)
        self.transaction_status.setText('M%d %s 已 ACK + 回读确认。' % (motor, protocol.PARAMS[pid]['name']))
        # value_received immediately follows; it updates actual values and widgets.

    def _transaction_failed(self, motor, pid, reason):
        key = motor, pid
        if (self._legacy_read and motor == self._legacy_read['motor']
                and pid in self._legacy_read['remaining']):
            self._legacy_read = None
        if key in self._submitted or motor == self.current_motor():
            self._submitted.pop(key, None)
            self.transaction_status.setText('M%d 0x%04X：%s；草稿保留。' % (motor, pid, reason))
        self._refresh()

    def _refresh(self, *_):
        if not hasattr(self, 'gain_hint'):
            return
        motor, state = self.current_motor(), self._fresh_state(self.current_motor())
        if state and self._ready:
            name = protocol.STATE_NAMES.get(state['state'], '?')
            self.state_label.setText('M%d · %s · %s' % (motor, name, protocol.fault_text(state['faults'])))
            kind = 'fault' if state['faults'] else 'run' if state['state'] == 3 else 'stop'
            snapshot = self.haptics.client.snapshots.get(motor) if self.haptics.client else None
            current_target = ('%.3f A' % snapshot['q_target_a'] if snapshot and snapshot['mode'] == 5
                and self.haptics.client.clock() - self.haptics.client.snapshot_times.get(motor, 0) <= FRESH_SECONDS else '— A')
            detail = ('电流目标 %s · 位置 %.3f rad' % (current_target, state['angle_mech'])
                if state['mode'] == 5 else ('力矩估算 %.4f Nm' % state['torque']
                if self._confirmed.get((motor, 0x0108), 0) > 0 else 'Kt 未知 · 位置 %.3f rad' % state['angle_mech']))
            self.feedback_label.setText('设备模式：%s\n实际 Iq %.3f A · 速度 %.2f rad/s\n%s' %
                (protocol.MODE_NAMES.get(state['mode'], '?'), state['iq_a'], state['speed'], detail))
        else:
            self.state_label.setText('M%d · %s' % (motor, '状态未确认 / 过期' if self._ready else '未连接'))
            kind = 'warn' if self._ready else 'stop'
            self.feedback_label.setText('设备模式：—\n实际 Iq — A · 速度 — rad/s\n位置 — rad')
        self.state_label.setStyleSheet(theme.badge_qss(kind))
        self.request_label.setText(self._requests.get(motor, '尚未下发目标；编辑不会自动发送。'))
        error = self.target_error()
        self.btn_send.setEnabled(error is None)
        self.btn_send.setText('运行中应用' if state and state['state'] == 3 else '应用目标')
        hint = error or ('位置按单圈最短角差控制。' if self.mode_combo.currentData() == 3 else '点击应用仅下发一次目标；启动需单独点击。')
        self.target_hint.setText(hint)
        start_error = self._start_error()
        self.btn_start.setEnabled(start_error is None)
        self.btn_start.setToolTip(start_error or '使用设备已受理的目标启动')
        self.btn_stop.setEnabled(self._link_open)
        self.btn_limits.setEnabled(self._ready and not (self.transactions and self.transactions.busy))
        self.btn_read_gains.setEnabled(self._ready and (self._runtime_enabled() or
            (self.transactions is not None and not self.transactions.busy)))
        gain_error = self._gain_error()
        dirty = any((motor, pid) in self._drafts for pid in self._visible_pids)
        self.btn_apply_gains.setEnabled(gain_error is None and dirty)
        if self._runtime_enabled():
            guidance = ('有待应用修改；提交完整三项增益，保持当前算法。' if dirty else
                        '可更新当前活动环路的增益；算法切换须停止后在参数页操作。')
        else:
            guidance = ('有待应用修改；只写当前环路的可见增益。' if dirty else
                        '修改为本地草稿；全部轴停止后可写入。算法切换在参数页进行。')
        self.gain_hint.setText(gain_error or guidance)
