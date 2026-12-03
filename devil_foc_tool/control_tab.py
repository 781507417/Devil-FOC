# -*- coding: utf-8 -*-
"""控制页：电机状态卡片 + 校准/对齐/启停/目标值设置。"""
import math
import time
from PyQt5.QtCore import pyqtSignal
from PyQt5.QtWidgets import (
    QVBoxLayout, QHBoxLayout, QGridLayout, QLabel, QPushButton,
    QComboBox, QDoubleSpinBox, QFrame, QMessageBox, QScrollArea, QWidget,
)

import protocol
import theme
from impedance_panel import ImpedancePanel
from target_confirmation import TargetConfirmation


class Tile(QFrame):
    """一个只读指标块：标题 + 大号数值。"""

    def __init__(self, caption, unit='', parent=None):
        super().__init__(parent)
        self.setObjectName('Tile')
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 7, 10, 7)
        layout.setSpacing(1)
        self.caption = QLabel(caption if not unit else '%s (%s)' % (caption, unit))
        self.caption.setObjectName('Caption')
        self.value = QLabel('-')
        self.value.setObjectName('Value')
        layout.addWidget(self.caption)
        layout.addWidget(self.value)

    def set(self, text):
        self.value.setText(text)


class MotorPanel(QFrame):
    action_requested = pyqtSignal(int, int)          # motor, action
    target_requested = pyqtSignal(int, int, float)   # motor, mode, value
    limits_requested = pyqtSignal(int)

    MODE_ITEMS = [
        (protocol.TARGET_CURRENT, '电流 Iq (A)', -10.0, 10.0, 0.01, 2),
        (protocol.TARGET_TORQUE, '恒力矩 (Nm)', -5.0, 5.0, 0.001, 3),
        (protocol.TARGET_SPEED, '速度 (rad/s)', -100.0, 100.0, 0.5, 2),
        (protocol.TARGET_POSITION, '位置 (rad)', -100.0, 100.0, 0.05, 3),
    ]

    STATE_KIND = {0: 'stop', 1: 'warn', 2: 'warn', 3: 'run', 4: 'fault'}

    def __init__(self, motor, parent=None):
        super().__init__(parent)
        self.motor = motor
        self._last_status = None
        self._operational = False
        self._target_allowed = True
        self._source = 0
        self._sensorless_active = False
        self._parameters = {}
        self._drafts = dict.fromkeys(range(4), 0.0)
        self._draft_mode = None
        self.target_confirmation = TargetConfirmation()
        self.setObjectName('Card')
        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 14, 16, 14)
        layout.setSpacing(12)

        # ---- 标题行 ----
        head = QHBoxLayout()
        title = QLabel('M%d' % motor)
        title.setObjectName('CardTitle')
        head.addWidget(title)
        head.addStretch(1)
        self.state_label = QLabel('未知')
        self.state_label.setObjectName('Badge')
        self.state_label.setStyleSheet(theme.badge_qss('stop'))
        head.addWidget(self.state_label)
        layout.addLayout(head)

        # ---- 静态信息 ----
        info = QGridLayout()
        info.setHorizontalSpacing(18)
        info.setVerticalSpacing(4)
        self.labels = {}
        rows = [('mode', '控制模式'), ('faults', '故障'),
                ('calibrated', '零偏校准'), ('aligned', '已对齐'),
                ('command_ok', '上条命令'), ('saturation', '饱和次数')]
        for index, (key, name) in enumerate(rows):
            row, column = divmod(index, 2)
            caption = QLabel(name)
            caption.setObjectName('Caption')
            value = QLabel('-')
            value.setObjectName('SmallValue')
            info.addWidget(caption, row, column * 2)
            info.addWidget(value, row, column * 2 + 1)
            self.labels[key] = value
        layout.addLayout(info)

        # ---- 实时指标 ----
        tiles = QGridLayout()
        tiles.setSpacing(8)
        self.tiles = {}
        tile_defs = [('iq', 'Iq', 'A'), ('speed', '速度', 'rad/s'),
                     ('vbus', '母线', 'V'), ('angle', '角度', 'rad'),
                     ('torque', '力矩', 'Nm'), ('duty', '占空比', '')]
        for index, (key, caption, unit) in enumerate(tile_defs):
            tile = Tile(caption, unit)
            tiles.addWidget(tile, index // 3, index % 3)
            self.tiles[key] = tile
        layout.addLayout(tiles)

        # ---- 操作按钮 ----
        actions = QHBoxLayout()
        actions.setSpacing(8)
        self.btn_calibrate = QPushButton('零偏校准')
        self.btn_align = QPushButton('对齐')
        self.btn_start = QPushButton('启动')
        self.btn_start.setObjectName('Primary')
        self.btn_stop = QPushButton('停止')
        self.btn_stop.setObjectName('Danger')
        self.btn_clear = QPushButton('清故障')
        for button in (self.btn_calibrate, self.btn_align, self.btn_start,
                       self.btn_stop, self.btn_clear):
            actions.addWidget(button)
        self.result_label = QLabel('')
        self.result_label.setObjectName('Caption')
        self.result_label.setWordWrap(True)
        actions.addStretch(1)
        self.btn_calibrate.clicked.connect(
            lambda: self.action_requested.emit(self.motor, protocol.ACTION_CALIBRATE))
        self.btn_align.clicked.connect(
            lambda: self.action_requested.emit(self.motor, protocol.ACTION_ALIGN))
        self.btn_start.clicked.connect(self._start_clicked)
        self.btn_stop.clicked.connect(
            lambda: self.action_requested.emit(self.motor, protocol.ACTION_STOP))
        self.btn_clear.clicked.connect(
            lambda: self.action_requested.emit(self.motor, protocol.ACTION_CLEAR))
        layout.addLayout(actions)
        layout.addWidget(self.result_label)

        # ---- 目标值 ----
        target_row = QHBoxLayout()
        target_row.setSpacing(8)
        caption = QLabel('单模式目标')
        caption.setObjectName('Caption')
        target_row.addWidget(caption)
        self.mode_combo = QComboBox()
        self.value_spin = QDoubleSpinBox()
        self.value_spin.setRange(-10.0, 10.0)
        self.value_spin.setDecimals(2)
        self.value_spin.setSingleStep(0.01)
        self.value_spin.setMinimumWidth(110)
        self.btn_send = QPushButton('应用目标')
        self.btn_send.setObjectName('Primary')
        self.btn_send.clicked.connect(self._send_target)
        for mode, name, lo, hi, step, dec in self.MODE_ITEMS:
            self.mode_combo.addItem(name, (mode, lo, hi, step, dec))
        self.mode_combo.currentIndexChanged.connect(self._mode_changed)
        self.value_spin.valueChanged.connect(self._draft_changed)
        target_row.addWidget(self.mode_combo, 1)
        target_row.addWidget(self.value_spin)
        target_row.addWidget(self.btn_send)
        layout.addLayout(target_row)
        helpers = QHBoxLayout()
        self.btn_feedback = QPushButton('取当前反馈到输入框')
        self.btn_feedback.clicked.connect(self._use_feedback)
        helpers.addWidget(self.btn_feedback)
        self.btn_limits = QPushButton('读取限幅 / Kt')
        self.btn_limits.clicked.connect(lambda: self.limits_requested.emit(self.motor))
        helpers.addWidget(self.btn_limits)
        helpers.addStretch(1)
        layout.addLayout(helpers)
        self.target_hint = QLabel()
        self.target_hint.setWordWrap(True)
        self.target_hint.setObjectName('Caption')
        layout.addWidget(self.target_hint)
        self.request_label = QLabel('最近请求：尚未下发；上方模式和数值来自设备反馈。')
        self.request_label.setWordWrap(True)
        self.request_label.setObjectName('Caption')
        layout.addWidget(self.request_label)
        self._mode_changed(0)

        self.impedance = ImpedancePanel(motor)
        layout.addWidget(self.impedance)

        layout.addStretch(1)

    def _mode_changed(self, index):
        if index < 0:
            return
        if self._draft_mode is not None:
            self._drafts[self._draft_mode] = self.value_spin.value()
        mode, lo, hi, step, dec = self.mode_combo.itemData(index)
        self._draft_mode = mode
        lo, hi = self._limits(mode, lo, hi)
        # QDoubleSpinBox rounds range endpoints to its displayed decimals.
        # Do not round a real limit upward; allow only float32 wire noise.
        rounded = round(hi, dec)
        if rounded > hi and not math.isclose(rounded, hi, rel_tol=2e-7, abs_tol=1e-9):
            hi = math.floor(hi * 10**dec) / 10**dec
            lo = -hi
        self.value_spin.blockSignals(True)
        self.value_spin.setDecimals(dec)
        self.value_spin.setRange(lo, hi)
        self.value_spin.setSingleStep(step)
        self.value_spin.setValue(self._drafts[mode])
        self.value_spin.blockSignals(False)
        self._update_target_controls()

    def _limits(self, mode, lo, hi):
        current = self._parameters.get(0x0105)
        speed = self._parameters.get(0x0107)
        kt = self._parameters.get(0x0108)
        cap = current if mode == 0 else (current * kt if mode == 1 and current and kt else speed if mode == 2 else None)
        if cap is not None and cap > 0:
            return -cap, cap
        if mode == 3:
            return -1000000., 1000000.
        return lo, hi

    def _draft_changed(self, value):
        if self._draft_mode is not None:
            self._drafts[self._draft_mode] = value
        self._update_target_controls()

    def _fresh_state(self):
        s = self._last_status
        return s if s and s.get('_valid', True) and time.perf_counter() - s.get('_received_at', 0) <= 1.5 else None

    def target_error(self, mode, value):
        s = self._fresh_state()
        if mode not in range(4) or not math.isfinite(value):
            return '目标模式或数值无效'
        if not s:
            return '状态未确认或过期；先刷新状态'
        if s['faults'] or s['state'] not in (0, 3):
            return '仅在无故障的停止或运行状态下应用目标'
        if self._source == 2:
            if mode not in (0, 2):
                return '纯无感仅支持电流 / 速度'
            if self._sensorless_active and mode != s['mode']:
                return '纯无感运行中仅更新当前模式；切换模式需停止后从无感页启动'
        if mode == 1:
            if 0x0108 not in self._parameters or 0x0105 not in self._parameters:
                return '力矩控制先读取电流限幅与 Kt'
            if self._parameters[0x0108] <= 0:
                return 'Kt 未配置：先在参数页配置 Nm/A，再读取确认'
        _, _, lo, hi, _, _ = self.MODE_ITEMS[mode]
        lo, hi = self._limits(mode, lo, hi)
        if ((value < lo and not math.isclose(value, lo, rel_tol=2e-7, abs_tol=1e-9)) or
                (value > hi and not math.isclose(value, hi, rel_tol=2e-7, abs_tol=1e-9))):
            return '目标超过已回读限幅 [%.6g, %.6g]' % (lo, hi)
        return None

    def _update_target_controls(self):
        if not hasattr(self, 'target_hint'):
            return
        mode = self.mode_combo.currentData()[0]
        s = self._fresh_state()
        error = self.target_error(mode, self.value_spin.value())
        enabled = self._operational and self._target_allowed
        self.btn_send.setEnabled(enabled and error is None)
        self.btn_send.setText('运行中应用目标' if s and s['state'] == 3 else '应用待启动目标')
        self.mode_combo.setEnabled(enabled)
        self.value_spin.setEnabled(enabled)
        self.btn_feedback.setEnabled(enabled and bool(s))
        self.btn_limits.setEnabled(self._operational)
        start_error = self.start_error()
        self.btn_start.setEnabled(enabled and self._source != 2 and start_error is None)
        self.btn_start.setToolTip(start_error or '启动已应用并确认的目标')
        for index in range(self.mode_combo.count()):
            allowed = self._source != 2 or index in (0, 2)
            if self._source == 2 and self._sensorless_active and s:
                allowed = index == s['mode']
            self.mode_combo.model().item(index).setEnabled(allowed)
        hints = ('电流单位 A。', '力矩单位 Nm，按 Kt 换算 Iq；反馈力矩为估算值。',
                 '速度单位 rad/s；可在有感运行中切换或更新目标。',
                 '位置单位 rad：目标按单圈取模，沿最短角差控制；不表示多圈绝对位置。')
        self.target_hint.setText((error + '。' if error else hints[mode]) +
            '\n编辑/切换选项不会发送；点击应用才下发一次。运行中应用不另发停止或启动。')

    def set_target_context(self, allowed, source=0, active=False):
        self._target_allowed, self._source, self._sensorless_active = allowed, source, active
        self._update_target_controls()

    def on_parameter(self, pid, value):
        if pid in (0x0105, 0x0107, 0x0108) and math.isfinite(value) and value >= 0:
            if pid != 0x0108 and value == 0:
                self._parameters.pop(pid, None)
            else:
                self._parameters[pid] = value
            self._mode_changed(self.mode_combo.currentIndex())

    def _use_feedback(self):
        s = self._fresh_state()
        if s:
            key = ('iq_a', 'torque', 'speed', 'angle_mech')[self.mode_combo.currentData()[0]]
            self.value_spin.setValue(s[key])

    def note_target(self, mode, value, phase):
        self.target_confirmation.note(mode, value, phase, self._last_status)
        label = {'queued': '已排队，等待受理', 'sent': '已发送，等待受理',
                 'ack': '设备已受理，执行以设备状态为准', 'nak': '设备拒绝',
                 'timeout': '结果未知，未重发', 'cancelled': '已取消 / 结果可能未知',
                 'send_failed': '未确认发送'}.get(phase, phase)
        self.request_label.setText('最近请求：%s %.6g %s · %s' %
            (protocol.MODE_NAMES.get(mode, '?'), value, ('A', 'Nm', 'rad/s', 'rad')[mode], label))
        self._update_target_controls()

    def _send_target(self):
        mode = self.mode_combo.currentData()[0]
        if self._operational and self._target_allowed and not self.target_error(mode, self.value_spin.value()):
            self.target_requested.emit(self.motor, mode, self.value_spin.value())

    def _start_clicked(self):
        """启动前安全联锁：未校准/未对齐/有故障时需要二次确认。"""
        error = self.start_error()
        if error:
            self.result_label.setText(error)
            return
        s = self._last_status
        if s is None or time.perf_counter() - s.get('_received_at', 0) > 1.5:
            QMessageBox.warning(self, '状态未确认', '尚无新鲜状态或状态已过期，拒绝启动。先检查通信并刷新状态。')
            return
        if s is not None:
            problems = []
            if s['faults']:
                problems.append('存在故障 %s' % protocol.fault_text(s['faults']))
            if not s['calibrated']:
                problems.append('未做零偏校准')
            if not s['aligned']:
                problems.append('未对齐(align/ident)')
            if problems:
                answer = QMessageBox.question(
                    self, '启动确认',
                    'M%d %s。\n仍要启动吗？' % (self.motor, '；'.join(problems)))
                if answer != QMessageBox.Yes:
                    return
        self.action_requested.emit(self.motor, protocol.ACTION_START)

    def start_error(self):
        state = self._fresh_state()
        if not state or state['faults'] or state['state'] != 0:
            return '启动需要新鲜、无故障的停止状态'
        return self.target_confirmation.error(self.mode_combo.currentData()[0], self.value_spin.value(), state)

    def set_operational(self, enabled):
        """断链时禁用全部操作，避免静默失效。"""
        self._operational = enabled
        for button in (self.btn_calibrate, self.btn_align, self.btn_start,
                       self.btn_stop, self.btn_clear, self.btn_send):
            button.setEnabled(enabled)
        self.mode_combo.setEnabled(enabled)
        self.value_spin.setEnabled(enabled)
        if not enabled:
            self.target_confirmation.clear()
            self._last_status = None
            self._parameters.clear()
            self.request_label.setText('最近请求：连接未就绪；保留输入框草稿，不自动重发。')
            self.state_label.setText('离线/历史数据')
            self.state_label.setStyleSheet(theme.badge_qss('stop'))
            self.result_label.setText('')
        self._update_target_controls()

    def show_command_result(self, seq, ok, code):
        name = protocol.CODE_NAMES.get(code, str(code))
        self.result_label.setText('%s #%d %s' % ('ACK' if ok else 'NAK', seq, name))

    def update_status(self, s):
        s = dict(s)
        s.setdefault('_received_at', time.perf_counter())
        self._last_status = s
        kind = self.STATE_KIND.get(s['state'], 'idle')
        self.state_label.setText(protocol.STATE_NAMES.get(s['state'], '?'))
        self.state_label.setStyleSheet(theme.badge_qss(kind))
        self.labels['mode'].setText(protocol.MODE_NAMES.get(s['mode'], '?'))
        self.labels['faults'].setText(protocol.fault_text(s['faults']))
        self.labels['calibrated'].setText('是' if s['calibrated'] else '否')
        self.labels['aligned'].setText('是' if s['aligned'] else '否')
        self.labels['command_ok'].setText(
            ('成功 #%d' if s['last_command_ok'] else '失败 #%d') % s['command_count'])
        self.labels['saturation'].setText(str(s['saturation_count']))
        self.tiles['iq'].set('%.3f' % s['iq_a'])
        self.tiles['speed'].set('%.2f' % s['speed'])
        self.tiles['vbus'].set('%.2f' % s['vbus'])
        self.tiles['angle'].set('%.2f' % s['angle_mech'])
        self.tiles['torque'].set('%.4f' % s['torque'] if s['mode'] != 5 and self._parameters.get(0x0108,0) > 0 else '—')
        self.tiles['duty'].set('%.2f/%.2f/%.2f' % (s['duty_a'], s['duty_b'],
                                                   s['duty_c']))
        self._update_target_controls()


class ControlTab(QFrame):
    action_requested = pyqtSignal(int, int)
    target_requested = pyqtSignal(int, int, float)
    limits_requested = pyqtSignal(int)

    def __init__(self, motor_count=2, parent=None):
        super().__init__(parent)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        container = QWidget()
        layout = self.panel_layout = QHBoxLayout(container)
        scroll.setWidget(container)
        outer.addWidget(scroll)
        layout.setContentsMargins(0, 4, 0, 0)
        layout.setSpacing(14)
        self.panels = []
        for m in range(motor_count):
            panel = MotorPanel(m)
            panel.action_requested.connect(self.action_requested)
            panel.target_requested.connect(self.target_requested)
            panel.limits_requested.connect(self.limits_requested)
            layout.addWidget(panel, 1)
            self.panels.append(panel)

    def update_status(self, s):
        motor = s['motor']
        if 0 <= motor < len(self.panels):
            self.panels[motor].update_status(s)

    def set_operational(self, enabled):
        for panel in self.panels:
            panel.set_operational(enabled)

    def on_parameter(self, motor, pid, value):
        if 0 <= motor < len(self.panels):
            self.panels[motor].on_parameter(pid, value)

    def show_command_result(self, seq, ok, code):
        for panel in self.panels:
            panel.show_command_result(seq, ok, code)

    def show_command_message(self, motor, text):
        if motor is not None and 0 <= motor < len(self.panels):
            self.panels[motor].result_label.setText(text)
            self.panels[motor].result_label.setWordWrap(True)

    def invalidate_status(self, motor):
        if 0 <= motor < len(self.panels):
            panel = self.panels[motor]
            panel._last_status = None
            panel._update_target_controls()
            panel.state_label.setText('状态无效')
            panel.state_label.setStyleSheet(theme.badge_qss('fault'))

    def mark_stale(self, now):
        for panel in self.panels:
            state = panel._last_status
            if state is not None and now - state.get('_received_at', 0) > 1.5:
                panel.state_label.setText('状态过期')
                panel.state_label.setStyleSheet(theme.badge_qss('warn'))
                panel._update_target_controls()

    def apply_motor_count(self, count):
        """Grow bounded by validated INFO; hide absent axes."""
        while len(self.panels) < count:
            panel = MotorPanel(len(self.panels))
            panel.action_requested.connect(self.action_requested)
            panel.target_requested.connect(self.target_requested)
            panel.limits_requested.connect(self.limits_requested)
            self.panel_layout.addWidget(panel, 1)
            self.panels.append(panel)
        for index, panel in enumerate(self.panels):
            panel.setVisible(index < count)
