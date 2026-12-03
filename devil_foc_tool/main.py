# -*- coding: utf-8 -*-
"""CDC/WinUSB GUI with tracked commands, display demands and independent recording."""
import struct
import sys
import time
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout,
                            QHBoxLayout, QComboBox, QPushButton, QLabel,
                            QTabWidget, QFrame, QMessageBox, QSizePolicy)
import protocol
import theme
from serial_link import SerialLink
from control_tab import ControlTab
from scope_tab import ScopeTab
from param_tab import ParamTab
from param_transactions import ParamTransactions
from diag_tab import DiagTab
from console_tab import ConsoleTab
from capture_tab import CaptureTab
from recording_session import RecordingSession
from recording_panel import RecordingPanel
from comm_tab import CommTab
from command_tracker import CommandTracker, FINAL
from diagnostics import invalid_status_fields
from job_client import JobClient
from jobs_tab import JobsTab
from sensorless_client import SensorlessClient
from sensorless_tab import SensorlessTab
from impedance_client import ImpedanceClient
from current_impedance_client import CurrentImpedanceClient
from motor_view_tab import MotorViewTab
from telemetry_subscriptions import TelemetrySubscriptions
from winusb_transport import open_transport,enumerate_winusb,WINUSB_PREFIX
from transport_stats import CAP_TRANSPORT_STATS
from live_tuning_panel import LiveTuningPanel
from runtime_gains import RuntimeGainsClient

KI = protocol.MOTOR_PARAM_CURRENT_IMPEDANCE_KI


class MainWindow(QMainWindow):
    def __init__(self, link=None, refresh_ports=True):
        super().__init__()
        self.setWindowTitle('Devil FOC 调试上位机')
        self.resize(1320, 820)
        self.motor_count = 2
        self._ready = False
        self._closing = False
        self._close_warning_shown = False
        self._info = None
        self._states = {}
        self._diagnostics = {}
        self._job_refresh_axes = []
        self._ki_busy = False
        self._ki_motion_at = 0.
        self._device_transport_stats=None
        self._last_transport_poll=0.0
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        header = QFrame()
        header.setObjectName('Header')
        bar = QHBoxLayout(header)
        title = QLabel('Devil FOC')
        self.app_title = title
        title.setObjectName('AppTitle')
        bar.addWidget(title)
        self.transport_combo=QComboBox()
        self.transport_combo.addItems(['USB CDC','WinUSB'])
        self.transport_combo.currentIndexChanged.connect(self._transport_changed)
        bar.addWidget(self.transport_combo)
        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(270)
        bar.addWidget(self.port_combo)
        self.btn_refresh = QPushButton('刷新端口')
        self.btn_refresh.clicked.connect(self.refresh_ports)
        bar.addWidget(self.btn_refresh)
        self.btn_connect = QPushButton('连接')
        self.btn_connect.setObjectName('Primary')
        self.btn_connect.clicked.connect(self.toggle_connect)
        bar.addWidget(self.btn_connect)
        self.btn_stop_all = QPushButton('停止全部轴')
        self.btn_stop_all.setObjectName('Danger')
        self.btn_stop_all.setEnabled(False)
        self.btn_stop_all.setToolTip('优先发送软件STOP；无握手时仅请求M0。不是独立急停，断链不保证停止。')
        self.btn_stop_all.clicked.connect(self._stop_all)
        bar.addWidget(self.btn_stop_all)
        bar.addStretch(1)
        self.state_badge = QLabel('未连接')
        self.state_badge.setObjectName('Badge')
        self.state_badge.setStyleSheet(theme.badge_qss('stop'))
        bar.addWidget(self.state_badge)
        self.info_label = QLabel('')
        bar.addWidget(self.info_label)
        root.addWidget(header)
        self.tabs = QTabWidget()
        self.control_tab = ControlTab(self.motor_count)
        self.scope_tab = ScopeTab(self.motor_count)
        self.param_tab = ParamTab(self.motor_count)
        self.diag_tab = DiagTab(self.motor_count)
        self.console_tab = ConsoleTab()
        self.recording = RecordingSession(parent=self)
        self.capture_tab = CaptureTab(session=self.recording)
        self.scope_recording = RecordingPanel(self.recording,
            config_provider=self.scope_tab.recording_config,compact=True)
        self.scope_tab.recording_layout.addWidget(self.scope_recording)
        self.comm_tab = CommTab()
        for tab, name in ((self.control_tab, '控制'), (self.scope_tab, '波形'),
                          (self.param_tab, '参数'), (self.diag_tab, '诊断'),
                          (self.console_tab, '控制台'), (self.capture_tab, '采集记录'),
                          (self.comm_tab, '通信')):
            self.tabs.addTab(tab, name)
        root.addWidget(self.tabs, 1)
        self.live_tuning = LiveTuningPanel(self.motor_count)
        self.scope_tab.workspace_splitter.addWidget(self.live_tuning)
        self.scope_tab.workspace_splitter.setStretchFactor(0, 1)
        self.scope_tab.workspace_splitter.setStretchFactor(1, 0)
        self.scope_tab.workspace_splitter.setSizes([900, 365])
        self.scope_tab.sidebar_toggle.setChecked(False)
        self._syncing_tuning = False
        self.live_tuning.motor_changed.connect(self._on_tuning_motor_changed)
        self.scope_tab.motor_combo.currentIndexChanged.connect(
            lambda _: self.live_tuning.set_motor(self.scope_tab.current_motor()))
        self.statusBar().showMessage('就绪；无连接不代表电机已经停止')

        self.link = link or SerialLink(factory=open_transport,buffered_telemetry=True)
        self.commands = CommandTracker(self.link.send_frame, self)
        self.jobs = JobClient(self.commands, self)
        self.jobs_tab = JobsTab(self.jobs)
        self.tabs.addTab(self.jobs_tab, '整定与 Flash')
        self.sensorless = SensorlessClient(self.commands, self)
        self.sensorless_tab = SensorlessTab(self.sensorless, open_scope=self._open_sensorless_scope)
        self.tabs.addTab(self.sensorless_tab, '无感')
        self.motor_view_tab=MotorViewTab(self.motor_count)
        self.tabs.addTab(self.motor_view_tab,'电机视图')
        self.subscriptions=TelemetrySubscriptions(self._send_shared_telem_config,self)
        self.subscriptions.result.connect(self._on_subscription_result)
        self.recording.telem_config_requested.connect(self._request_recording_telemetry)
        self.motor_view_tab.telem_config_requested.connect(self._request_view_telemetry)
        self.tabs.currentChanged.connect(self._sync_render_page)
        self.impedance = ImpedanceClient(self.commands, self)
        self.current_impedance = CurrentImpedanceClient(self.commands, self)
        self.live_tuning.bind_current_haptics(self.current_impedance)
        self.live_tuning.haptics.read_requested.connect(self._read_current_haptics_context)
        self.live_tuning.haptics.capture_requested.connect(self._request_capture_position)
        self.current_impedance.busy_changed.connect(self._feedback_lock)
        self.current_impedance.changed.connect(self._apply_job_lock)
        self.runtime_gains = RuntimeGainsClient(self.commands, self)
        self.live_tuning.bind_runtime(self.runtime_gains)
        self.runtime_gains.busy_changed.connect(self._feedback_lock)
        self.runtime_gains.changed.connect(self._sync_tuning_context)
        self.jobs.changed.connect(self._update_extended_context)
        self.sensorless.busy_changed.connect(self._feedback_lock)
        self.sensorless.changed.connect(self._apply_job_lock)
        self.impedance.busy_changed.connect(self._feedback_lock)
        self.impedance.changed.connect(self._apply_job_lock)
        for panel in self.control_tab.panels:
            panel.impedance.bind(self.impedance)
            panel.impedance.read_requested.connect(self._read_impedance_context)
            panel.impedance.start_requested.connect(lambda motor: self._send_action(motor, protocol.ACTION_START, origin='impedance'))
        self.jobs.busy_changed.connect(self._apply_job_lock)
        self.jobs.refresh_parameters.connect(self._refresh_job_parameters)
        self.commands.command_event.connect(self._on_command_event)
        self.commands.response.connect(self._on_response)
        self.link.session_changed.connect(self._on_session_changed)
        self.link.frame_received_session.connect(self.commands.on_frame)
        self.link.frame_transmitted_session.connect(self.commands.on_transmitted)
        self.link.frame_cancelled_session.connect(self.commands.on_cancelled)
        # No per-telemetry Qt events. Recorder enqueue runs in serial worker and
        # must remain nonblocking; display consumes a separate bounded ring.
        if hasattr(self.link,'set_telemetry_batch_sink'):
            self.link.set_telemetry_batch_sink(self.recording.enqueue_batch)
        else:
            self.link.set_telemetry_sink(self.recording.enqueue)
        self.link.text_received.connect(self._on_text)
        self.link.raw_received.connect(self.console_tab.on_raw)
        self.console_tab.raw_enabled_changed.connect(self.link.set_raw_enabled)
        self.link.error_occurred.connect(self._on_error)
        self.param_transactions = ParamTransactions(self._send_parameter, self)
        self.param_tab.bind_transactions(self.param_transactions)
        self.live_tuning.bind_transactions(self.param_transactions)
        self.live_tuning.haptics.bind_ki(self.param_transactions, self._ki_write_error)
        self.live_tuning.haptics.ki_apply_requested.connect(self._apply_ki)
        self.param_transactions.busy_changed.connect(self._on_parameter_busy)
        self.param_transactions.busy_changed.connect(lambda busy: None if busy else self._read_next_job_axis())
        self.param_transactions.value_received.connect(self.jobs_tab.on_parameter)
        self.param_transactions.value_received.connect(self.control_tab.on_parameter)
        self.param_transactions.value_received.connect(self.impedance.on_parameter)
        self.param_transactions.value_received.connect(self.current_impedance.on_parameter)
        self.param_transactions.value_received.connect(self.motor_view_tab.on_parameter)
        self.param_transactions.write_confirmed.connect(self._refresh_after_ki)
        self.control_tab.action_requested.connect(self._send_action)
        self.control_tab.target_requested.connect(self._send_target)
        self.control_tab.limits_requested.connect(self._read_control_limits)
        self.live_tuning.action_requested.connect(lambda motor, action: self._send_action(motor, action, origin='tuning'))
        self.live_tuning.target_requested.connect(self._send_target)
        self.live_tuning.limits_requested.connect(self._read_control_limits)
        self.live_tuning.waveform_requested.connect(self._show_tuning_waveform)
        self.scope_tab.telem_config_requested.connect(self._send_telem_config)
        self.diag_tab.diag_requested.connect(self._send_diag)
        self.diag_tab.action_requested.connect(self._send_action)
        self.console_tab.text_submitted.connect(self._send_text)
        self._set_operational(False)
        self.poll_timer = QTimer(self)
        self.poll_timer.setInterval(300)
        self.poll_timer.timeout.connect(self._poll_status)
        self.poll_timer.start()
        self.view_timer = QTimer(self)
        self.view_timer.setInterval(20)
        self.view_timer.timeout.connect(self._pump_view)
        self.view_timer.start()
        self.health_timer = QTimer(self)
        self.health_timer.setInterval(500)
        self.health_timer.timeout.connect(self._update_health)
        self.health_timer.start()
        self._sync_render_page()
        if refresh_ports:
            self.refresh_ports()

    def _set_badge(self, qss, text=None):
        if text is not None:
            self.state_badge.setText(text)
        self.state_badge.setStyleSheet(qss)

    def _on_error(self, message):
        self.statusBar().showMessage(message, 7000)
        self.console_tab.on_text('[链路] %s\n' % message)

    def _on_text(self, text):
        if self.link.is_open:
            self.console_tab.on_text(text)

    def _set_operational(self, enabled):
        self.live_tuning.set_operational(enabled, link_open=self.link.is_open)
        self.control_tab.set_operational(enabled)
        self.diag_tab.set_operational(enabled)
        self.param_tab.setEnabled(enabled)
        self.scope_tab.set_connected(enabled)
        self.recording.set_connected(enabled,generation=self.link.generation)
        self.capture_tab.set_connected(enabled)
        self.motor_view_tab.set_connected(enabled)
        self._apply_job_lock()

    def show_live_tuning(self):
        """Navigate to the waveform page and its permanent tuning controls."""
        self.tabs.setCurrentWidget(self.scope_tab)
        self.live_tuning.set_motor(self.scope_tab.current_motor())

    def _open_sensorless_scope(self, preset, motor=0):
        """Jump from the sensorless page to a waveform preset for that axis."""
        if not 0 <= motor < self.motor_count:
            motor = 0
        index = self.scope_tab.motor_combo.findData(motor)
        if index >= 0:
            self.scope_tab.motor_combo.setCurrentIndex(index)
        self.scope_tab._apply_preset(preset)
        self.scope_tab.set_visible_channels(
            [key for key, box in self.scope_tab.channel_boxes.items() if box.isChecked()])
        self.scope_tab.window_mode_combo.setCurrentIndex(1)
        self.scope_tab.seconds_spin.setValue(5)
        self.scope_tab._go_latest()
        self.tabs.setCurrentWidget(self.scope_tab)
        self.scope_tab._redraw()
        if self._ready:
            if self.scope_tab.start_btn.isChecked():
                self.scope_tab._apply_config()
            else:
                self.scope_tab.start_btn.setChecked(True)

    def _on_tuning_motor_changed(self, motor):
        index = self.scope_tab.motor_combo.findData(motor)
        if index >= 0:
            self.scope_tab.motor_combo.setCurrentIndex(index)
        self._sync_tuning_context()

    def _show_tuning_waveform(self, motor, mode):
        presets = {0: '电流环', 1: '电流环', 2: '速度环', 3: '位置环', 100: '位置环', 101: '速度环', 102: '位置环'}
        name = presets.get(mode, '运行总览')
        self.scope_tab.motor_combo.setCurrentIndex(self.scope_tab.motor_combo.findData(motor))
        self.scope_tab._apply_preset(name)
        if mode in (100, 101, 102):
            selected = {'angle_mech', 'pos_target', 'pos_error', 'speed', 'iq_a', 'iq_target'}
            for key, box in self.scope_tab.channel_boxes.items():
                box.setChecked(key in selected)
        self.scope_tab.set_visible_channels([key for key, box in self.scope_tab.channel_boxes.items() if box.isChecked()])
        self.scope_tab.window_mode_combo.setCurrentIndex(1)
        self.scope_tab.seconds_spin.setValue(5)
        self.scope_tab._go_latest()
        self.show_live_tuning()
        self.scope_tab._redraw()
        if self._ready:
            if self.scope_tab.start_btn.isChecked():
                self.scope_tab._apply_config()
            else:
                self.scope_tab.start_btn.setChecked(True)

    def _sync_tuning_context(self, *_):
        if self._syncing_tuning or not hasattr(self, 'param_transactions'):
            return
        self._syncing_tuning = True
        try:
            native_busy = bool((self.jobs.session and self.jobs.session.active) or
                               (self.jobs.config and self.jobs.config['busy']))
            native_busy = native_busy or self.sensorless.busy or self.sensorless.active or self.impedance.busy or self.current_impedance.busy
            parameter_writes = any(item.get('value') is not None for item in
                list(self.param_transactions.queue) + ([self.param_transactions.active] if self.param_transactions.active else []))
            self.runtime_gains.set_context(self.jobs.caps, self.jobs.config, self._info,
                                           locked=native_busy or parameter_writes)
            self.live_tuning.set_context(states=self._states, locked=native_busy or self._ki_busy,
                runtime_supported=self.runtime_gains.supports(self.live_tuning.current_motor()))
            for panel in self.control_tab.panels:
                self.live_tuning.set_target_context(panel._target_allowed, panel._source,
                    panel._sensorless_active, motor=panel.motor)
        finally:
            self._syncing_tuning = False

    def _feedback_lock(self, locked):
        self.jobs.external_busy = (self.sensorless.busy or self.sensorless.active or self.impedance.busy
                                   or self.current_impedance.busy or self.runtime_gains.busy or self._ki_busy)
        self.jobs._emit()
        self._apply_job_lock()

    def _on_parameter_busy(self, _):
        ki_busy = self.param_transactions.ki_write is not None
        if ki_busy != self._ki_busy:
            self._ki_busy = ki_busy
            self.jobs.config_poll_paused = ki_busy
            self._feedback_lock(ki_busy)
        else:
            self._apply_job_lock()

    def _update_extended_context(self):
        identity=(self.commands.generation,(self.jobs.caps or {}).get('boot'))
        if identity != getattr(self,'_target_context_identity',None):
            previous = getattr(self, '_target_context_identity', None)
            self._target_context_identity=identity
            if previous and protocol.param_supported(KI, self._info):
                self._ki_motion_at = time.perf_counter()
                self._diagnostics.pop(0, None)
            if self._ki_busy and (not self.jobs.caps or self.jobs.caps['boot'] !=
                                  (self.param_transactions.ki_write or {}).get('boot')):
                self.param_transactions.cancel('Ki 写入会话改变；请重新应用')
            for motor in range(self.motor_count): self._invalidate_start_proofs(motor)
        native_busy = bool((self.jobs.session and self.jobs.session.active) or
                           (self.jobs.config and self.jobs.config['busy']))
        native_busy = native_busy or self.runtime_gains.busy
        self.sensorless.set_context(self.jobs.caps, self.jobs.config,
                                    job_busy=native_busy or self.impedance.busy or self.current_impedance.busy or self._ki_busy,
                                    firmware=(self._info or {}).get('fw'))
        self.impedance.set_context(self.jobs.caps, self.jobs.config,
            locked=native_busy or self.sensorless.busy or self.sensorless.active or self.current_impedance.busy or self._ki_busy)
        self.current_impedance.set_context(self.jobs.caps, self.jobs.config, self._info,
            locked=native_busy or self.sensorless.busy or self.sensorless.active or self.impedance.busy or self._ki_busy)
        self._apply_job_lock()
        self._sync_tuning_context()

    def _read_impedance_context(self, motor):
        if not self._guard():
            return
        self.commands.submit(protocol.CMD_GET_STATUS, protocol.payload_get_status(motor), quiet=True)
        self.sensorless.read_status(motor)
        self.impedance.read_status(motor)
        self._read_control_limits(motor)

    def _read_current_haptics_context(self, motor):
        if not self._guard():
            return
        self._read_current_target_inputs(motor)
        self.current_impedance.read_status(motor)
        if self._ki_supported(motor):
            self.commands.submit(protocol.CMD_GET_DIAG, protocol.payload_get_diag(0), quiet=True)
            self.param_transactions.read(motor, KI)

    def _read_current_target_inputs(self, motor):
        self.commands.submit(protocol.CMD_GET_STATUS, protocol.payload_get_status(motor), quiet=True)
        self.sensorless.read_status(motor)
        for pid in (0x0105, 0x0107):
            self.param_transactions.read(motor, pid)

    def _refresh_after_ki(self, motor, pid, _value, _token):
        if pid == KI and self._guard():
            self._read_current_target_inputs(motor)

    def _request_capture_position(self, motor):
        panel=self.live_tuning.haptics
        pending=panel._capture_pending
        if not self._guard() or not pending or pending['key'][0] != motor or pending['seq'] is not None:
            return
        seq=self.commands.submit(protocol.CMD_GET_STATUS,protocol.payload_get_status(motor),quiet=True)
        panel.capture_queued(seq)

    def _invalidate_start_proofs(self, motor):
        self.live_tuning.invalidate_target_confirmation(motor)
        if 0 <= motor < len(self.control_tab.panels):
            panel=self.control_tab.panels[motor]
            panel.target_confirmation.clear();panel.impedance.invalidate_confirmation()
            panel._update_target_controls()

    def _apply_job_lock(self, _busy=None):
        if not hasattr(self, 'jobs'):
            return
        device_busy = self._device_write_busy()
        locked = device_busy or self._ki_busy
        enabled = self._ready and not locked
        for panel in self.control_tab.panels:
            for button in (panel.btn_calibrate, panel.btn_align, panel.btn_start, panel.btn_clear, panel.btn_send):
                button.setEnabled(enabled)
            panel.mode_combo.setEnabled(enabled)
            panel.value_spin.setEnabled(enabled)
            feedback = self.sensorless.statuses.get(panel.motor) if hasattr(self, 'sensorless') else None
            feedback_config = self.sensorless.configs.get(panel.motor) if hasattr(self, 'sensorless') else None
            if (feedback and feedback['source'] == 2) or (feedback_config and feedback_config.source == 2):
                panel.btn_start.setEnabled(False)
                if feedback and feedback['flags'] & 64 and not self.sensorless.busy and not self._ki_busy:
                    panel.btn_send.setEnabled(self._ready)
                    panel.mode_combo.setEnabled(self._ready)
                    panel.value_spin.setEnabled(self._ready)
            source = 2 if ((feedback and feedback['source'] == 2) or
                           (feedback_config and feedback_config.source == 2)) else (feedback['source'] if feedback else 0)
            native_busy = bool((self.jobs.session and self.jobs.session.active) or
                               (self.jobs.config and self.jobs.config['busy']))
            active = bool(feedback and feedback['flags'] & 64)
            target_allowed = enabled or (source == 2 and active and self._ready and
                                         not native_busy and not self.sensorless.busy and not self._ki_busy)
            panel.set_target_context(target_allowed, source, active)
            panel.btn_stop.setEnabled(self.link.is_open)
            if hasattr(self, 'impedance'):
                parameter_writes = bool(hasattr(self, 'param_transactions') and
                    any(item.get('value') is not None for item in
                        list(self.param_transactions.queue) +
                        ([self.param_transactions.active] if self.param_transactions.active else [])))
                shared_locked = native_busy or self.sensorless.busy or self.sensorless.active or parameter_writes or self.runtime_gains.busy
                self.impedance.locked = shared_locked or self.current_impedance.busy
                self.current_impedance.locked = shared_locked or self.impedance.busy
                # A readback configuration selecting pure sensorless overrides
                # a stale encoder status until the new feedback status arrives.
                impedance_feedback = dict(feedback, source=source) if feedback else None
                self.impedance.set_axis_context(panel.motor, self._states.get(panel.motor),
                    impedance_feedback, self.sensorless.status_times.get(panel.motor))
                self.current_impedance.set_axis_context(panel.motor, self._states.get(panel.motor),
                    impedance_feedback, self.sensorless.status_times.get(panel.motor))
                panel.impedance.refresh()
        self.live_tuning.haptics.refresh()
        self.diag_tab._job_locked = locked
        self.diag_tab._update_identify_enabled()
        self.param_tab.btn_write.setEnabled(enabled and not self.param_transactions.busy)
        self.console_tab.btn_send.setEnabled(self.link.is_open and not locked)
        self.console_tab.input.setEnabled(self.link.is_open and not locked)
        for index in range(self.console_tab.quick_bar.count()):
            widget = self.console_tab.quick_bar.itemAt(index).widget()
            if widget:
                widget.setEnabled(self.link.is_open and not locked)
        if device_busy and self.param_transactions.busy:
            # Cancel any queued parameter batch before it can cross the job's
            # exclusive boundary. Read-only requests may be started afterwards.
            if any(item.get('value') is not None for item in list(self.param_transactions.queue) + ([self.param_transactions.active] if self.param_transactions.active else [])):
                self.param_transactions.cancel('设备任务占用，取消参数写入批次')
        self._sync_tuning_context()

    def _refresh_job_parameters(self):
        if self._guard():
            self._job_refresh_axes.clear()
            self.param_transactions.cancel('重新读取设备任务后的完整参数快照')
            self._job_refresh_axes = list(range(self.motor_count))
            self._read_next_job_axis()

    def _read_next_job_axis(self):
        if not self._ready or self.param_transactions.busy or not self._job_refresh_axes:
            return
        motor = self._job_refresh_axes.pop(0)
        for pid in protocol.PARAMS_SORTED:
            if protocol.param_supported(pid, self._info):
                self.param_transactions.read(motor, pid)

    def _device_write_busy(self):
        return (bool(self.jobs.session and self.jobs.session.active)
                or bool(self.jobs.config and self.jobs.config['busy'])
                or self.sensorless.busy or self.sensorless.active or self.impedance.busy
                or self.current_impedance.busy or self.runtime_gains.busy)

    def _write_guard(self):
        if self._device_write_busy() or self._ki_busy:
            self.statusBar().showMessage('设备任务活动或结果未知，写入已锁定；可查询或STOP', 5000)
            return False
        return self._guard()

    def _transport_changed(self,*_):
        # Selecting a backend never enumerates devices or opens a handle.
        self.port_combo.clear()
        self.btn_refresh.setText('刷新设备' if self.transport_combo.currentIndex() else '刷新端口')
        self.statusBar().showMessage('已切换传输类型；点击刷新选择设备')

    def refresh_ports(self):
        self.port_combo.clear()
        try:
            if self.transport_combo.currentIndex():
                for info in enumerate_winusb():
                    self.port_combo.addItem(info['label'],WINUSB_PREFIX+info['path'])
            else:
                from serial.tools import list_ports
                for info in sorted(list_ports.comports(), key=lambda p: p.device):
                    self.port_combo.addItem('%s · %s' % (info.device, info.description), info.device)
        except (OSError,ValueError) as exc:
            self._on_error(str(exc)); return
        if not self.port_combo.count():
            self.statusBar().showMessage('未发现所选传输类型的设备')

    def toggle_connect(self):
        if self.link.is_open or self.link.isRunning():
            self._ready = False
            self._set_operational(False)
            self.commands.end_session('操作者断开连接；不保证电机停止')
            self.link.close(timeout_ms=0)
            self._set_badge(theme.badge_qss('warn'), '正在断开')
            return
        port = self.port_combo.currentData()
        if not port:
            QMessageBox.information(self, '提示', '请先刷新并选择设备')
            return
        if self.link.open(port):
            self.commands.submit(protocol.CMD_PING, label='INFO握手')

    def _on_session_changed(self, generation, connected):
        if generation != self.link.generation:
            return
        self.btn_stop_all.setEnabled(connected)
        self.transport_combo.setEnabled(not connected)
        # Close the old recording gate before invalidating broker state.  A
        # new handshake cannot continue writing a previous file/session.
        self.recording.set_connected(False,generation=generation)
        self.subscriptions.reset()
        self._device_transport_stats=None
        self._ki_motion_at = 0.
        self.param_tab.set_firmware(None)
        if connected:
            self.runtime_gains.disconnected()
            self.current_impedance.disconnected()
            self.commands.begin_session(generation)
            self.param_transactions.strict_seq = False
            self._ready = False
            self._info = None
            self._states.clear()
            self._diagnostics.clear()
            self.btn_connect.setText('断开')
            self.btn_refresh.setEnabled(False)
            self.port_combo.setEnabled(False)
            self._set_operational(False)
            self._set_badge(theme.badge_qss('warn'), '握手中')
        else:
            self._ready = False
            self.jobs.disconnected()
            self.sensorless.disconnected()
            self.impedance.disconnected()
            self.current_impedance.disconnected()
            self.runtime_gains.disconnected()
            self.commands.end_session()
            self.param_transactions.cancel('连接断开；写入结果未确认')
            self._set_operational(False)
            self.btn_connect.setText('连接')
            self.btn_refresh.setEnabled(True)
            self.port_combo.setEnabled(True)
            self.info_label.setText('')
            self._set_badge(theme.badge_qss('stop'), '未连接')
        self._update_health()

    def _on_info(self, info):
        if info['proto'] != 1 or not 1 <= info['motors'] <= 2:
            self._on_error('协议版本或轴数不受支持，禁止操作')
            return
        self._info = info
        self.param_tab.set_firmware(info)
        self.commands.strict_seq = tuple(map(int, info['fw'].split('.'))) >= (1, 3, 0)
        self.param_transactions.strict_seq = self.commands.strict_seq
        self.motor_count = info['motors']
        self.live_tuning.apply_motor_count(self.motor_count)
        for tab in (self.control_tab, self.scope_tab, self.param_tab, self.diag_tab, self.console_tab,self.motor_view_tab,self.capture_tab):
            tab.apply_motor_count(self.motor_count)
        self.sensorless_tab.apply_motor_count(self.motor_count)
        self._ready = True
        self._set_operational(True)
        self.diag_tab.set_firmware(info['fw'])
        self._set_badge(theme.badge_qss('run'), '通信就绪')
        self.info_label.setText('协议%d · 固件%s · %d轴%s' %
                                (info['proto'], info['fw'], self.motor_count,
                                 '' if self.commands.strict_seq else ' · 旧版关联受限'))
        self.state_badge.setToolTip(self.info_label.text())
        self._poll_status()
        self._send_diag(0)
        self.jobs.connected()

    def _read_control_limits(self, motor):
        if self._guard():
            for pid in (0x0105, 0x0107, 0x0108):
                self.param_transactions.read(motor, pid)

    def _guard(self):
        if not self.link.is_open or not self._ready:
            self.statusBar().showMessage('未完成协议握手，未下发操作', 5000)
            return False
        return True

    def _ki_supported(self, motor):
        return (self._ready and 0 <= motor < self.motor_count and protocol.param_supported(KI, self._info)
                and self.current_impedance.supports(motor))

    def _ki_write_error(self, motor, transaction=None):
        if not self.link.is_open or not self._ki_supported(motor):
            return '未确认电流阻抗 Ki 固件能力'
        if self._device_write_busy() or (transaction is None and self.param_transactions.busy):
            return '设备任务或参数事务占用；可读取或停止'
        config = self.jobs.config
        if not config or config['boot'] != self.jobs.caps['boot']:
            return '等待当前 RAM 配置修订号'
        if transaction and (config['boot'], config['ram_revision']) != (transaction['boot'], transaction['revision']):
            return 'Ki 写入前配置已改变；请重新应用'
        if any(item['key'][0] == 'motion' for item in self.commands.pending.values()):
            return '等待所有轴的目标或启停命令完成'
        if transaction is None and any(item['cmd'] == protocol.CMD_CONFIG_STATUS
                                       for item in self.commands.pending.values()):
            return '等待在途 RAM 配置查询完成'
        now = time.perf_counter()
        for axis in range(self.motor_count):
            state = self._states.get(axis, {})
            stamp = state.get('_received_at', 0.)
            if (not state.get('_valid') or not 0 <= now - stamp <= 1.5
                    or state.get('_requested_at', stamp) < self._ki_motion_at
                    or state.get('state') != 0 or state.get('faults') != 0 or state.get('output_enabled')):
                return '需要所有轴新鲜、无故障的停机状态'
            # Applied-voltage validity is positive evidence of live output.
            feedback = self.sensorless.statuses.get(axis, {})
            if (feedback.get('boot') == config['boot'] and feedback.get('revision') == config['ram_revision']
                    and now - self.sensorless.status_times.get(axis, 0.) <= 1.5
                    and feedback.get('flags', 0) & 32):
                return '等待所有轴关闭输出'
        diag = self._diagnostics.get(0, {})
        if now - diag.get('_received_at', 0.) > 1.5 or diag.get('board_fault') != 0 or diag.get('ident_state') == 1:
            return '等待新鲜、无故障且空闲的板级诊断'
        # PARAM_SET is accepted only after firmware checks the physical PWM gates.
        return None

    def _apply_ki(self, motor, value, token):
        error = self._ki_write_error(motor)
        if error:
            self._on_error(error)
            return
        config = self.jobs.config
        self.param_transactions.write_ki(motor, value, token, config['boot'], config['ram_revision'])

    def _send_parameter(self, cmd, payload):
        if not self._guard():
            return None
        if cmd == protocol.CMD_CONFIG_STATUS:
            return self.commands.submit(cmd, quiet=True)
        pid = int.from_bytes(payload[1:3], 'little')
        if pid == KI:
            if not protocol.param_supported(pid, self._info) or not 0 <= payload[0] < self.motor_count:
                return None
        if cmd == protocol.CMD_PARAM_SET:
            if pid == KI:
                transaction = self.param_transactions.ki_write
                if not transaction:
                    return None
                error = self._ki_write_error(payload[0], transaction)
                if error:
                    self.param_transactions.cancel(error)
                    return None
            elif not self._write_guard():
                return None
            now = time.perf_counter()
            if any(not self._states.get(axis) or self._states[axis].get('state') != 0
                   or self._states[axis].get('faults') or not self._states[axis].get('_valid')
                   or now - self._states[axis].get('_received_at', 0) > 1.5
                   for axis in range(self.motor_count)):
                self._on_error('普通参数写入要求全部轴停机且状态新鲜；运行中增益使用专用调参接口')
                return None
        return self.commands.submit(cmd, payload, label='%s 0x%04X' %
                                    ('读参数' if cmd == protocol.CMD_PARAM_GET else '写参数', pid))

    def _stop_all(self):
        self._job_refresh_axes.clear()
        self.param_transactions.cancel('操作者请求STOP，取消剩余参数批次')
        for motor in range(self.motor_count if self._ready else 1):
            self._send_action(motor, protocol.ACTION_STOP)

    def _send_action(self, motor, action, origin='control'):
        # STOP stays available for a live session even if handshake is lost;
        # queued-but-unsent writes are atomically cancelled by the transport.
        if action == protocol.ACTION_STOP:
            if self._ki_busy:
                self.param_transactions.cancel('操作者请求 STOP；Ki 草稿未确认')
            self.live_tuning.invalidate_target_confirmation(motor)
            if 0 <= motor < len(self.control_tab.panels):
                self.control_tab.panels[motor].target_confirmation.clear()
                self.control_tab.panels[motor].impedance.invalidate_confirmation()
            if not self.link.is_open:
                self._on_error('未连接，STOP无法发送；请使用独立断电手段')
                return
        elif not self._write_guard():
            return
        if action == protocol.ACTION_START:
            error = (self.live_tuning._start_error() if origin == 'tuning' else
                     self.control_tab.panels[motor].impedance.start_error() if origin == 'impedance'
                     else self.control_tab.panels[motor].start_error())
            if error:
                self._on_error(error + '；START 未发送')
                return
            feedback = self.sensorless.statuses.get(motor)
            feedback_config = self.sensorless.configs.get(motor)
            if (feedback and feedback['source'] == 2) or (feedback_config and feedback_config.source == 2):
                self._on_error('纯无感请使用无感页明确方向和校准选项启动')
                return
            state = self._states.get(motor)
            if (not state or not state.get('_valid', False)
                    or time.perf_counter() - state['_received_at'] > 1.5):
                self._on_error('状态无效或过期，START未发送；先检查通信与状态')
                return
        names = {0: '停止', 1: '校准', 2: '对齐', 3: '启动', 4: '清轴故障', 5: '辨识'}
        self.commands.submit(protocol.CMD_MOTOR_ACTION,
                             protocol.payload_motor_action(motor, action),
                             label=names.get(action, '动作'), priority=action == protocol.ACTION_STOP)

    def _send_target(self, motor, mode, value):
        if not 0 <= motor < self.motor_count:
            return
        feedback = self.sensorless.statuses.get(motor)
        feedback_config = self.sensorless.configs.get(motor)
        source = 2 if ((feedback and feedback['source'] == 2) or
                       (feedback_config and feedback_config.source == 2)) else (feedback['source'] if feedback else 0)
        if source == 2 and mode not in (0, 2):
            self._on_error('纯无感仅支持电流/速度目标')
            return
        panel = self.control_tab.panels[motor]
        panel.set_target_context(panel._target_allowed, source, bool(feedback and feedback['flags'] & 64))
        error = panel.target_error(mode, value)
        if error:
            self._on_error(error + '；目标未发送')
            return
        allowed = (self._guard() and not self.sensorless.busy and
                   not self.impedance.busy and not self.current_impedance.busy and not self.runtime_gains.busy and
                   not self._ki_busy and
                   not (self.jobs.session and self.jobs.session.active) and
                   not (self.jobs.config and self.jobs.config['busy'])) if feedback and feedback['source'] == 2 and feedback['flags'] & 64 else self._write_guard()
        if allowed:
            self.commands.submit(protocol.CMD_SET_TARGET, protocol.payload_set_target(motor, mode, value),
                                 label='目标 %s=%.6g' % (protocol.MODE_NAMES.get(mode, str(mode)), value))

    def _send_telem_config(self, motor, mask, divider):
        self.subscriptions.request('scope',motor,mask,divider)

    def _request_view_telemetry(self,motor,mask,divider):
        self.subscriptions.request('view',motor,mask,divider)
        if mask and self._ready:
            self.param_transactions.read(motor,0x0108)

    def _on_subscription_result(self,owner,motor,mask,divider,ok,reason):
        if owner=='recording':
            self.recording.on_subscription_result(motor,mask,divider,ok,reason)
        elif owner in ('scope','view'):
            tab=self.scope_tab if owner=='scope' else self.motor_view_tab
            tab.telem_config_result(motor,mask,divider,ok,reason)

    def _request_recording_telemetry(self,motor,mask,divider):
        self.subscriptions.request('recording',motor,mask,divider)

    def _send_shared_telem_config(self,motor,mask,divider):
        if not self._guard():
            return None
        # No command exists yet: defer only this idempotent subscription until
        # the local window has room. Wire timeouts retain their existing policy.
        if len(self.commands.pending)>=self.commands.NORMAL_LIMIT:
            return TelemetrySubscriptions.DEFERRED
        return self.commands.submit(protocol.CMD_TELEM_CONFIG,
                             protocol.payload_telem_config(motor, mask, divider),
                             label='遥测 mask=0x%X /%d' % (mask, divider))

    def _send_text(self, line):
        if self._device_write_busy() or self._ki_busy:
            self._on_error('设备任务活动或结果未知，文本写入入口已锁定；STOP使用二进制按钮')
            return
        if not self.link.is_open:
            self._on_error('未连接，文本命令未发送')
            return
        tokens = line.split()
        if len(tokens) == 2 and tokens[0] in ('m0', 'm1') and tokens[1] == 'start':
            motor = int(tokens[0][1])
            if self.current_impedance.target_readback_required(motor):
                state = self._states.get(motor, {})
                if (not state.get('_valid') or time.perf_counter() - state.get('_received_at', 0.) > 1.5
                        or state.get('mode') == 5):
                    self._on_error('模式 5 启动需要重新应用完整目标并等待回读')
                    return
        for motor in range(self.motor_count): self._invalidate_start_proofs(motor)
        self._ki_motion_at = time.perf_counter()
        if self.link.send_text(line):
            self.console_tab.on_text('[TX文本/无序号] %s（排队不等于执行成功）\n' % line)

    def _send_diag(self, motor):
        if self._guard():
            self.commands.submit(protocol.CMD_GET_DIAG, protocol.payload_get_diag(motor), quiet=False)

    def _poll_status(self):
        if self.link.is_open and self._ready:
            haptics = self.live_tuning.haptics
            if (haptics.isVisible() and self._ki_supported(haptics.motor)
                    and time.perf_counter() - self._diagnostics.get(0, {}).get('_received_at', 0.) > .9):
                self.commands.submit(protocol.CMD_GET_DIAG, protocol.payload_get_diag(0), quiet=True)
            for motor in range(self.motor_count):
                self._request_capture_position(motor)
                self.commands.submit(protocol.CMD_GET_STATUS, protocol.payload_get_status(motor), quiet=True)
                if (self._states.get(motor, {}).get('mode') == 5 or
                    (self.live_tuning.isVisible() and self.live_tuning.current_motor() == motor
                     and self.live_tuning.mode_combo.currentData() in (100, 101, 102))):
                    self.current_impedance.read_status(motor)
                if (self.tabs.currentWidget() is self.motor_view_tab
                    and self.motor_view_tab.source_combo.currentData()=='live'
                    and self._states.get(motor,{}).get('mode')==4):
                    self.impedance.read_status(motor)

    def _on_command_event(self, event):
        self.comm_tab.on_command(event)
        phase, cmd = event['phase'], event['cmd']
        if phase == 'queued' and event['key'][0] == 'motion':
            self._ki_motion_at = event['queued_at']
            if (cmd == protocol.CMD_MOTOR_ACTION and event['payload'][1] == protocol.ACTION_STOP
                    and self._ki_busy):
                self.param_transactions.cancel('操作者请求 STOP；Ki 草稿未确认')
        if (cmd == protocol.CMD_MOTOR_ACTION and phase == 'queued' and len(event['payload']) == 2
                and event['payload'][1] != protocol.ACTION_START):
            motor = event['payload'][0]
            self.live_tuning.invalidate_target_confirmation(motor)
            if 0 <= motor < len(self.control_tab.panels):
                self.control_tab.panels[motor].target_confirmation.clear()
                self.control_tab.panels[motor].impedance.invalidate_confirmation()
                self.control_tab.panels[motor]._update_target_controls()
        if phase == 'queued' and cmd in (protocol.CMD_PARAM_SET, 0x0a, 0x10, 0x11, 0x12, 0x14, 0x16, 0x19):
            if cmd == protocol.CMD_PARAM_SET and event['payload'][1:3] == struct.pack('<H', KI):
                self.current_impedance.require_fresh_target_readback(range(self.motor_count))
            for motor in range(self.motor_count): self._invalidate_start_proofs(motor)
        if phase == 'queued' and cmd in (protocol.CMD_SET_TARGET, 0x1a, 0x1f):
            motor = event['payload'][0 if cmd == protocol.CMD_SET_TARGET else 12]
            self.live_tuning.invalidate_target_confirmation(motor, preserve_haptic_pending=cmd == 0x1f)
            if 0 <= motor < len(self.control_tab.panels):
                self.control_tab.panels[motor].target_confirmation.clear()
                self.control_tab.panels[motor].impedance.invalidate_confirmation()
        if not event['quiet']:
            text = 'M%s %s #%s：%s' % (event['motor'], event['label'], event['seq'], event['detail'])
            self.statusBar().showMessage(text, 6000)
            if phase in FINAL:
                self.console_tab.on_text('[命令] ' + text + '\n')
            if cmd in (protocol.CMD_MOTOR_ACTION, protocol.CMD_SET_TARGET):
                self.control_tab.show_command_message(event['motor'], text)
                self.live_tuning.show_command_message(event['motor'], text)
        if phase in FINAL and cmd == protocol.CMD_TELEM_CONFIG:
            motor, mask, divider = struct.unpack('<BIB', event['payload'])
            self.subscriptions.on_result(motor,mask,divider,phase=='ack',event['detail'])
        if cmd == protocol.CMD_SET_TARGET and len(event['payload']) == 6:
            motor, mode, value = struct.unpack('<BBf', event['payload'])
            if 0 <= motor < len(self.control_tab.panels) and mode in range(4):
                self.control_tab.panels[motor].note_target(mode, value, phase)
                self.live_tuning.note_target(motor, mode, value, phase)
        if phase in ('timeout', 'cancelled', 'send_failed'):
            active = self.param_transactions.active
            if active and event['seq'] is not None and active.get('seq') == event['seq']:
                self.param_transactions.cancel(event['detail'])
            if cmd == protocol.CMD_PING:
                self._set_badge(theme.badge_qss('warn'), '握手未确认')
            if phase == 'timeout' and event['sent_at'] is None:
                self.link.discard_pending()

    def _on_response(self, event):
        cmd, payload = event['response_cmd'], event['response_payload']
        try:
            if cmd == protocol.RSP_INFO:
                self._on_info(protocol.parse_info(payload))
            elif cmd == protocol.RSP_STATUS:
                state = protocol.parse_status(payload)
                state['_received_at'] = event['received_at']
                state['_requested_at'] = event.get('queued_at', event['received_at'])
                invalid = invalid_status_fields(state)
                state['_valid'] = not invalid
                self._states[state['motor']] = state
                if invalid:
                    self.commands.stats['invalid_status'] += 1
                    self.control_tab.invalidate_status(state['motor'])
                    self.live_tuning.invalidate_status(state['motor'])
                    self._on_error('M%d状态无效字段: %s；已禁用基于此状态的START' %
                                   (state['motor'], ', '.join(invalid)))
                else:
                    self.control_tab.update_status(state)
                    self.live_tuning.update_status(state)
                self.motor_view_tab.on_status(state)
                self._apply_job_lock()
                if invalid or state['faults'] or state['state'] in (1,2,4):
                    self._invalidate_start_proofs(state['motor'])
                self.live_tuning.haptics.accept_capture_status(state,event['seq'],event['generation'],
                    (self.jobs.caps or {}).get('boot'))
                self._request_capture_position(state['motor'])
            elif cmd==protocol.RSP_FEEDBACK_STATE:
                self.motor_view_tab.on_feedback(dict(protocol.decode(cmd,payload),_received_at=event['received_at']))
            elif cmd==protocol.RSP_IMPEDANCE:
                self.motor_view_tab.on_impedance(dict(protocol.decode(cmd,payload),_received_at=event['received_at']))
            elif cmd==protocol.RSP_CURRENT_IMPEDANCE:
                self.motor_view_tab.on_current_impedance(dict(protocol.decode(cmd,payload),_received_at=event['received_at']))
            elif cmd==protocol.RSP_TRANSPORT_STATS:
                value=protocol.decode(cmd,payload)
                if (event.get('generation')==self.commands.generation and self.jobs.caps
                    and value['boot']==self.jobs.caps['boot']):
                    previous=self._device_transport_stats
                    self._device_transport_stats=dict(value,generation=self.commands.generation,
                        received_at=event['received_at'])
                    if (previous and previous.get('generation')==self.commands.generation
                        and previous['boot']==value['boot'] and previous['backend']==value['backend']
                        and 0<(value['usb_reset_count']-previous['usb_reset_count'])&0xffffffff<0x80000000):
                        self.subscriptions.invalidate_applied()
            elif cmd == protocol.RSP_DIAG:
                diag = protocol.parse_diag(payload)
                diag['_received_at'] = event['received_at']
                self._diagnostics[diag['motor']] = diag
                self.diag_tab.on_diag(diag)
                if diag['motor'] == 0:
                    self.live_tuning.haptics.refresh()
            elif cmd == protocol.RSP_PARAM_VALUE:
                motor, pid, value = protocol.parse_param_value(payload)
                self.param_transactions.on_value(event['seq'], motor, pid, value)
            elif cmd == protocol.RSP_CONFIG:
                self.param_transactions.on_revision(event['seq'], protocol.decode(cmd, payload))
            elif cmd in (protocol.RSP_ACK, protocol.RSP_NAK):
                self.param_transactions.on_ack(payload[0], cmd == protocol.RSP_ACK, payload[1])
                if cmd == protocol.RSP_ACK and event['cmd'] in (protocol.CMD_MOTOR_ACTION, protocol.CMD_SET_TARGET):
                    QTimer.singleShot(30, self._poll_status)
        except (ValueError, KeyError, IndexError, struct.error) as exc:
            self._on_error('回复结构异常: %s' % exc)

    def _sync_render_page(self,*_):
        current=self.tabs.currentWidget()
        scope_active=current is self.scope_tab
        self.tabs.setSizePolicy(QSizePolicy.Ignored if scope_active else QSizePolicy.Preferred,
                                QSizePolicy.Expanding)
        self.port_combo.setMinimumWidth(150 if scope_active else 270)
        self.app_title.setVisible(not scope_active)
        self.info_label.setVisible(not scope_active)
        self.scope_tab.set_render_active(scope_active)
        self.motor_view_tab.set_render_active(current is self.motor_view_tab)

    def _pump_view(self):
        for kind, value in self.link.drain_console(limit=256):
            if kind == 'text':
                self.console_tab.on_text(value)
            else:
                self.console_tab.on_raw(value)
        deadline=time.perf_counter()+.004
        for _ in range(8):
            samples=[sample for sample in self.link.drain_telemetry(limit=256)
                     if sample.get('generation')==self.link.generation]
            if samples:
                self.scope_tab.on_telemetry_batch(samples)
                self.capture_tab.on_telemetry_batch(samples)
                self.motor_view_tab.on_telemetry_batch(samples)
            if len(samples)<256 or time.perf_counter()>=deadline: break

    def _update_health(self):
        now=time.perf_counter()
        caps=self.jobs.caps
        if self.link.is_open and self._ready and caps and caps['feature_bits']&CAP_TRANSPORT_STATS and now-self._last_transport_poll>=1.0:
            self._last_transport_poll=now
            self.commands.submit(protocol.CMD_GET_TRANSPORT_STATS,struct.pack('<I',caps['boot']),quiet=True)
        self.comm_tab.update_health(self.link.metrics_snapshot(), self.commands.snapshot(),
                                    connected=self.link.is_open, ready=self._ready,
                                    firmware=self._info, states=self._states,
                                    diagnostics=self._diagnostics,
                                    capture=self.recording.snapshot(),
                                    device_transport=self._device_transport_stats,
                                    rendering=self.scope_tab.performance_snapshot(),
                                    sensorless=dict(statuses=self.sensorless.statuses,
                                        configurations={str(axis): value.to_dict() for axis,value in self.sensorless.configs.items()},
                                        receipt=self.sensorless.receipt, notice=self.sensorless.notice,
                                        pending_transaction=self.sensorless.txn))
        self.control_tab.mark_stale(time.perf_counter())
        self.live_tuning.mark_stale(time.perf_counter())
        self.diag_tab.update_freshness()

    def closeEvent(self, event):
        self._closing = True
        self._ready = False
        self._set_operational(False)
        self.commands.end_session('窗口关闭；在途动作结果未确认')
        self.param_transactions.cancel('窗口关闭')
        self.sensorless.timer.stop()
        self.impedance.timer.stop()
        self.current_impedance.timer.stop()
        self.runtime_gains.timer.stop()
        view_done=self.motor_view_tab.shutdown()
        port_done = self.link.close(timeout_ms=0)
        capture_done = self.capture_tab.close_recording(timeout=0)
        if not port_done or not capture_done or not view_done:
            event.ignore()
            self.statusBar().showMessage('正在结束收发并排空记录队列；请勿强制结束进程')
            QTimer.singleShot(100, self.close)
            return
        capture = self.capture_tab.recorder.snapshot()
        if (capture.get('error') or capture.get('dropped', 0)) and not self._close_warning_shown:
            self._close_warning_shown = True
            QMessageBox.warning(self, '记录不完整',
                                '记录有丢样或写盘错误，不能视为完整保存。\n路径: %s\n丢样: %s\n错误: %s' %
                                (capture.get('path', ''), capture.get('dropped', 0), capture.get('error', '')))
        self.view_timer.stop()
        self.poll_timer.stop()
        self.health_timer.stop()
        super().closeEvent(event)


def main():
    self_test = sys.argv[1:] == ['--self-test']
    app = QApplication(sys.argv[:1] if self_test else sys.argv)
    theme.apply(app)
    window = MainWindow()
    window.show()
    if self_test:
        QTimer.singleShot(0, window.close)
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
