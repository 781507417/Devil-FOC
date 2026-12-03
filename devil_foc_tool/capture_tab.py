"""Detailed recording configuration and a throttled, preview-only display.

on_telemetry_batch is preview-only: do NOT enqueue there (would duplicate rows).
With a shared session, recording uses its fixed selected axis/channel profile.
The optional standalone recorder retains the legacy local-file behavior.
"""
from collections import OrderedDict
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import (QFrame, QVBoxLayout, QHBoxLayout, QLabel, QPushButton,
                             QLineEdit, QFileDialog, QPlainTextEdit, QSpinBox,
                             QCheckBox, QGridLayout, QGroupBox)
from capture import CaptureRecorder
from recording_panel import RecordingPanel
import protocol


class CaptureTab(QFrame):
    def __init__(self, parent=None, recorder=None, session=None):
        super().__init__(parent)
        self.session = session
        self.recorder = session.recorder if session is not None else (recorder or CaptureRecorder())
        self._connected = False
        self._preview = OrderedDict()
        self._preview_seen = 0
        self._preview_skipped = 0
        layout = QVBoxLayout(self)
        intro = QLabel('连续记录使用独立订阅；预览按100ms节流，不代表完整记录。队列满会丢样，请观察计数。'
                       if session is not None else '后台CSV记录所有轴；预览按100ms节流，不代表完整记录。')
        intro.setWordWrap(True)
        layout.addWidget(intro)
        if session is not None:
            self._build_recording_controls(layout)
        else:
            self._build_legacy_controls(layout)
        row = QHBoxLayout()
        row.addWidget(QLabel('预览轴（-1全部，仅影响显示）'))
        self.motor_filter = QSpinBox()
        self.motor_filter.setRange(-1, 255)
        self.motor_filter.setValue(-1)
        row.addWidget(self.motor_filter)
        clear = QPushButton('清空预览')
        clear.clicked.connect(self._clear)
        row.addWidget(clear)
        row.addStretch()
        layout.addLayout(row)
        self.preview = QPlainTextEdit()
        self.preview.setReadOnly(True)
        self.preview.setMaximumBlockCount(500)
        layout.addWidget(self.preview, 1)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._refresh)
        self._timer.start(100)
        self._refresh()

    def _build_recording_controls(self, layout):
        self.config_group = QGroupBox('记录配置（开始后固定）')
        grid = QGridLayout(self.config_group)
        self.axis_boxes = {}
        for motor in range(2):
            box = QCheckBox('轴 M%d' % motor)
            box.setChecked(True)
            grid.addWidget(box, 0, motor)
            self.axis_boxes[motor] = box
        grid.addWidget(QLabel('请求分频'), 0, 2)
        self.divider_spin = QSpinBox()
        self.divider_spin.setRange(1, 255)
        self.divider_spin.setValue(10)
        grid.addWidget(self.divider_spin, 0, 3)
        self.channel_boxes = {}
        for index, (bit, key, name, unit) in enumerate(protocol.TELEM_CHANNELS):
            box = QCheckBox('%s (%s)' % (name, unit) if unit else name)
            box.setChecked(True)
            grid.addWidget(box, index // 4 + 1, index % 4)
            self.channel_boxes[bit] = box
        layout.addWidget(self.config_group)
        self._motor_count = 1
        self.apply_motor_count(1)
        self.recording_panel = RecordingPanel(self.session, self.recording_config, self)
        layout.addWidget(self.recording_panel)
        for name in ('path_edit', 'choose_btn', 'start_btn', 'stop_btn', 'status_label'):
            setattr(self, name, getattr(self.recording_panel, name))
        self.session.changed.connect(self._session_changed)
        self._session_changed(self.session.snapshot())

    def recording_config(self):
        mask = sum(1 << bit for bit, box in self.channel_boxes.items() if box.isChecked())
        return {motor: (mask, self.divider_spin.value())
                for motor, box in self.axis_boxes.items()
                if motor < self._motor_count and box.isChecked()}

    def apply_motor_count(self, count):
        self._motor_count = max(1, min(2, int(count)))
        if self.session is not None:
            for motor, box in self.axis_boxes.items():
                box.setVisible(motor < self._motor_count)

    def _session_changed(self, status):
        active = status['alive'] or status['state'] in ('waiting', 'recording', 'stopping')
        self.config_group.setEnabled(not active)

    def _build_legacy_controls(self, layout):
        row = QHBoxLayout()
        self.path_edit = QLineEdit()
        self.path_edit.setPlaceholderText('选择新的CSV文件（禁止静默覆盖）')
        row.addWidget(self.path_edit, 1)
        self.choose_btn = QPushButton('选择文件')
        self.choose_btn.clicked.connect(self._choose)
        row.addWidget(self.choose_btn)
        self.start_btn = QPushButton('开始记录')
        self.start_btn.clicked.connect(self._start)
        row.addWidget(self.start_btn)
        self.stop_btn = QPushButton('停止记录（不停止设备流）')
        self.stop_btn.clicked.connect(lambda: self.close_recording(0))
        row.addWidget(self.stop_btn)
        layout.addLayout(row)
        self.status_label = QLabel('未记录')
        layout.addWidget(self.status_label)

    def _choose(self):
        path, _ = QFileDialog.getSaveFileName(self, '选择新记录文件', '', 'CSV (*.csv)')
        if path:
            self.path_edit.setText(path)

    def _start(self):
        if self.session is not None:
            self.recording_panel._start()
            return
        if not self._connected:
            return
        if not self.path_edit.text().strip():
            self.status_label.setText('请选择新的CSV路径')
            return
        self.recorder.start(self.path_edit.text().strip())
        self._refresh()

    def set_connected(self, connected):
        self._connected = bool(connected)
        if self.session is not None:
            self.session.set_connected(connected)
        elif not connected:
            self.close_recording(0)
        self._refresh()

    def close_recording(self, timeout=2.0):
        done = (self.session.stop(timeout) if self.session is not None else self.recorder.stop(timeout))
        self._refresh()
        return done

    def on_telemetry_batch(self, samples):
        for sample in samples:
            motor = sample.get('motor')
            if not isinstance(motor, int) or not 0 <= motor <= 255:
                continue
            self._preview_seen += 1
            if motor in self._preview:
                self._preview_skipped += 1
            self._preview[motor] = dict(sample)
            self._preview.move_to_end(motor)
            if len(self._preview) > 32:
                self._preview.popitem(last=False)
                self._preview_skipped += 1

    def _clear(self):
        self._preview.clear()
        self._preview_seen = self._preview_skipped = 0
        self.preview.clear()

    def _refresh(self):
        if self.session is None:
            self._refresh_legacy_status()
        selected = self.motor_filter.value()
        lines = []
        while self._preview:
            motor, sample = self._preview.popitem(last=False)
            if selected >= 0 and motor != selected:
                continue
            lines.append('M%d seq=%s rx=%s mask=%s Iq=%s speed=%s vbus=%s' %
                         (motor, sample.get('sample_seq', '-'), sample.get('rx_monotonic', '-'),
                          sample.get('mask', '-'), sample.get('iq_a', '-'),
                          sample.get('speed', '-'), sample.get('vbus', '-')))
        if lines:
            self.preview.appendPlainText('\n'.join(lines))

    def _refresh_legacy_status(self):
        status = self.recorder.snapshot()
        self.start_btn.setEnabled(self._connected and not status['alive'])
        self.stop_btn.setEnabled(status['alive'])
        self.path_edit.setEnabled(not status['alive'])
        self.choose_btn.setEnabled(not status['alive'])
        self.status_label.setText(
            '%s | 接收 %d / 写入 %d / 丢样 %d / 队列 %d/%d | 预览省略 %d | %s' %
            (status['state'], status['accepted'], status['written'], status['dropped'],
             status['queued'], status['capacity'], self._preview_skipped,
             status['error'] or 'flush不是fsync；异常断电可能丢失缓存数据'))
