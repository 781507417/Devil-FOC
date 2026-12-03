# -*- coding: utf-8 -*-
"""Bounded, plain-text console; UI appends are batched every 100 ms."""
import time
from collections import deque
from PyQt5.QtCore import pyqtSignal, QTimer
from PyQt5.QtWidgets import (QFrame, QVBoxLayout, QHBoxLayout, QPlainTextEdit,
                             QLineEdit, QPushButton, QCheckBox, QLabel, QFileDialog)

QUICK_COMMANDS = [('help', 'help'), ('状态', 'm0 status'), ('校准', 'm0 calibrate'),
                  ('对齐', 'm0 align'), ('启动', 'm0 start'), ('停止', 'm0 stop')]
MAX_LINES = 2000
MAX_PENDING = 1000
MAX_LINE_CHARS = 1024
FLUSH_LINES = 200


class ConsoleTab(QFrame):
    text_submitted = pyqtSignal(str)
    raw_enabled_changed = pyqtSignal(bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._motor_count = 1
        self._hex_mode = False
        self._hex_pending = b''
        self._pending = deque(maxlen=MAX_PENDING)
        self._history = deque(maxlen=MAX_LINES)
        self._dropped = 0
        self._truncated = 0
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 4, 0, 0)
        bar = QHBoxLayout()
        bar.addWidget(QLabel('文本命令'))
        self.quick_bar = QHBoxLayout()
        bar.addLayout(self.quick_bar)
        self._rebuild_quick()
        bar.addStretch()
        self.hex_check = QCheckBox('显示原始字节 (HEX)')
        self.hex_check.toggled.connect(self._set_hex_mode)
        bar.addWidget(self.hex_check)
        layout.addLayout(bar)
        bar = QHBoxLayout()
        self.pause_check = QCheckBox('暂停显示（仍保留有界历史）')
        self.pause_check.toggled.connect(lambda checked: None if checked else self._rebuild_display())
        bar.addWidget(self.pause_check)
        self.filter_edit = QLineEdit()
        self.filter_edit.setPlaceholderText('显示筛选（不影响设备）')
        self.filter_edit.textChanged.connect(self._rebuild_display)
        bar.addWidget(self.filter_edit)
        self.btn_clear = QPushButton('清空')
        self.btn_clear.clicked.connect(self.clear)
        bar.addWidget(self.btn_clear)
        self.btn_save = QPushButton('保存可见日志')
        self.btn_save.clicked.connect(self._save)
        bar.addWidget(self.btn_save)
        layout.addLayout(bar)
        self.log = QPlainTextEdit()
        self.log.setObjectName('Log')
        self.log.setReadOnly(True)
        self.log.setLineWrapMode(QPlainTextEdit.NoWrap)
        self.log.setMaximumBlockCount(MAX_LINES)
        layout.addWidget(self.log, 1)
        self.stats_label = QLabel('')
        layout.addWidget(self.stats_label)
        bar = QHBoxLayout()
        self.input = QLineEdit()
        self.input.setPlaceholderText('输入文本命令；运行命令会驱动电机，请核验安全条件')
        self.input.returnPressed.connect(self._submit)
        self.btn_send = QPushButton('发送')
        self.btn_send.setObjectName('Primary')
        self.btn_send.clicked.connect(self._submit)
        bar.addWidget(self.input, 1)
        bar.addWidget(self.btn_send)
        layout.addLayout(bar)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.flush_pending)
        self._timer.start(100)

    def _set_hex_mode(self, checked):
        self._hex_mode = bool(checked)
        self._hex_pending = b''
        self.raw_enabled_changed.emit(self._hex_mode)

    def apply_motor_count(self, count):
        count = max(1, int(count))
        if count != self._motor_count:
            self._motor_count = count
            self._rebuild_quick()

    def _rebuild_quick(self):
        while self.quick_bar.count():
            item = self.quick_bar.takeAt(0)
            if item.widget() is not None:
                item.widget().deleteLater()
        commands = list(QUICK_COMMANDS)
        if self._motor_count > 1:
            commands += [('M1 状态', 'm1 status'), ('M1 启动', 'm1 start'), ('M1 停止', 'm1 stop')]
        for caption, command in commands:
            button = QPushButton(caption)
            button.setObjectName('Ghost')
            button.clicked.connect(lambda _checked=False, cmd=command: self._send_quick(cmd))
            self.quick_bar.addWidget(button)

    def _send_quick(self, command):
        self.append_text('>> %s' % command)
        self.text_submitted.emit(command)

    def _submit(self):
        text = self.input.text().strip()
        if text:
            self._send_quick(text)
            self.input.clear()

    def append_text(self, text, color='#E2E8F0'):
        # color accepted for API compatibility; never interpolate it as HTML.
        text = str(text)
        if len(text) > 65536:
            self._truncated += len(text) - 65536
            text = text[-65536:]
        stamp = time.strftime('%H:%M:%S')
        for line in text.splitlines() or ['']:
            if len(line) > MAX_LINE_CHARS:
                self._truncated += len(line) - MAX_LINE_CHARS
                line = line[:MAX_LINE_CHARS] + ' …[截断]'
            if len(self._pending) == MAX_PENDING:
                self._dropped += 1
            self._pending.append('%s %s' % (stamp, line))

    def append_text_batch(self, texts):
        for text in texts:
            self.append_text(text)

    def on_text(self, text):
        self.append_text(text.strip('\r\n'))

    def on_raw(self, data):
        if not self._hex_mode:
            return
        if len(data) > 4096:
            self._truncated += len(data) - 4096
        data = data[:4096]
        for i in range(0, len(data), 32):
            self.append_text('RX ' + ' '.join('%02X' % value for value in data[i:i + 32]))

    def flush_pending(self):
        batch = []
        for _ in range(min(FLUSH_LINES, len(self._pending))):
            line = self._pending.popleft()
            self._history.append(line)
            batch.append(line)
        if not self.pause_check.isChecked():
            needle = self.filter_edit.text().casefold()
            visible = [line for line in batch if needle in line.casefold()]
            if visible:
                scroll = self.log.verticalScrollBar()
                follow = scroll.value() >= scroll.maximum() - 2
                self.log.appendPlainText('\n'.join(visible))
                if follow:
                    self.log.ensureCursorVisible()
        self.stats_label.setText('历史 %d/%d | 待显 %d/%d | 队列丢行 %d | 截断字符/字节 %d' %
                                 (len(self._history), MAX_LINES, len(self._pending), MAX_PENDING,
                                  self._dropped, self._truncated))

    def _rebuild_display(self, *_):
        if self.pause_check.isChecked():
            return
        needle = self.filter_edit.text().casefold()
        self.log.setPlainText('\n'.join(line for line in self._history if needle in line.casefold()))

    def clear(self):
        self._pending.clear()
        self._history.clear()
        self._dropped = self._truncated = 0
        self.log.clear()
        self.flush_pending()

    def _save(self):
        path, _ = QFileDialog.getSaveFileName(self, '保存当前可见日志（新文件）', '', 'Text (*.txt)')
        if not path:
            return
        try:
            with open(path, 'x', encoding='utf-8') as stream:
                stream.write(self.log.toPlainText())
        except (OSError, ValueError) as exc:
            self.stats_label.setText('保存失败（未覆盖已有文件）: %s' % exc)
