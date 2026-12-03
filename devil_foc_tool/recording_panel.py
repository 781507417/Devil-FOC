"""Reusable recording controls, driven by one independent RecordingSession."""
from datetime import datetime
from pathlib import Path

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (QFrame, QVBoxLayout, QHBoxLayout, QLabel,
                             QPushButton, QLineEdit, QFileDialog,
                             QToolButton, QSizePolicy)
import protocol


def suggested_recording_path(previous=None):
    previous = Path(previous) if previous else Path.cwd() / 'recording.csv'
    base = previous.parent / ('recording_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    path = base.with_suffix('.csv')
    sequence = 1
    while path.exists():
        path = base.with_name(base.name + '_%02d' % sequence).with_suffix('.csv')
        sequence += 1
    return str(path)


class RecordingPanel(QFrame):
    def __init__(self, session, config_provider=None, parent=None, compact=False):
        super().__init__(parent)
        self.session = session
        self.config_provider = config_provider
        self.compact = bool(compact)
        self._was_active = False
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        row = QHBoxLayout()
        self.path_edit = QLineEdit(suggested_recording_path())
        self.path_edit.setPlaceholderText('新的CSV文件路径（独占创建）')
        self.path_edit.setMinimumWidth(80)
        row.addWidget(self.path_edit, 1)
        self.choose_btn = QPushButton('选择文件')
        self.choose_btn.clicked.connect(self._choose)
        row.addWidget(self.choose_btn)
        path_row = row
        row = QHBoxLayout()
        if self.compact:
            row.addWidget(QLabel('连续记录'))
        self.start_btn = QPushButton('开始连续记录')
        self.start_btn.clicked.connect(self._start)
        row.addWidget(self.start_btn)
        self.stop_btn = QPushButton('停止记录')
        self.stop_btn.clicked.connect(lambda: self.session.stop(0))
        row.addWidget(self.stop_btn)
        self.elapsed_label = QLabel('00:00:00')
        row.addWidget(self.elapsed_label)
        self.status_label = QLabel()
        self.status_label.setWordWrap(True)
        self.profile_label = QLabel('开始后固定轴与采集通道；隐藏/冻结/停止波形不停止记录。')
        self.profile_label.setWordWrap(True)
        self.error_label = QLabel()
        self.error_label.setWordWrap(True)
        if self.compact:
            self.start_btn.setText('开始')
            self.stop_btn.setText('停止')
            self.status_label.setWordWrap(False)
            self.status_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
            row.addWidget(self.status_label, 1)
            self.file_btn = QToolButton()
            self.file_btn.setText('文件/路径')
            self.file_btn.setCheckable(True)
            self.file_btn.setArrowType(Qt.RightArrow)
            self.file_btn.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
            row.addWidget(self.file_btn)
            layout.addLayout(row)
            self.file_details = QFrame()
            detail_layout = QVBoxLayout(self.file_details)
            detail_layout.setContentsMargins(0, 0, 0, 0)
            detail_layout.addLayout(path_row)
            detail_layout.addWidget(self.profile_label)
            layout.addWidget(self.file_details)
            self.file_details.hide()
            self.file_btn.toggled.connect(self._show_file_details)
            layout.addWidget(self.error_label)
        else:
            row.addStretch()
            layout.addLayout(path_row)
            layout.addLayout(row)
            layout.addWidget(self.status_label)
            layout.addWidget(self.profile_label)
        self.error_label.hide()
        session.changed.connect(self._refresh)
        self._refresh(session.snapshot())

    def _show_file_details(self, visible):
        self.file_details.setVisible(visible)
        self.file_btn.setArrowType(Qt.DownArrow if visible else Qt.RightArrow)

    def _choose(self):
        path, _ = QFileDialog.getSaveFileName(
            self, '选择新的记录文件', self.path_edit.text(), 'CSV (*.csv)')
        if path:
            self.path_edit.setText(path)

    def _start(self):
        configs = self.config_provider() if self.config_provider is not None else {}
        self.session.start(self.path_edit.text().strip(), configs)

    def _refresh(self, status):
        active = status['alive'] or status['state'] in ('waiting', 'recording', 'stopping')
        self.start_btn.setEnabled(status['connected'] and not active)
        self.stop_btn.setEnabled(active)
        if self.compact:
            self.start_btn.setVisible(not active)
            self.stop_btn.setVisible(active)
        self.path_edit.setEnabled(not active)
        self.choose_btn.setEnabled(not active)
        if active and status['path']:
            self.path_edit.setText(status['path'])
        elif self._was_active and status['path']:
            self.path_edit.setText(suggested_recording_path(status['path']))
        self._was_active = active
        seconds = int(status['elapsed_s'])
        self.elapsed_label.setText('%02d:%02d:%02d' % (seconds // 3600, seconds // 60 % 60, seconds % 60))
        names = {'idle': '未记录', 'waiting': '准备：等待全部轴确认',
                 'recording': '正在记录', 'stopping': '正在排空并关闭文件',
                 'stopped': '记录完成', 'error': '记录错误'}
        state_text = names.get(status['state'], status['state'])
        if status.get('pending_removals'):
            axes = '、'.join('M%d' % motor for motor in status['pending_removals'])
            if status['state'] == 'stopped':
                state_text = '文件已关闭'
            state_text += '；%s订阅取消等待确认' % axes
        text = '%s | 接受 %d / 写入 %d / 丢样 %d / 过滤 %d | 队列 %d/%d' % (
            state_text, status['accepted'], status['written'],
            status['dropped'], status['filtered'], status['queued'], status['capacity'])
        if status['error']:
            text += '\n' + status['error']
        if status['path']:
            text += '\n文件：' + status['path']
        self.status_label.setToolTip(text)
        self.path_edit.setToolTip(self.path_edit.text())
        if self.compact:
            self.status_label.setText('%s · 写入 %d · 丢样 %d' % (
                state_text, status['written'], status['dropped']))
            self.file_btn.setToolTip('文件：' + (status['path'] or self.path_edit.text()))
            self.error_label.setText(status['error'])
            self.error_label.setVisible(bool(status['error']))
        else:
            self.status_label.setText(text)
        if status['configs']:
            profiles = ' / '.join('M%d · %d通道 · 请求约%.1f Hz' %
                                 (motor, mask.bit_count(), 1000.0 / divider)
                                 for motor, (mask, divider) in status['configs'].items())
            self.profile_label.setText(profiles + '\n保存该范围内全部原始样本；共享订阅可能提高实际采样率。')
            self.profile_label.setToolTip('\n'.join(
                'M%d：%s' % (motor, '、'.join(name for bit, key, name, unit in protocol.TELEM_CHANNELS
                                            if mask & (1 << bit)))
                for motor, (mask, divider) in status['configs'].items()))
        if self.compact:
            detail = self.profile_label.text() + '\n' + self.profile_label.toolTip()
            self.status_label.setToolTip(text + '\n' + detail)
            self.setToolTip(detail)
