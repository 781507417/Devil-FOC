# -*- coding: utf-8 -*-
"""诊断页：板级故障位、ISR 预算、驱动器寄存器、ident 结果与电流采样链状态。

对应固件 MOTOR_CMD_GET_DIAG (0x08) / MOTOR_RSP_DIAG (0x87)。
"""
from PyQt5.QtCore import pyqtSignal, QTimer
from PyQt5.QtWidgets import (
    QFrame, QVBoxLayout, QHBoxLayout, QGridLayout, QLabel, QComboBox,
    QPushButton, QCheckBox, QMessageBox,
)

import time
import protocol
import theme
from diagnostics import explain_diag

# ADC 满量程：零偏必须落在 10%~90% 窗口内（foc 校准要求）
_ADC_FULL = 4095.0


def _offset_window_text(offset):
    """零偏在满量程中的百分比与窗口判定。"""
    percent = offset / _ADC_FULL * 100.0
    ok = 10.0 <= percent <= 90.0
    return '%.1f%% %s' % (percent, '✓' if ok else '✗ 超出 10%~90% 窗口')


class DiagTab(QFrame):
    diag_requested = pyqtSignal(int)          # motor
    action_requested = pyqtSignal(int, int)
    clear_fault_requested = pyqtSignal(int)   # motor (ACTION_CLEAR 转发)

    def __init__(self, motor_count=2, parent=None):
        super().__init__(parent)
        self._motor_count = max(1, motor_count)
        self._connected = False
        self._identify_supported = False

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 4, 0, 0)
        layout.setSpacing(10)

        bar = QHBoxLayout()
        bar.setSpacing(8)
        bar.addWidget(QLabel('电机'))
        self.motor_combo = QComboBox()
        for m in range(self._motor_count):
            self.motor_combo.addItem('M%d' % m, m)
        bar.addWidget(self.motor_combo)

        self.btn_refresh = QPushButton('立即刷新')
        self.btn_refresh.clicked.connect(self._request)
        bar.addWidget(self.btn_refresh)
        self.auto_check = QCheckBox('自动刷新 (2 s)')
        self.auto_check.toggled.connect(self._on_auto)
        bar.addWidget(self.auto_check)
        self.btn_identify = QPushButton('辨识 M0（会转动）')
        self.btn_identify.setEnabled(False)
        self.btn_identify.clicked.connect(self._identify)
        bar.addWidget(self.btn_identify)
        self.btn_stop_identify = QPushButton('停止 M0 辨识')
        self.btn_stop_identify.setEnabled(False)
        self.btn_stop_identify.clicked.connect(lambda: self.action_requested.emit(0, protocol.ACTION_STOP))
        bar.addWidget(self.btn_stop_identify)
        self.motor_combo.currentIndexChanged.connect(self._update_identify_enabled)
        bar.addStretch(1)
        hint = QLabel('刷新为只读；辨识会转动且改变标定；ACK 不代表完成')
        hint.setObjectName('Muted')
        bar.addWidget(hint)
        layout.addLayout(bar)

        self._timer = QTimer(self)
        self._timer.setInterval(2000)
        self._timer.timeout.connect(self._request)

        body = QHBoxLayout()
        body.setSpacing(14)

        # ---- 左卡：板级与 ISR ----
        board_card = QFrame()
        board_card.setObjectName('Card')
        board_card.setMinimumWidth(330)
        board_lay = QVBoxLayout(board_card)
        board_lay.setContentsMargins(14, 12, 14, 12)
        title = QLabel('板级与 ISR')
        title.setObjectName('CardTitle')
        board_lay.addWidget(title)
        self.board_rows = {}
        board_defs = [
            ('board_fault', '板级故障锁存'),
            ('isr', 'ISR 峰值 / 稳态'),
            ('samples', '采样批数'),
            ('driver', 'DRV8301 寄存器'),
        ]
        grid = QGridLayout()
        grid.setHorizontalSpacing(16)
        grid.setVerticalSpacing(6)
        for index, (key, name) in enumerate(board_defs):
            caption = QLabel(name)
            caption.setObjectName('Caption')
            value = QLabel('-')
            value.setObjectName('SmallValue')
            value.setWordWrap(True)
            grid.addWidget(caption, index, 0)
            grid.addWidget(value, index, 1)
            self.board_rows[key] = value
        board_lay.addLayout(grid)
        board_lay.addStretch(1)
        note = QLabel('稳态峰值持续超过约 4000 周期(≈24 µs @168 MHz)即接近预算上限')
        note.setObjectName('Caption')
        note.setWordWrap(True)
        board_lay.addWidget(note)
        body.addWidget(board_card)

        # ---- 中卡：ident 与电角度 ----
        ident_card = QFrame()
        ident_card.setObjectName('Card')
        ident_card.setMinimumWidth(300)
        ident_lay = QVBoxLayout(ident_card)
        ident_lay.setContentsMargins(14, 12, 14, 12)
        title2 = QLabel('极对数辨识 / 电角度零位')
        title2.setObjectName('CardTitle')
        ident_lay.addWidget(title2)
        self.ident_rows = {}
        ident_defs = [
            ('ident_state', '辨识状态'),
            ('ident_pp', '辨识极对数'),
            ('ident_off', '辨识零位'),
            ('elec_off', '当前电角度零位'),
        ]
        grid2 = QGridLayout()
        grid2.setHorizontalSpacing(16)
        grid2.setVerticalSpacing(6)
        for index, (key, name) in enumerate(ident_defs):
            caption = QLabel(name)
            caption.setObjectName('Caption')
            value = QLabel('-')
            value.setObjectName('SmallValue')
            grid2.addWidget(caption, index, 0)
            grid2.addWidget(value, index, 1)
            self.ident_rows[key] = value
        ident_lay.addLayout(grid2)
        ident_lay.addStretch(1)
        note2 = QLabel('辨识需电机可自由转动、已校准、全部轴停止；'
                       '中止原因 1 母线 2 使能 3 过流 4 转子未跟随 5 用户停止')
        note2.setObjectName('Caption')
        note2.setWordWrap(True)
        ident_lay.addWidget(note2)
        body.addWidget(ident_card)

        # ---- 右卡：电流采样链 ----
        curr_card = QFrame()
        curr_card.setObjectName('Card')
        curr_card.setMinimumWidth(330)
        curr_lay = QVBoxLayout(curr_card)
        curr_lay.setContentsMargins(14, 12, 14, 12)
        title3 = QLabel('电流采样链 (B/C 相)')
        title3.setObjectName('CardTitle')
        curr_lay.addWidget(title3)
        self.curr_rows = {}
        curr_defs = [
            ('offset_b', '零偏 B'),
            ('offset_c', '零偏 C'),
            ('raw_b', '原始码 B'),
            ('raw_c', '原始码 C'),
            ('diff_b', '偏差 B (raw-off)'),
            ('diff_c', '偏差 C (raw-off)'),
        ]
        grid3 = QGridLayout()
        grid3.setHorizontalSpacing(16)
        grid3.setVerticalSpacing(6)
        for index, (key, name) in enumerate(curr_defs):
            caption = QLabel(name)
            caption.setObjectName('Caption')
            value = QLabel('-')
            value.setObjectName('SmallValue')
            grid3.addWidget(caption, index, 0)
            grid3.addWidget(value, index, 1)
            self.curr_rows[key] = value
        curr_lay.addLayout(grid3)
        curr_lay.addStretch(1)
        note3 = QLabel('输出禁用且采样稳定时应检查 raw 与 off 的差；偏离不直接证明接线故障。'
                       '零偏窗口不满足时 foc 校准会拒绝。采样比例仍需独立实测。')
        note3.setObjectName('Caption')
        note3.setWordWrap(True)
        curr_lay.addWidget(note3)
        body.addWidget(curr_card)

        layout.addLayout(body, 1)
        self._received_at = None
        self.freshness_label = QLabel('尚无当前轴诊断快照')
        layout.addWidget(self.freshness_label)
        self.advice_label = QLabel('诊断仅作排查提示，不自动清故障、标定或启动。')
        self.advice_label.setWordWrap(True)
        layout.addWidget(self.advice_label)
        self.motor_combo.currentIndexChanged.connect(self._on_motor_changed)

    def _on_motor_changed(self, _index):
        self._received_at = None
        for rows in (self.board_rows, self.ident_rows, self.curr_rows):
            for value in rows.values():
                value.setText('-')
        self.freshness_label.setText('尚无当前轴诊断快照')
        self.advice_label.setText('等待当前轴数据；不沿用其他轴的诊断。')
        if self._connected:
            self._request()

    def update_freshness(self, now=None):
        if self._received_at is not None:
            age = max(0, (time.perf_counter() if now is None else now) - self._received_at)
            self.freshness_label.setText('快照距今 %.1f s%s；不是连续故障监视器' %
                                         (age, '（旧快照）' if age > 3 or not self._connected else ''))

    # ---------- 数据 ----------
    def current_motor(self):
        return self.motor_combo.currentData() or 0

    def _request(self):
        self.diag_requested.emit(self.current_motor())

    def _on_auto(self, checked):
        if checked:
            self._request()
            self._timer.start()
        else:
            self._timer.stop()

    def on_diag(self, d):
        if d.get('motor') != self.current_motor():
            return
        self._received_at = d.get('_received_at', time.perf_counter())
        self.advice_label.setText('\n'.join(explain_diag(d)))
        self.update_freshness()
        self.board_rows['board_fault'].setText(
            protocol.board_fault_text(d['board_fault']))
        self.board_rows['isr'].setText('%d / %d cycles'
                                       % (d['isr_max_cycles'],
                                          d['isr_max_steady']))
        self.board_rows['samples'].setText('%d' % d['sample_count'])
        self.board_rows['driver'].setText('%04X / %04X'
                                          % (d['driver_status1'],
                                             d['driver_status2']))
        state = protocol.IDENT_STATE_NAMES.get(d['ident_state'], '?')
        if d['ident_state'] in (2, 3):
            state += ' · %s' % protocol.IDENT_REASON_NAMES.get(
                d['ident_reason'], '?')
        self.ident_rows['ident_state'].setText(state)
        self.ident_rows['ident_pp'].setText(
            '%.2f' % d['ident_pole_pairs'] if d['ident_pole_pairs'] > 0 else '—')
        self.ident_rows['ident_off'].setText('%.3f rad' % d['ident_offset_rad'])
        self.ident_rows['elec_off'].setText('%.3f rad' % d['elec_offset_rad'])
        self.curr_rows['offset_b'].setText(
            '%.0f LSB (%s)' % (d['offset_b'], _offset_window_text(d['offset_b'])))
        self.curr_rows['offset_c'].setText(
            '%.0f LSB (%s)' % (d['offset_c'], _offset_window_text(d['offset_c'])))
        self.curr_rows['raw_b'].setText('%d' % d['raw_b'])
        self.curr_rows['raw_c'].setText('%d' % d['raw_c'])
        self.curr_rows['diff_b'].setText('%+.0f LSB' % (d['raw_b'] - d['offset_b']))
        self.curr_rows['diff_c'].setText('%+.0f LSB' % (d['raw_c'] - d['offset_c']))

    def apply_motor_count(self, count):
        count = max(1, int(count))
        current = self.motor_combo.currentIndex()
        self.motor_combo.blockSignals(True)
        self.motor_combo.clear()
        for m in range(count):
            self.motor_combo.addItem('M%d' % m, m)
        self.motor_combo.setCurrentIndex(min(max(current, 0), count - 1))
        self.motor_combo.blockSignals(False)

    def set_firmware(self, fw):
        self._identify_supported = tuple(map(int, fw.split('.'))) >= (1, 3, 0)
        self._update_identify_enabled()

    def _update_identify_enabled(self):
        allowed = self._connected and self._identify_supported and self.current_motor() == 0 and not getattr(self, '_job_locked', False)
        self.btn_identify.setEnabled(allowed)
        self.btn_stop_identify.setEnabled(self._connected and self._identify_supported)

    def _identify(self):
        if not self.btn_identify.isEnabled():
            return
        answer = QMessageBox.warning(self, '辨识会使电机转动',
            '仅 M0，需全部轴停止且 M0 已校准。确认限流、急停、转子无干涉。\n'
            '辨识会更新极对数和电角度；ACK 仅表示受理，诊断页显示最终结果。继续？',
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer == QMessageBox.Yes:
            self.action_requested.emit(0, protocol.ACTION_IDENTIFY)
            self.auto_check.setChecked(True)

    def set_operational(self, enabled):
        """断链时停掉自动刷新，避免无效轮询。"""
        self._connected = enabled
        if not enabled:
            self._identify_supported = False
        self._update_identify_enabled()
        self.btn_refresh.setEnabled(enabled)
        self.auto_check.setEnabled(enabled)
        if not enabled and self.auto_check.isChecked():
            self.auto_check.setChecked(False)
