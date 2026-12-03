"""Bounded command history, transport health and local diagnostic report."""
from collections import OrderedDict
from datetime import datetime, timezone
import json
import math
import os
import tempfile
import time
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import (QFrame, QVBoxLayout, QHBoxLayout, QLabel, QPushButton,
                            QCheckBox, QTableWidget, QTableWidgetItem, QFileDialog,
                            QMessageBox, QHeaderView)

def json_safe(value):
    if isinstance(value, dict):
        return {str(key): json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    if isinstance(value, bytes):
        return value.hex()
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)  # keep evidence of invalid numeric feedback, valid JSON
    return value


PHASES = {'queued': '排队', 'sent': '已写/等待回复', 'ack': 'ACK受理', 'reply': '数据回复',
          'nak': '设备拒绝', 'timeout': '超时/结果未知', 'cancelled': '取消', 'send_failed': '未下发'}


class CommTab(QFrame):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.records = OrderedDict()
        self._dirty = False
        self.latest = {}
        self._rate_base = None
        self._batch_base = None
        self._batch_average = None
        layout = QVBoxLayout(self)
        bar = QHBoxLayout()
        self.polls_check = QCheckBox('显示后台轮询')
        self.polls_check.toggled.connect(self._mark_dirty)
        bar.addWidget(self.polls_check)
        self.clear_btn = QPushButton('清空命令列表')
        self.clear_btn.clicked.connect(self.clear)
        bar.addWidget(self.clear_btn)
        self.export_btn = QPushButton('导出诊断 JSON')
        self.export_btn.clicked.connect(self._export)
        bar.addWidget(self.export_btn)
        bar.addStretch(1)
        layout.addLayout(bar)
        self.health_label = QLabel('未连接；不表示电机已停止')
        self.health_label.setWordWrap(True)
        layout.addWidget(self.health_label)
        self.metrics_label = QLabel('通信计数等待连接')
        self.metrics_label.setWordWrap(True)
        layout.addWidget(self.metrics_label)
        self.device_transport_label=QLabel('设备传输统计：等待能力确认')
        self.device_transport_label.setWordWrap(True)
        layout.addWidget(self.device_transport_label)
        self.render_label=QLabel('绘图性能：等待数据')
        self.render_label.setWordWrap(True)
        layout.addWidget(self.render_label)
        hint = QLabel('排队 ≠ 写入 ≠ ACK ≠ 动作完成。超时结果未知，不自动重试动作。\n'
                      'RTT为主机串口写完成到收到回复的时间，包含传输/设备处理/调度；不是电流环执行时间。')
        hint.setWordWrap(True)
        layout.addWidget(hint)
        self.table = QTableWidget(0, 7)
        self.table.setHorizontalHeaderLabels(['轴', 'seq', '命令', '阶段', '排队 ms', '回复 ms', '说明'])
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(6, QHeaderView.Stretch)
        layout.addWidget(self.table, 1)
        self.timer = QTimer(self)
        self.timer.setInterval(250)
        self.timer.timeout.connect(self._refresh)
        self.timer.start()

    def _mark_dirty(self, *_):
        self._dirty = True

    def clear(self):
        self.records.clear()
        self._mark_dirty()

    def on_command(self, event):
        key = (event['generation'], event['seq'], event['queued_at'])
        old = self.records.get(key, {})
        self.records[key] = dict(old, **event)
        visible_changed = not event.get('quiet') or self.polls_check.isChecked()
        while len(self.records) > 512:
            # Polling must not evict all user history within a few seconds.
            quiet = next((k for k, v in self.records.items() if v.get('quiet')), None)
            self.records.pop(quiet if quiet is not None else next(iter(self.records)))
        self._dirty = self._dirty or visible_changed

    def _refresh(self):
        if not self._dirty:
            return
        self._dirty = False
        rows = [value for value in self.records.values()
                if self.polls_check.isChecked() or not value.get('quiet')][-200:]
        self.table.setUpdatesEnabled(False)
        self.table.setRowCount(len(rows))
        for i, record in enumerate(reversed(rows)):
            cells = [str(record.get('motor', '-')), str(record.get('seq', '-')),
                     record['label'], PHASES.get(record['phase'], record['phase']),
                     self._number(record.get('queue_ms')), self._number(record.get('rtt_ms')),
                     record.get('detail', '')]
            for col, text in enumerate(cells):
                self.table.setItem(i, col, QTableWidgetItem(text))
        self.table.setUpdatesEnabled(True)

    @staticmethod
    def _number(value):
        return '-' if value is None else '%.2f' % value

    def _update_batch_average(self, transport, device, connected):
        if not connected or not device:
            self._batch_base = None
            self._batch_average = None
            return
        identity = (transport.get('generation'), device.get('boot'),
                    device['backend'], device.get('usb_reset_count'))
        sample = (identity, device.get('received_at'),
                  device['tx_completed_bytes'], device['completed_batches'])
        previous = self._batch_base
        if sample == previous:
            return  # Health refreshes can reuse the last device reply.
        self._batch_average = None
        if previous is not None and previous[0] == identity:
            byte_delta = (sample[2] - previous[2]) & 0xffffffff
            batch_delta = (sample[3] - previous[3]) & 0xffffffff
            if batch_delta:
                self._batch_average = byte_delta / batch_delta
        self._batch_base = sample

    def update_health(self, transport, commands, *, connected=False, ready=False,
                      firmware=None, states=None, diagnostics=None, capture=None, sensorless=None,
                      device_transport=None,rendering=None):
        now = time.perf_counter()
        capture = capture or {}
        states, diagnostics = states or {}, diagnostics or {}
        self.latest = dict(exported_utc=datetime.now(timezone.utc).isoformat(),
                           connected=connected, protocol_ready=ready, firmware=firmware,
                           transport=transport, commands=commands, capture=capture,
                           states=states, diagnostics=diagnostics, sensorless=sensorless,
                           device_transport=device_transport,rendering=rendering,
                           limitations=['主机计时与计数不证明硬件实时性能',
                                        'sample_seq是主机接收序号，不是设备采样序号',
                                        'USB断链不保证电机停止'])
        issues = []
        if not connected:
            issues.append('未连接（不代表电机停止）')
        elif not ready:
            issues.append('串口已打开，但INFO握手未确认；请检查设备固件/端口，重新连接')
        else:
            issues.append('通信已就绪（不表示电机运行）')
        if commands.get('timeout', 0):
            issues.append('本会话有命令超时：先读取状态，不盲重试动作')
        if transport.get('crc_errors', 0) or transport.get('malformed_frames', 0):
            issues.append('有CRC/载荷异常：检查固件协议、链路和接收统计，不能仅据此判断接线故障')
        if transport.get('telemetry_dropped', 0):
            issues.append('显示缓冲有丢样：降低显示负荷；磁盘记录有独立队列/统计')
        if transport.get('console_dropped_bytes', 0):
            issues.append('文本/RAW显示缓冲丢弃 %d B：关闭RAW或减少打印量；保存可见日志不是完整抓包' %
                          transport['console_dropped_bytes'])
        if capture.get('dropped', 0):
            issues.append('记录队列丢样：检查磁盘速度/降低遥测率，本文件不完整')
        if capture.get('error'):
            issues.append('记录错误: ' + str(capture['error']))
        invalid = [str(motor) for motor, state in states.items() if state.get('_valid') is False]
        if invalid:
            issues.append('无效状态反馈 M' + ', M'.join(invalid) + '：含非有限数值或非法枚举，禁止据此START')
        stale = [str(motor) for motor, state in states.items()
                 if now - state.get('_received_at', 0.0) > 1.5]
        if ready and stale:
            issues.append('状态过期 M' + ', M'.join(stale))
        for motor, diag in diagnostics.items():
            if diag.get('board_fault'):
                issues.append('M%s有板级锁存故障，普通clear不一定可恢复' % motor)
        self.health_label.setText('\n'.join(issues))
        rx = transport.get('rx_bytes', 0)
        rate = 0.0
        if self._rate_base and self._rate_base[2] == transport.get('generation'):
            elapsed = now - self._rate_base[0]
            rate = max(0, rx - self._rate_base[1]) / max(.001, elapsed)
        self._rate_base = now, rx, transport.get('generation')
        self.metrics_label.setText(
            'RX %d B / %.1f KiB/s · TX %d B · 帧 %d · CRC错 %d · 坏载荷 %d\n'
            '发送队列 %d · 在途 %d · 超时 %d · 未匹配 %d · 显示丢样 %d · RTT p50/p95 %s / %s ms' %
            (rx, rate / 1024, transport.get('tx_bytes', 0), transport.get('rx_frames', 0),
             transport.get('crc_errors', 0), transport.get('malformed_frames', 0),
             transport.get('tx_depth', 0), commands.get('pending', 0), commands.get('timeout', 0),
             commands.get('unmatched', 0), transport.get('telemetry_dropped', 0),
             self._number(commands.get('rtt_p50_ms')), self._number(commands.get('rtt_p95_ms'))))
        self._update_batch_average(transport, device_transport, connected)
        if device_transport:
            d=device_transport
            age=max(0,now-d.get('received_at',0))
            average = '--' if self._batch_average is None else '%.1f' % self._batch_average
            self.device_transport_label.setText(
                '设备 %s · %s · 队列 %d / 峰值 %d · 完成批次 %d · 平均批量 %s B\n'
                '设备遥测丢弃 %d · RX溢出 %d B · 控制拒绝 %d · 记录丢样 %d（USB完成不等于主机已处理）'%(
                    'WinUSB' if d['backend'] else 'CDC','新鲜' if connected and age<=2 else '历史数据',
                    d['queue_depth'],d['queue_high_water'],d['completed_batches'],
                    average,d['telemetry_dropped'],
                    d['rx_overflow_bytes'],d['control_rejected'],capture.get('dropped',0)))
        else:
            self.device_transport_label.setText('设备传输统计：固件未支持或尚未读取 · 记录丢样 %d'%capture.get('dropped',0))
        if rendering:
            self.render_label.setText(
                '波形%s · 绘图 %.2f ms（峰值 %.2f）· 统计 %.2f ms（峰值 %.2f）'%(
                    '显示中' if rendering.get('render_active') else '隐藏，暂停绘图',
                    1000*rendering.get('render_last_s',0),1000*rendering.get('render_max_s',0),
                    1000*rendering.get('analysis_last_s',0),1000*rendering.get('analysis_max_s',0)))

    def export_report(self, path):
        report = dict(self.latest, command_history=list(self.records.values()))
        text = json.dumps(json_safe(report), ensure_ascii=False, indent=2, allow_nan=False)
        target = os.path.abspath(path)
        folder = os.path.dirname(target)
        fd, temporary = tempfile.mkstemp(prefix='.foc-report-', suffix='.tmp', dir=folder)
        try:
            with os.fdopen(fd, 'w', encoding='utf-8') as stream:
                stream.write(text)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, target)
        finally:
            # Only remove the exact temporary file created above, never the report.
            if os.path.dirname(os.path.abspath(temporary)) == folder and os.path.exists(temporary):
                os.unlink(temporary)

    def _export(self):
        path, _ = QFileDialog.getSaveFileName(self, '导出本地诊断报告', 'foc_diagnostics.json', 'JSON (*.json)')
        if path:
            try:
                self.export_report(path)
            except (OSError, ValueError) as exc:
                QMessageBox.warning(self, '诊断报告导出失败', str(exc))
