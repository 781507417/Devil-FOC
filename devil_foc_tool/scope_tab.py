# -*- coding: utf-8 -*-
"""Waveform controller: bounded acquisition, immutable freeze, plots and statistics.

Telemetry ACK routing remains serialized. UI-only actions never issue motor
commands; acquisition drafts are committed by Start or explicit Apply.
"""
import time

import numpy as np
import pyqtgraph as pg
from PyQt5.QtCore import pyqtSignal, QTimer
from PyQt5.QtWidgets import QFrame, QFileDialog, QTableWidgetItem, QMessageBox, QMenu
from PyQt5.QtGui import QColor
from PyQt5.QtCore import Qt
import csv
import protocol
import theme
from scope_view import build_scope_ui, PRESETS
from scope_interaction import ScopeViewBox
from scope_analysis import waveform_stats, waveform_stats_many, peak_envelope

MAX_POINTS = 20000          # 默认每轴/每通道环形缓冲容量
BUFFER_LIMIT = 200000       # 可调上限；双轴26通道原始数组约82 MiB
DEFAULT_WINDOW = 2000       # 默认显示点数
DEFAULT_CHANNELS = ('iq_a', 'speed', 'vbus')
DEFAULT_DIVIDER = 5         # 1 kHz / 5 = 200 Hz


class ScopeTab(QFrame):
    telem_config_requested = pyqtSignal(int, int, int)   # motor, mask, divider

    def __init__(self, motor_count=2, parent=None):
        super().__init__(parent)
        self._motor_count = max(1, motor_count)
        self._cap = MAX_POINTS
        self._vals = {}
        self._pos = {}
        self._count = {}
        self._retained = {}  # Actual rows; expansion must not resurrect evicted history.
        self._dt = {}
        self._divider = {}
        self._times = {}
        self._rate_counts = {}
        self._rates = {}
        self._time_origin = None
        self._last_rate_time = time.perf_counter()
        self._last_render = None
        self._view_revision = 0
        self._active_config = None
        self._connected = False
        self._last_received = {}
        self._pending_config = None
        self._desired_config = None
        self._uncertain_motor = None
        for m in range(self._motor_count):
            self._add_motor(m)
        self._window = DEFAULT_WINDOW
        self._offset = 0            # 距离最新样本的回溯点数
        self._paused = False
        self._frame_count = 0
        self._fps = 0
        self._updating = False
        self._render_active = True  # standalone users/tests retain existing behavior
        self._timings = dict(render_last_s=0.0, render_max_s=0.0,
                             analysis_last_s=0.0, analysis_max_s=0.0)

        self._frozen = None
        self._fit_x = True
        self._manual_x = None      # Frozen viewport; may navigate beyond the initial tail window.
        self._setting_x = False
        self._navigation = None
        self._display_data = None
        self._display_indices = np.array([], dtype=np.int64)
        self._display_motor = None
        self._new_y_plots = []
        self._analysis_signature = None
        self._analysis_rows = []
        self._regions = []
        self._plots = []
        self._axis_signature = None
        self._syncing_region = False
        build_scope_ui(self, MAX_POINTS, DEFAULT_WINDOW, DEFAULT_DIVIDER, DEFAULT_CHANNELS, BUFFER_LIMIT)
        self._window = self.window_spin.value()
        self._curves = {}
        self._rebuild_curves()
        self._fps_timer = QTimer(self)
        self._fps_timer.timeout.connect(self._update_rate)
        self._fps_timer.start(1000)
        self._redraw_timer = QTimer(self)
        self._redraw_timer.timeout.connect(self._redraw)
        self._redraw_timer.start(33)
        self._analysis_timer = QTimer(self)
        self._analysis_timer.timeout.connect(self._refresh_analysis)
        self._analysis_timer.start(200)  # table work is capped at 5 Hz, independent of plotting
        self._cursor_proxy = pg.SignalProxy(self.graphics.scene().sigMouseMoved,
                                           rateLimit=20, slot=self._on_cursor_move)

    # ---------- 视图 ----------
    def _add_motor(self, m):
        """为电机 m 分配环形缓冲与默认参数（初始化与扩容共用）。"""
        self._vals[m] = {key: np.full(self._cap, np.nan)
                         for _bit, key, _l, _u in protocol.TELEM_CHANNELS}
        self._pos[m] = 0
        self._count[m] = 0
        self._retained[m] = 0
        self._divider[m] = DEFAULT_DIVIDER
        self._dt[m] = DEFAULT_DIVIDER / 1000.0
        self._times[m] = np.full(self._cap, np.nan)
        self._rate_counts[m] = 0
        self._rates[m] = 0.0

    def current_motor(self):
        return self.motor_combo.currentData() or 0

    def current_mask(self):
        mask = 0
        for key, box in self.channel_boxes.items():
            if box.isChecked():
                mask |= 1 << box.property('bit')
        return mask

    def recording_config(self):
        """Independent recording starts with a copy of the current acquisition draft."""
        return {self.current_motor(): (self.current_mask(), self.divider_spin.value())}

    def _rebuild_curves(self):
        selected = [c for c in protocol.TELEM_CHANNELS if self.visibility_boxes[c.key].isChecked()]
        groups = list(dict.fromkeys(c.unit or '占空比' for c in selected)) or ['数值']
        if self.display_combo.currentIndex() == 1:
            groups = ['混合单位']
        signature = tuple(groups)
        if self._axis_signature == signature:
            self._rebuild_visibility()
            return
        old_ranges = {group: plot.viewRange() for group, plot in
                      zip(self._axis_signature or (), self._plots)}
        old_x = self.plot.viewRange()[0] if self._plots else None
        retained_units = bool(set(groups) & set(old_ranges))
        self._axis_signature = signature
        old_region = self._regions[0].getRegion() if self._regions else None
        self.graphics.clear()
        self._plots, self._regions, self._curves = [], [], {}
        for row, group in enumerate(groups):
            view = ScopeViewBox()
            view.navigation_started.connect(self._on_manual_view)
            view.restore_requested.connect(self._reset_view)
            plot = self.graphics.addPlot(row=row, col=0, viewBox=view)
            plot.setMenuEnabled(False)
            plot.hideButtons()
            plot.showGrid(x=True, y=True, alpha=0.10)
            plot.setLabel('left', group, color='#64748B')
            plot.getAxis('left').setWidth(65)
            plot.setMouseEnabled(x=True, y=True)
            plot.addLegend(offset=(8, 2), labelTextSize='9pt', colCount=3,
                           brush=pg.mkBrush(255, 255, 255, 210), pen=None)
            for name in ('left', 'bottom'):
                axis = plot.getAxis(name)
                axis.setPen(pg.mkPen('#CBD5E1'))
                axis.setTextPen(pg.mkPen('#64748B'))
                axis.enableAutoSIPrefix(False)
            if self._plots:
                plot.setXLink(self._plots[0])
            if row == len(groups) - 1:
                plot.setLabel('bottom', '接收时间', units='s', color='#64748B')
            else:
                plot.getAxis('bottom').setStyle(showValues=False)
            plot.getViewBox().sigRangeChangedManually.connect(self._on_view_navigated)
            plot.sigXRangeChanged.connect(self._on_x_range_changed)
            region = pg.LinearRegionItem(values=old_region or (0, 1),
                brush=pg.mkBrush(37, 99, 235, 22), pen=pg.mkPen('#60A5FA'),
                hoverBrush=pg.mkBrush(37, 99, 235, 38))
            region.setZValue(10)
            plot.addItem(region, ignoreBounds=True)
            region.setVisible(self.selection_check.isChecked())
            region.sigRegionChanged.connect(lambda item=region: self._sync_regions(item))
            self._plots.append(plot)
            self._regions.append(region)
        self.plot = self._plots[0]
        for i, (_bit, key, title, unit) in enumerate(protocol.TELEM_CHANNELS):
            group = unit or '占空比'
            plot = self._plots[groups.index(group)] if group in groups else self.plot
            pen = pg.mkPen(theme.CURVE_COLORS[i % len(theme.CURVE_COLORS)], width=1.5,
                           style=Qt.DashLine if key in ('iq_target', 'pos_target') else Qt.SolidLine)
            curve = plot.plot(pen=pen, connect='finite')
            curve.setClipToView(True)
            # Our envelope retains NaN run boundaries; a second pyqtgraph
            # downsampling pass could bridge those explicit gaps.
            curve.setDownsampling(auto=False)
            self._curves[key] = curve
            if self.visibility_boxes[key].isChecked():
                plot.legend.addItem(curve, title + (' / ' + unit if unit else ''))
        self.graphics.setMinimumHeight(84 * len(groups))
        self._rebuild_visibility()
        # Retained unit lanes keep their manual Y range. New units are fitted
        # once after data is populated, without changing other lanes' policy.
        if not retained_units:
            self.auto_y.setChecked(True)
        self._set_auto_y(self.auto_y.isChecked())
        self._new_y_plots = []
        for group, plot in zip(groups, self._plots):
            if group in old_ranges and not self.auto_y.isChecked():
                plot.setYRange(*old_ranges[group][1], padding=0)
            elif group not in old_ranges and not self.auto_y.isChecked():
                self._new_y_plots.append(plot)
        if old_x is not None and self._paused:
            self.plot.setXRange(*old_x, padding=0)
            self._fit_x = False
        else:
            self._fit_x = True
        self._view_revision += 1

    def _on_display_changed(self, _index):
        self._rebuild_curves()
        self._view_revision += 1
        self._redraw()

    def _on_motor_changed(self, _index):
        self._manual_x = None
        self._offset = 0
        self._fit_x = True
        self.selection_check.setChecked(False)
        self._view_revision += 1
        self._redraw()
        if self.start_btn.isChecked() and self._desired_config is not None:
            # Axis navigation keeps the applied profile, leaving any draft edits unapplied.
            _old_motor, mask, divider = self._desired_config
            self._desired_config = (self.current_motor(), mask, divider)
            self._dispatch_config()
        self._push_config()

    def apply_motor_count(self, count):
        count = max(1, int(count))
        for m in range(self._motor_count, count):
            self._add_motor(m)
        self._motor_count = max(self._motor_count, count)
        current = self.motor_combo.currentIndex()
        self.motor_combo.blockSignals(True)
        self.motor_combo.clear()
        for m in range(count):
            self.motor_combo.addItem('M%d' % m, m)
        self.motor_combo.setCurrentIndex(min(max(current, 0), count - 1))
        self.motor_combo.blockSignals(False)
        self._view_revision += 1
        self._fit_x = True
        self._redraw()

    def _apply_preset(self, name):
        keys = PRESETS.get(name)
        if keys is None:
            return
        for key, box in self.channel_boxes.items():
            box.blockSignals(True)
            box.setChecked(key in keys)
            box.blockSignals(False)
        self._on_channel_toggled(False)

    def _on_channel_toggled(self, _checked):
        selected = {key for key, box in self.channel_boxes.items() if box.isChecked()}
        name = next((n for n, keys in PRESETS.items() if set(keys) == selected), '自定义')
        self.preset_combo.setCurrentText(name)
        self.channel_count_label.setText('%d / %d' % (len(selected), len(protocol.CHANNELS)))
        self._push_config()

    def _on_visibility_toggled(self, _checked=False):
        self._rebuild_curves()
        self._view_revision += 1
        self._redraw()

    def set_visible_channels(self, keys):
        selected = set(keys)
        for key, box in self.visibility_boxes.items():
            box.blockSignals(True)
            box.setChecked(key in selected)
            box.blockSignals(False)
        self._on_visibility_toggled()

    def show_only_channel(self, key):
        self.set_visible_channels([key])

    def _show_channel_menu(self, key, widget, point):
        menu = QMenu(widget)
        menu.addAction('只看此通道', lambda: self.show_only_channel(key))
        menu.addAction('隐藏此通道', lambda: self.visibility_boxes[key].setChecked(False))
        menu.exec_(widget.mapToGlobal(point))

    def _rebuild_visibility(self):
        for plot in self._plots:
            plot.legend.clear()
        for key, curve in self._curves.items():
            curve.setVisible(self.visibility_boxes[key].isChecked())
        groups = self._axis_signature or ()
        for _bit, key, title, unit in protocol.TELEM_CHANNELS:
            if self.visibility_boxes[key].isChecked():
                group = unit or '占空比'
                plot = self._plots[groups.index(group)] if group in groups else self.plot
                plot.legend.addItem(self._curves[key], title + (' / ' + unit if unit else ''))

    def _on_window_mode_changed(self, _value):
        self._manual_x = None
        seconds = self.window_mode_combo.currentIndex() == 1
        self.window_spin.setVisible(not seconds)
        self.seconds_spin.setVisible(seconds)
        self._offset = 0
        self._fit_x = True
        self._view_revision += 1
        self._redraw()

    def _on_window_changed(self, value):
        self._manual_x = None
        self._window = int(value)
        self._offset = 0
        self._fit_x = True
        self._view_revision += 1
        self._redraw()

    def _on_buffer_changed(self, value):
        """Resize live rings atomically, preserving absolute row IDs and newest data.

        Frozen snapshots own their storage and remain unchanged. Capacity changes
        are local view settings and never change telemetry or recording demands.
        """
        capacity = int(value)
        if capacity == self._cap:
            return
        times, values, retained = {}, {}, {}
        try:
            for motor, total in self._count.items():
                n = min(self._retained[motor], capacity)
                rows = np.arange(total - n, total)
                old, new = rows % self._cap, rows % capacity
                times[motor] = np.full(capacity, np.nan)
                times[motor][new] = self._times[motor][old]
                values[motor] = {}
                for key, data in self._vals[motor].items():
                    arr = np.full(capacity, np.nan)
                    arr[new] = data[old]
                    values[motor][key] = arr
                retained[motor] = n
        except MemoryError:
            self.buffer_spin.blockSignals(True)
            self.buffer_spin.setValue(self._cap)
            self.buffer_spin.blockSignals(False)
            self.stream_label.setText('缓存调整失败：内存不足，原缓存已保留')
            return
        self._times, self._vals, self._retained = times, values, retained
        self._cap = capacity
        self._pos = {motor: total % capacity for motor, total in self._count.items()}
        self.window_spin.setMaximum(capacity)
        self._manual_x = None
        self._fit_x = True
        self._view_revision += 1
        self._redraw()
        self._update_rate()

    def _freeze_buffers(self):
        frozen = {}
        for motor, received in self._count.items():
            base = received - self._retained[motor]
            total = received
            # Pin the visible frame, not an unrendered receive batch. Otherwise
            # pressing a thumb can change its range before the first drag event.
            if self._last_render is not None and motor == self._last_render[0]:
                rendered = self._last_render[1]
                if base < rendered <= received or received == rendered == 0:
                    total = rendered
                else:
                    self._fit_x = True  # Old frame was fully evicted while hidden.
            idx = np.arange(base, total) % self._cap
            frozen[motor] = (total, self._times[motor][idx].copy(),
                            {key: values[idx].copy() for key, values in self._vals[motor].items()})
        return frozen

    def _on_pause(self, paused):
        if paused and not self._retained[self.current_motor()]:
            self.btn_pause.blockSignals(True)
            self.btn_pause.setChecked(False)
            self.btn_pause.blockSignals(False)
            return
        self._paused = paused
        self._frozen = self._freeze_buffers() if paused else None
        if not paused:
            self._manual_x = None
            self._offset = 0
            self._fit_x = True
            self.selection_check.setChecked(False)
        self.btn_pause.setText('回到实时' if paused else '冻结画面')
        self._view_revision += 1
        self._redraw()

    def _on_manual_view(self, axes):
        if not self._display_total(self.current_motor()):
            return
        if not self._paused:
            self.btn_pause.setChecked(True)
        if len(axes) > 1 and axes[1]:
            self.auto_y.setChecked(False)
        self._analysis_signature = None

    def _on_x_range_changed(self, *_args):
        self._analysis_signature = None
        if not self._setting_x and self._display_data is not None:
            self._update_slider(self._display_total(self.current_motor()))

    def _on_view_navigated(self, axes):
        """After the gesture, expose the actual viewport to history navigation."""
        if not self._display_total(self.current_motor()):
            return
        self._on_manual_view(axes)
        if axes and axes[0]:
            left, right = self.plot.viewRange()[0]
            motor = self.current_motor()
            times, _ = self._read_display(motor, self._display_base(motor), self._display_total(motor), [])
            if len(times):
                low = float(np.min(times)) - (self._time_origin or 0.)
                high = float(np.max(times)) - (self._time_origin or 0.)
                width = right - left
                if 0 < width <= high - low:
                    left = float(np.clip(left, low, high - width))
                    right = left + width
            self._manual_x = (left, right)
            self._fit_x = True
            self._view_revision += 1
            self._redraw()

    def _set_x_range(self, lo, hi, padding=0):
        self._setting_x = True
        try:
            self.plot.setXRange(lo, hi, padding=padding)
        finally:
            self._setting_x = False

    def _set_auto_y(self, enabled):
        for plot in self._plots:
            plot.enableAutoRange(axis=pg.ViewBox.YAxis, enable=enabled)
            plot.setAutoVisible(y=True)

    def _reset_view(self):
        self._manual_x = None
        self.auto_y.setChecked(True)
        self._set_auto_y(True)
        self._fit_x = True
        self._view_revision += 1
        self._redraw()

    def _go_latest(self):
        self._manual_x = None
        self._offset = 0
        self._fit_x = True
        self.selection_check.setChecked(False)
        self.btn_pause.setChecked(False)
        self._view_revision += 1
        self._redraw()

    def _on_navigation_pressed(self):
        # Freeze at press, not first value change: the range cannot move under a held thumb.
        if not self._paused:
            self.btn_pause.setChecked(True)

    def _on_slider(self, value):
        if self._updating:
            return
        navigation = self._navigation
        if navigation is None:
            return
        self._on_navigation_pressed()
        if navigation['mode'] == 'points':
            self._manual_x = None
            self._offset = navigation['maximum'] - int(value)
        else:
            lo, hi = navigation['domain']
            width = navigation['width']
            fraction = value / max(1, navigation['maximum'])
            left = lo + (hi - lo - width) * fraction
            self._manual_x = (left, left + width)
            motor = self.current_motor()
            total = self._display_total(motor)
            times, _ = self._read_display(motor, self._display_base(motor), total, [])
            # Remember the history anchor for right-click reset to configured width.
            before_end = np.flatnonzero(times - (self._time_origin or 0.) <= left + width + 1e-12)
            self._offset = len(times) - (int(before_end[-1]) + 1) if len(before_end) else len(times)
        self._fit_x = True
        self._view_revision += 1
        self._redraw()

    def _on_selection(self, checked):
        if checked:
            if not self._display_data or not len(self._display_data[0]):
                self.selection_check.setChecked(False)
                return
            self.btn_pause.setChecked(True)
            xs = self._display_data[0]
            lo, hi = self.plot.viewRange()[0]
            lo, hi = max(lo, float(xs.min())), min(hi, float(xs.max()))
            span = hi - lo
            if span < 0:
                lo, hi = float(xs.min()), float(xs.max())
                span = hi - lo
            for region in self._regions:
                region.setRegion((lo + span * .2, hi - span * .2))
        for region in self._regions:
            region.setVisible(checked)
        self._analysis_signature = None
        self._refresh_analysis()

    def _sync_regions(self, source):
        if self._syncing_region:
            return
        self._syncing_region = True
        try:
            for region in self._regions:
                if region is not source:
                    region.setRegion(source.getRegion())
        finally:
            self._syncing_region = False
        self._analysis_signature = None

    # ---------- 采集开关 ----------
    def set_connected(self, connected):
        if connected and not self._connected:
            self._go_latest()
            self._clear()
        self._connected = bool(connected)
        if not connected:
            self._active_config = self._pending_config = self._desired_config = None
            self._uncertain_motor = None
            self.start_btn.blockSignals(True)
            self.start_btn.setChecked(False)
            self.start_btn.blockSignals(False)
            self.start_btn.setText('开始采集')
            self.stream_label.setText('已断开：无法保证设备端遥测已停止')
        self.start_btn.setEnabled(bool(connected))

    def _on_start(self, checked):
        if checked:
            self._show_acquisition_draft()
        self._desired_config = ((self.current_motor(), self.current_mask(), self.divider_spin.value())
                                if checked else None)
        if not checked and self._pending_config is not None and self._pending_config[1]:
            # Withdraw this owner's demand immediately, including when its
            # start is still waiting for local command capacity. The shared
            # broker serializes an already-sent start before the stop request.
            self._pending_config = (self._pending_config[0], 0, 1)
            self.telem_config_requested.emit(*self._pending_config)
        self._dispatch_config()
        self._push_config()

    def _push_config(self):
        """Update draft status only; editing controls never sends telemetry requests."""
        draft = (self.current_motor(), self.current_mask(), self.divider_spin.value())
        changed = self._desired_config is not None and draft != self._desired_config
        self.draft_label.setText('采集草稿已修改 · 点击应用' if changed else
                                ('采集草稿 · 等待确认' if self._pending_config else
                                 '采集草稿已应用' if self._active_config else '采集草稿 · 开始时生效'))

    def _apply_config(self):
        self._show_acquisition_draft()
        motor = self.current_motor()
        self._divider[motor] = self.divider_spin.value()
        self._dt[motor] = self._divider[motor] / 1000.0  # requested nominal rate only
        if self.start_btn.isChecked():
            self._desired_config = (motor, self.current_mask(), self.divider_spin.value())
            self._dispatch_config()
        self._push_config()

    def _show_acquisition_draft(self):
        """An explicit acquisition action also selects a useful live view."""
        self.set_visible_channels([key for key, box in self.channel_boxes.items() if box.isChecked()])
        self._go_latest()

    def _dispatch_config(self):
        if self._pending_config is not None:
            return
        desired = self._desired_config
        if desired is not None and not desired[1]:
            self._desired_config = desired = None
        active = self._active_config
        if desired is None and active is None and self._uncertain_motor is None:
            self.start_btn.blockSignals(True)
            self.start_btn.setChecked(False)
            self.start_btn.blockSignals(False)
            self.start_btn.setText('开始采集')
        if self._uncertain_motor is not None:
            request = (self._uncertain_motor, 0, 1)
        elif active and (desired is None or active[0] != desired[0]):
            request = (active[0], 0, 1)  # wait for STOP ACK before new-axis START
        elif desired is not None and desired != active:
            request = desired
        else:
            return
        self._pending_config = request
        self.stream_label.setText('M%d 遥测配置请求中（非成功确认）' % request[0])
        self.start_btn.setText('等待配置确认')
        self.telem_config_requested.emit(*request)

    def telem_config_result(self, motor, mask, divider, ok, reason=''):
        request = (motor, mask, divider)
        if request != self._pending_config:
            return
        self._pending_config = None
        if ok:
            self._uncertain_motor = None
            self._active_config = request if mask else None
            self.stream_label.setText('M%d 遥测配置已ACK%s；时轴=主机接收时间' %
                                      (motor, '，本页订阅已取消；其它页可继续采集' if not mask else ''))
            self.start_btn.setText('停止采集' if self._active_config else '开始采集')
            self._dispatch_config()
        else:
            # No automatic retries after ambiguous timeout/NAK.
            self._desired_config = None
            self._uncertain_motor = motor
            self.start_btn.blockSignals(True)
            self.start_btn.setChecked(True)
            self.start_btn.blockSignals(False)
            self.start_btn.setText('状态未知：请求停止')
            self.stream_label.setText('遥测配置未确认: %s；设备实际状态可能未知' % reason)
        self._push_config()

    # ---------- 数据 ----------
    def on_telemetry(self, data):
        self.on_telemetry_batch([data])

    def on_telemetry_batch(self, samples):
        current = self.current_motor()
        added_current = 0
        grouped = {}
        for data in samples:
            motor = data.get('motor')
            if motor in self._vals:
                grouped.setdefault(motor, []).append(data)
        fallback = time.perf_counter()
        for motor, received in grouped.items():
            count = len(received)
            self._last_received[motor] = fallback
            if self._time_origin is None:
                try:
                    origin = float(received[0].get('rx_monotonic', fallback))
                except (ValueError, TypeError):
                    origin = fallback
                self._time_origin = origin if np.isfinite(origin) else fallback
            retained = received[-self._cap:]
            n = len(retained)
            times = np.empty(n)
            masks = {}
            for i, data in enumerate(retained):
                try:
                    times[i] = float(data.get('rx_monotonic', fallback))
                except (ValueError, TypeError):
                    times[i] = fallback
                masks.setdefault(data.get('mask', 0), []).append(i)
            times[~np.isfinite(times)] = fallback
            matrix = np.full((n, len(protocol.CHANNELS)), np.nan)
            for mask, indexes in masks.items():
                channels = [(bit, key) for bit, key, _l, _u in protocol.TELEM_CHANNELS if mask & (1 << bit)]
                if channels:
                    columns, keys = zip(*channels)
                    rows = np.asarray(indexes)
                    matrix[rows[:, None], columns] = [[retained[i].get(key, np.nan) for key in keys] for i in indexes]
            start = (self._pos[motor] + count - n) % self._cap
            first = min(n, self._cap - start)
            self._times[motor][start:start + first] = times[:first]
            self._times[motor][:n - first] = times[first:]
            for bit, key, _label, _unit in protocol.TELEM_CHANNELS:
                self._vals[motor][key][start:start + first] = matrix[:first, bit]
                self._vals[motor][key][:n - first] = matrix[first:, bit]
            self._pos[motor] = (self._pos[motor] + count) % self._cap
            self._count[motor] += count
            self._retained[motor] = min(self._cap, self._retained[motor] + count)
            self._rate_counts[motor] += count
            if motor == current:
                added_current += count
        if not self._paused and self._offset and added_current:
            self._offset += added_current
        if not self._paused:
            window = 1 if self.window_mode_combo.currentIndex() == 1 else self._window
            self._offset = min(self._offset, max(0, self._retained[current] - window))

    def _update_rate(self):
        now = time.perf_counter()
        elapsed = max(now - self._last_rate_time, 1e-9)
        self._last_rate_time = now
        for motor in self._rate_counts:
            self._rates[motor] = self._rate_counts[motor] / elapsed
            self._rate_counts[motor] = 0
        motor = self.current_motor()
        self._fps = self._rates[motor]
        self.rate_label.setText('M%d %.1f Hz（接收）' % (motor, self._fps))
        age = now - self._last_received.get(motor, now)
        if self._connected and self.start_btn.isChecked():
            if motor not in self._last_received:
                detail = '等待首帧'
            elif age > max(1.5, self.divider_spin.value() / 1000. * 5):
                detail = '遥测中断 %.1f s' % age
            else:
                detail = '接收中'
            self.rate_label.setText('M%d %.1f Hz · %s' % (motor, self._fps, detail))
        self.rate_label.setToolTip('接收计数独立于画面冻结。最后一帧距今 %.2f 秒。' % age)
        self.frame_label.setText('M%d 帧 %d · 缓存 %d/%d' %
                                 (motor, self._count[motor], self._retained[motor], self._cap))

    def _slice(self, motor, key, start, end):
        total = self._count[motor]
        start = max(total - self._retained[motor], int(start))
        end = max(start, min(total, int(end)))
        idx = np.arange(start, end) % self._cap
        return self._vals[motor][key][idx]

    def _clear(self):
        self._manual_x = None
        self._last_received.clear()
        for m in range(self._motor_count):
            for arr in self._vals[m].values():
                arr.fill(np.nan)
            self._pos[m] = self._count[m] = self._rate_counts[m] = 0
            self._retained[m] = 0
            self._times[m].fill(np.nan)
            self._rates[m] = 0.0
        self._time_origin = None
        self._frozen = self._freeze_buffers() if self._paused else None
        self.selection_check.setChecked(False)
        self._view_revision += 1
        self._offset = 0
        self._fit_x = True
        self._redraw()
        self._refresh_analysis()
        self._update_rate()

    def _display_total(self, motor):
        if self._frozen is not None:
            return self._frozen.get(motor, (0,))[0]
        return self._count[motor]

    def _display_base(self, motor):
        """First available absolute row, independent of the current live capacity."""
        if self._frozen is not None:
            total, times, _values = self._frozen.get(motor, (0, (), {}))
            return total - len(times)
        return self._count[motor] - self._retained[motor]

    def _read_display(self, motor, start, end, keys):
        """Read chronological copies from live ring or immutable frozen snapshot."""
        if self._frozen is not None:
            if motor not in self._frozen:
                return np.array([]), {key: np.array([]) for key in keys}
            total, times, values = self._frozen[motor]
            base = total - len(times)
            part = slice(start - base, end - base)
            return times[part], {key: values[key][part] for key in keys}
        idx = np.arange(start, end) % self._cap
        return self._times[motor][idx], {key: self._vals[motor][key][idx] for key in keys}

    # ---------- 绘制：完整分辨率保留在缓存，仅绘图做 peak 降采样 ----------
    def set_render_active(self, active):
        """Visibility affects CPU work only; never changes subscriptions."""
        active = bool(active)
        if active != self._render_active:
            self._render_active = active
            if active:
                self._last_render = None
                self._analysis_signature = None

    def performance_snapshot(self):
        return dict(self._timings, render_active=self._render_active)

    def _redraw(self):
        if not self._render_active:
            return
        started = time.perf_counter()
        motor = self.current_motor()
        total = self._display_total(motor)
        window = 1 if self.window_mode_combo.currentIndex() == 1 else self._window
        self._offset = min(max(0, self._offset), max(0, total - self._display_base(motor) - window))
        signature = (motor, total, self._offset, self._window, self._view_revision)
        if signature == self._last_render:
            return
        self._last_render = signature
        end = total - self._offset
        start = max(self._display_base(motor), end - self._window)
        seconds = self.window_mode_combo.currentIndex() == 1
        if seconds:
            start = self._display_base(motor)
        if self._manual_x is not None:
            point_start, point_end = start, end
            start, end = self._display_base(motor), total
            # Locate rows from timestamps first; don't copy all channel buffers
            # when a small zoomed viewport moves through a large frozen cache.
            history_times, _ = self._read_display(motor, start, end, [])
            relative = history_times - (self._time_origin or 0.)
            lo, hi = self._manual_x
            needed = (relative >= lo - 1e-12) & (relative <= hi + 1e-12)
            # Retain segment endpoints for drawing only. A zoom between samples
            # must still show the connecting line, without inventing raw rows.
            crosses = (np.minimum(relative[:-1], relative[1:]) <= hi) & (np.maximum(relative[:-1], relative[1:]) >= lo)
            needed[:-1] |= crosses
            needed[1:] |= crosses
            if not seconds and len(relative) and np.ptp(relative) == 0:
                # Equal timestamps cannot identify rows outside a point window.
                # Preserve its exact IDs even when the X viewport is zoomed.
                rows = np.arange(start, end)
                needed &= (rows >= point_start) & (rows < point_end)
            matches = np.flatnonzero(needed)
            if len(matches):
                start, end = start + int(matches[0]), start + int(matches[-1]) + 1
            else:
                start = end
        keys = [key for key, box in self.visibility_boxes.items() if box.isChecked()]
        times, values = self._read_display(motor, start, end, keys)
        indices = np.arange(start, end)
        drawing = None
        if self._manual_x is not None and len(times):
            relative = times - (self._time_origin or 0.)
            drawing = (relative, values)
            lo, hi = self._manual_x
            keep = (relative >= lo - 1e-12) & (relative <= hi + 1e-12)
            values = {key: value[keep] for key, value in values.items()}
            times, indices = times[keep], indices[keep]
        elif seconds and len(times):
            keep = times >= times[-1] - self.seconds_spin.value() - 1e-12
            values = {key: value[keep] for key, value in values.items()}
            times = times[keep]
            indices = indices[keep]
        xs = times - (self._time_origin or 0.0)
        self._display_data = (xs, values)
        self._display_motor, self._display_indices = motor, indices
        pixels = max(100, int(self.plot.width()))
        draw_times, draw_values = drawing if drawing is not None else (xs, values)
        for key, curve in self._curves.items():
            if key in draw_values:
                draw_x, draw_y = peak_envelope(draw_times, draw_values[key], pixels)
                curve.setData(draw_x, draw_y, connect='finite')
            else:
                curve.setData([], [])
        for plot in self._new_y_plots:
            view = plot.getViewBox()
            view.enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)
            view.updateAutoRange()
            view.enableAutoRange(axis=pg.ViewBox.YAxis, enable=False)
        self._new_y_plots = []
        self._update_legend_values(motor)
        if self._manual_x is not None and self._fit_x:
            self._set_x_range(*self._manual_x)
        if len(xs):
            lo, hi = float(np.min(xs)), float(np.max(xs))
            if self._manual_x is None and (not self._paused or self._fit_x):
                self._set_x_range(lo, hi if hi > lo else lo + .001, padding=.015)
            self.range_label.setText('窗口 %.3f — %.3f s  ·  %d 点  ·  主机接收时间' % (lo, hi, len(xs)))
        else:
            self.range_label.setText('当前范围无样本' if total else '暂无数据；在左侧开始采集')
        self._fit_x = False
        self._update_slider(total)
        text = '冻结 · 可缩放' if self._paused else ('历史回溯' if self._offset else '跟随最新')
        self.view_badge.setText(text)
        self.view_badge.setStyleSheet(theme.badge_qss('idle' if self._paused else 'run'))
        self._analysis_signature = None
        elapsed = time.perf_counter() - started
        self._timings['render_last_s'] = elapsed
        self._timings['render_max_s'] = max(elapsed, self._timings['render_max_s'])

    def _update_slider(self, total):
        """Use an exact row window normally, a proportional time viewport after zoom.

        Duplicate timestamps retain row precision in point mode. Time navigation
        uses one million ticks like a scrollbar, avoiding timestamp quantization
        by sample interval. Signals are blocked while synchronizing the thumb.
        """
        motor = self.current_motor()
        base = self._display_base(motor)
        count = total - base
        times, _ = self._read_display(motor, base, total, [])
        times = times - (self._time_origin or 0.)
        domain = (float(np.min(times)), float(np.max(times))) if len(times) else (0., 0.)
        lo, hi = self.plot.viewRange()[0]
        displayed = self._display_data[0] if self._display_data else []
        zoomed = bool(len(displayed) and (lo > float(np.min(displayed)) + 1e-9 or
                                          hi < float(np.max(displayed)) - 1e-9))
        points = (self._manual_x is None and not zoomed and self.window_mode_combo.currentIndex() == 0)
        if domain[1] <= domain[0]:
            points = True  # All timestamps equal: only row counts can navigate.
        if points:
            page = count if self.window_mode_combo.currentIndex() == 1 else min(self._window, count)
            maximum = max(0, count - page)
            value = max(0, maximum - self._offset)
            self._navigation = dict(mode='points', maximum=maximum)
        else:
            span = domain[1] - domain[0]
            width = min(max(hi - lo, 0.), span)
            # Fitted timestamp windows have cosmetic plot padding, not extra data.
            if self._manual_x is None and not zoomed and self.window_mode_combo.currentIndex() == 1:
                width = min(self.seconds_spin.value(), span)
                lo = (float(np.max(displayed)) if len(displayed) else domain[1]) - width
            page = max(1, round(1000000 * width / span))
            maximum = 1000000 - page
            value = round(maximum * np.clip((lo - domain[0]) / max(span - width, 1e-12), 0, 1))
            self._navigation = dict(mode='time', maximum=maximum, domain=domain, width=width)
        self._updating = True
        self.slider.setRange(0, maximum)
        self.slider.setPageStep(max(1, page))
        self.slider.setSingleStep(max(1, page // 200))
        self.slider.setValue(value)
        self.slider.setEnabled(maximum > 0)
        self._updating = False
        self.navigation_row.setVisible(maximum > 0)
        self.history_start_label.setText('%.3f s' % domain[0])
        self.history_end_label.setText('%.3f s' % domain[1])
        end_name = '冻结末端' if self._paused else '实时最新'
        self.offset_label.setText(end_name if value == maximum else '历史窗口')
        self.slider.setToolTip('左：最早缓存；右：%s。滑块长度表示窗口比例；拖动先冻结，后台记录继续。' % end_name)

    def _update_legend_values(self, motor):
        _xs, values = self._display_data
        for _bit, key, _title, unit in protocol.TELEM_CHANNELS:
            data = values.get(key, [])
            value = data[-1] if len(data) else np.nan
            text = _fmt(value) if np.isfinite(value) else '—'
            self.channel_values[key].setText(text)
            self.channel_values[key].setToolTip('窗口末点：%s %s' % (text, unit))

    # ---------- 统计：原始点、当前可见范围与选区交集、5 Hz 刷新 ----------
    def _refresh_analysis(self):
        if not self._render_active or self._display_data is None:
            return
        started = time.perf_counter()
        xs, values = self._display_data
        lo, hi = self.plot.viewRange()[0]
        if len(xs):
            lo, hi = max(lo, float(xs.min())), min(hi, float(xs.max()))
        selected = self.selection_check.isChecked()
        if selected and self._regions:
            left, right = sorted(self._regions[0].getRegion())
            lo, hi = max(lo, left), min(hi, right)
        signature = (self._last_render, lo, hi, selected)
        if signature == self._analysis_signature:
            return
        self._analysis_signature = signature
        has_range = bool(len(xs) and hi >= lo)
        mode = '选区 ∩ 可见范围' if selected else '当前可见范围'
        self.analysis_label.setText('%s · %.3f—%.3f s · Δt %.3f s' %
            (mode, lo, hi, hi - lo) if has_range else mode + ' · 无样本')
        rows = []
        summaries = waveform_stats_many(xs, values, (lo, hi)) if has_range else {}
        for i, (_bit, key, title, unit) in enumerate(protocol.TELEM_CHANNELS):
            if key not in values:
                continue
            stats = summaries[key] if has_range else waveform_stats([], [])
            rows.append(dict(motor=self.current_motor(), channel=key, label=title, unit=unit,
                             range_kind=mode, start_s=lo if has_range else None,
                             end_s=hi if has_range else None, **stats))
        self._analysis_rows = rows
        self.stats_table.setRowCount(len(rows))
        colors = {c.key: theme.CURVE_COLORS[i % len(theme.CURVE_COLORS)]
                  for i, c in enumerate(protocol.TELEM_CHANNELS)}
        for row, stats in enumerate(rows):
            texts = [stats['label'] + (' / ' + stats['unit'] if stats['unit'] else '')]
            texts += [_stat_fmt(stats[k]) for k in ('latest', 'mean', 'rms', 'std', 'peak_to_peak', 'minimum', 'maximum')]
            texts.append('%d / %d' % (stats['count'], stats['total']))
            for col, text in enumerate(texts):
                item = self.stats_table.item(row, col)
                if item is None:
                    item = QTableWidgetItem()
                    item.setTextAlignment((Qt.AlignLeft if col == 0 else Qt.AlignRight) | Qt.AlignVCenter)
                    self.stats_table.setItem(row, col, item)
                item.setText(text)
                item.setForeground(QColor(colors[stats['channel']] if col == 0 else theme.TEXT))
                item.setToolTip(text)
        self.btn_export_stats.setEnabled(any(row['count'] for row in rows))
        elapsed = time.perf_counter() - started
        self._timings['analysis_last_s'] = elapsed
        self._timings['analysis_max_s'] = max(elapsed, self._timings['analysis_max_s'])

    # ---------- 原始样本游标与导出 ----------
    def cursor_snapshot(self, time_s):
        """Nearest displayed raw sample; no interpolation across units or missing values."""
        if self._display_data is None:
            return None
        xs, values = self._display_data
        if not len(xs) or not np.isfinite(time_s):
            return None
        index = int(np.argmin(np.abs(xs - time_s)))
        return dict(motor=self.current_motor(), time_s=float(xs[index]),
                    rx_monotonic=float(xs[index] + (self._time_origin or 0.0)),
                    values={key: float(data[index]) if np.isfinite(data[index]) else None
                            for key, data in values.items()})

    def _on_cursor_move(self, event):
        if not self._render_active:
            return
        position = event[0]
        for plot in self._plots:
            if plot.sceneBoundingRect().contains(position):
                sample = self.cursor_snapshot(plot.getViewBox().mapSceneToView(position).x())
                if sample is None:
                    return
                details = ['M%d · %.6f s' % (sample['motor'], sample['time_s'])]
                for channel in protocol.TELEM_CHANNELS:
                    if channel.key in sample['values']:
                        value = sample['values'][channel.key]
                        details.append('%s %s%s' % (channel.label,
                            '—' if value is None else _fmt(value),
                            (' ' + channel.unit) if channel.unit else ''))
                self.cursor_label.setText('游标原始点：' + ' · '.join(details))
                return

    def export_snapshot(self, kind='all'):
        """Copy raw rows before any dialog; window/selection use visible range intersection."""
        if kind not in ('all', 'window', 'selection'):
            raise ValueError('unknown export scope: %s' % kind)
        motor = self.current_motor()
        total = self._display_total(motor)
        keys = [key for _b, key, _l, _u in protocol.TELEM_CHANNELS]
        start = self._display_base(motor)
        rx, values = self._read_display(motor, start, total, keys)
        xs = rx - (self._time_origin or 0.0)
        keep = np.ones(len(rx), dtype=bool)
        if kind != 'all':
            # Timestamp equality is insufficient: batched rows can share a
            # timestamp across a point-window boundary. Retain exact raw rows.
            keep &= np.isin(np.arange(start, total), self._display_indices)
            if motor != self._display_motor:
                keep[:] = False
            lo, hi = self.plot.viewRange()[0]
            displayed = self._display_data[0] if self._display_data else []
            if len(displayed):
                lo, hi = max(lo, float(np.min(displayed))), min(hi, float(np.max(displayed)))
            else:
                keep[:] = False
            if kind == 'selection':
                if self.selection_check.isChecked() and self._regions:
                    left, right = sorted(self._regions[0].getRegion())
                    lo, hi = max(lo, left), min(hi, right)
                else:
                    keep[:] = False
            keep &= (xs >= lo) & (xs <= hi)
        result = dict(motor=motor, scope=kind, time_s=xs[keep].copy(),
                      rx_monotonic=rx[keep].copy(),
                      values={key: value[keep].copy() for key, value in values.items()})
        for array in [result['time_s'], result['rx_monotonic'], *result['values'].values()]:
            array.setflags(write=False)
        return result

    def _export_csv(self, kind='all'):
        snapshot = self.export_snapshot(kind)
        rx = snapshot['rx_monotonic']
        if not len(rx):
            self.stream_label.setText('该快照范围暂无样本；选中区间需先启用区间测量')
            return
        motor = snapshot['motor']
        keys = list(snapshot['values'])
        columns = [snapshot['time_s'], rx, np.full(len(rx), motor)] + [snapshot['values'][key] for key in keys]
        names = {'all': '完整缓存', 'window': '当前窗口', 'selection': '选中区间'}
        name = names[kind]
        path, _ = QFileDialog.getSaveFileName(self, '导出%s静态快照（原始点）' % name,
            'foc_waveform_M%d_%s.csv' % (motor, kind), 'CSV 文件 (*.csv)')
        if not path:
            return
        try:
            np.savetxt(path, np.column_stack(columns), delimiter=',',
                       header=','.join(['time_s', 'rx_monotonic', 'motor'] + keys),
                       comments='', fmt='%.17g')
        except (OSError, ValueError) as exc:
            QMessageBox.warning(self, '导出失败', str(exc))
            return
        self.stream_label.setText('已导出%s静态快照 %s（%d 原始点）' % (name, path, len(rx)))

    def _export_stats(self):
        self._refresh_analysis()
        if not any(row['count'] for row in self._analysis_rows):
            return
        # Capture before the modal dialog: the live stream may continue underneath.
        rows = [dict(row) for row in self._analysis_rows]
        path, _ = QFileDialog.getSaveFileName(self, '导出当前统计区间',
            'foc_statistics_M%d.csv' % self.current_motor(), 'CSV 文件 (*.csv)')
        if not path:
            return
        try:
            with open(path, 'w', encoding='utf-8-sig', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
        except OSError as exc:
            QMessageBox.warning(self, '导出失败', str(exc))
            return
        self.stream_label.setText('已导出 %d 通道统计：%s' % (len(rows), path))


def _stat_fmt(value):
    return '—' if value is None or not np.isfinite(value) else '%.5g' % value


def _fmt(value):
    magnitude = abs(value)
    if magnitude >= 1000:
        return '%.0f' % value
    if magnitude >= 100:
        return '%.1f' % value
    if magnitude >= 1:
        return '%.2f' % value
    return '%.4f' % value
