"""Feedback configuration and diagnostics, using the shared transaction client."""
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QLabel, QPushButton, QComboBox, QCheckBox, QDoubleSpinBox, QSpinBox,
    QTableWidget, QTableWidgetItem, QHeaderView, QGroupBox, QSplitter,
    QFileDialog, QScrollArea, QFrame)
from sensorless_codec import (FIELDS, FIELD_HELP, FAILURE_HINTS, FLAG_NAMES,
    FeedbackConfig, SOURCE_NAMES, OBSERVER_NAMES, PHASE_NAMES, FAILURE_NAMES,
    MODEL_KEYS, quality_gates, flux_from_torque_constant, flux_from_bemf)

# Ordered pipeline shown in the startup monitor (phase ids 0..7).
PHASE_ORDER = tuple(PHASE_NAMES[index] for index in range(8))

class SensorlessTab(QWidget):
    def __init__(self, client, parent=None, open_scope=None):
        super().__init__(parent)
        self.client = client
        self._loaded = None
        self._open_scope = open_scope
        self._phase_log = []
        layout = QVBoxLayout(self)
        header = QHBoxLayout()
        title = QLabel('无感反馈与观测器'); title.setObjectName('ScopeTitle')
        header.addWidget(title)
        header.addStretch()
        self.motor = QComboBox(); self.motor.addItem('M0', 0); self.motor.addItem('M1', 1)
        header.addWidget(self.motor)
        self.btn_read = QPushButton('回读整组配置')
        self.btn_status = QPushButton('刷新状态 / 查询事务')
        header.addWidget(self.btn_read); header.addWidget(self.btn_status)
        layout.addLayout(header)
        self.notice = QLabel(''); self.notice.setWordWrap(True); layout.addWidget(self.notice)
        split = QSplitter(Qt.Horizontal); layout.addWidget(split, 1)
        left = QGroupBox('配置候选 · 停机整组应用到 RAM'); split.addWidget(left)
        ll = QVBoxLayout(left)
        combos = QHBoxLayout()
        self.source = QComboBox()
        self.observer = QComboBox()
        for code, name in SOURCE_NAMES.items(): self.source.addItem(name, code)
        for code, name in OBSERVER_NAMES.items(): self.observer.addItem(name, code)
        combos.addWidget(QLabel('反馈来源')); combos.addWidget(self.source)
        combos.addWidget(QLabel('观测器')); combos.addWidget(self.observer)
        ll.addLayout(combos)
        self.table = QTableWidget(30, 4)
        self.table.setHorizontalHeaderLabels(('参数', '候选值', '单位', '设备值 / 差异'))
        self.table.verticalHeader().hide()
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch)
        self.table.horizontalHeader().setSectionResizeMode(3, QHeaderView.Stretch)
        self.table.setColumnWidth(1, 165)
        self.table.setColumnWidth(2, 90)
        for row, (_key, name, unit) in enumerate(FIELDS):
            for col, text in enumerate((name, '0', unit, '未回读')):
                item = QTableWidgetItem(text)
                if col != 1: item.setFlags(item.flags() & ~Qt.ItemIsEditable)
                if col == 0:
                    item.setToolTip(FIELD_HELP.get(_key, name))
                self.table.setItem(row, col, item)
        ll.addWidget(self.table)
        self.diff_label = QLabel('未回读；模型参数必须来自实测'); ll.addWidget(self.diff_label)
        self.model_warning = QLabel(''); self.model_warning.setWordWrap(True)
        self.model_warning.setStyleSheet('color:#B42318;'); ll.addWidget(self.model_warning)
        buttons = QHBoxLayout()
        self.btn_revert = QPushButton('恢复设备值')
        self.btn_apply = QPushButton('整组暂存并应用')
        self.btn_apply.setObjectName('Primary')
        self.btn_abort = QPushButton('中止暂存')
        for button in (self.btn_revert, self.btn_apply, self.btn_abort): buttons.addWidget(button)
        ll.addLayout(buttons)
        files = QHBoxLayout()
        self.btn_import = QPushButton('导入候选 JSON')
        self.btn_export = QPushButton('导出候选 JSON')
        files.addWidget(self.btn_import); files.addWidget(self.btn_export)
        ll.addLayout(files)
        helper = QGroupBox('模型换算（估算，仍须实测核验）'); ll.addWidget(helper)
        hgrid = QGridLayout(helper)
        self.kt_input = QDoubleSpinBox(); self.kt_input.setRange(0.0001, 1000.0); self.kt_input.setDecimals(5); self.kt_input.setValue(0.0)
        self.pairs_input = QSpinBox(); self.pairs_input.setRange(1, 100); self.pairs_input.setValue(7)
        self.btn_calc_kt = QPushButton('Kt → ψf')
        self.bemf_input = QDoubleSpinBox(); self.bemf_input.setRange(0.0001, 1000.0); self.bemf_input.setDecimals(4); self.bemf_input.setValue(0.0)
        self.bemf_speed_input = QDoubleSpinBox(); self.bemf_speed_input.setRange(0.01, 100000.0); self.bemf_speed_input.setDecimals(2); self.bemf_speed_input.setValue(100.0)
        self.btn_calc_bemf = QPushButton('反电势 → ψf')
        hgrid.addWidget(QLabel('Kt (Nm/A)'), 0, 0); hgrid.addWidget(self.kt_input, 0, 1)
        hgrid.addWidget(QLabel('极对数'), 0, 2); hgrid.addWidget(self.pairs_input, 0, 3)
        hgrid.addWidget(self.btn_calc_kt, 0, 4)
        hgrid.addWidget(QLabel('线线反电势 (Vrms)'), 1, 0); hgrid.addWidget(self.bemf_input, 1, 1)
        hgrid.addWidget(QLabel('机械转速 (rad/s)'), 1, 2); hgrid.addWidget(self.bemf_speed_input, 1, 3)
        hgrid.addWidget(self.btn_calc_bemf, 1, 4)
        helper_note = QLabel('ψf = Kt/(1.5·p) 或 ψf = E_ll·√2/(√3·p·ω)。换算只填候选，不改变设备。')
        helper_note.setWordWrap(True); hgrid.addWidget(helper_note, 2, 0, 1, 5)
        # Right column: scrollable runtime monitor.
        right_scroll = QScrollArea(); right_scroll.setWidgetResizable(True)
        right_scroll.setFrameShape(QFrame.NoFrame)
        right = QWidget(); right_scroll.setWidget(right); rl = QVBoxLayout(right)
        rl.setContentsMargins(0, 0, 0, 0)
        split.addWidget(right_scroll)
        runtime = QGroupBox('运行与锁定'); rl.addWidget(runtime)
        runtime_layout = QVBoxLayout(runtime)
        self.status_label = QLabel('尚无有效状态'); self.status_label.setWordWrap(True)
        self.flags_label = QLabel('估计 / 锁定 / 参考：不可用'); self.flags_label.setWordWrap(True)
        self.compare_label = QLabel('编码器参考对比不可用'); self.compare_label.setWordWrap(True)
        for label in (self.status_label, self.flags_label, self.compare_label): runtime_layout.addWidget(label)
        monitor = QGroupBox('启动监视 · 约 2 Hz 状态刷新'); rl.addWidget(monitor)
        monitor_layout = QVBoxLayout(monitor)
        self.phase_label = QLabel('阶段流水：—'); self.phase_label.setWordWrap(True)
        self.phase_log = QLabel('阶段历史：—'); self.phase_log.setWordWrap(True)
        self.monitor_label = QLabel('估计数值：尚无有效状态'); self.monitor_label.setWordWrap(True)
        self.hint_label = QLabel(''); self.hint_label.setWordWrap(True)
        self.hint_label.setStyleSheet('color:#B42318;')
        for label in (self.phase_label, self.phase_log, self.monitor_label, self.hint_label):
            monitor_layout.addWidget(label)
        self.gates_table = QTableWidget(5, 4)
        self.gates_table.setHorizontalHeaderLabels(('质量门', '当前', '阈值', '判定'))
        self.gates_table.verticalHeader().hide()
        self.gates_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch)
        self.gates_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.gates_table.setMaximumHeight(172)
        for row, name in enumerate(('最低反电势', 'PLL 相位误差', '电流残差', '磁链幅值偏差', '运行电角速度')):
            for col, text in enumerate((name, '—', '—', '—')):
                item = QTableWidgetItem(text)
                self.gates_table.setItem(row, col, item)
        monitor_layout.addWidget(self.gates_table)
        gates_note = QLabel('门槛取自设备回读配置；仅诊断显示，判定以固件为准。\n饱和率/母线步进/交接角差请用波形页预设观察。')
        gates_note.setWordWrap(True); monitor_layout.addWidget(gates_note)
        start = QGroupBox('显式无感启动'); rl.addWidget(start); grid = QGridLayout(start)
        self.mode = QComboBox(); self.mode.addItem('电流', 0); self.mode.addItem('速度', 2)
        self.direction = QComboBox(); self.direction.addItem('正向 +1', 1); self.direction.addItem('反向 -1', -1)
        self.target = QDoubleSpinBox(); self.target.setRange(-2000, 2000); self.target.setDecimals(4); self.target.setValue(0)
        self.allow_calibration = QCheckBox('需要时允许电流校准')
        for row, (name, widget) in enumerate((('控制模式',self.mode), ('启动方向',self.direction), ('带符号目标',self.target))):
            grid.addWidget(QLabel(name), row, 0); grid.addWidget(widget, row, 1)
        grid.addWidget(self.allow_calibration,3,0,1,2)
        self.btn_start = QPushButton('启动一次'); self.btn_start.setObjectName('Primary')
        self.btn_stop = QPushButton('STOP'); self.btn_stop.setObjectName('Danger')
        grid.addWidget(self.btn_start,4,0); grid.addWidget(self.btn_stop,4,1)
        wave = QGroupBox('波形联动'); rl.addWidget(wave)
        wave_layout = QVBoxLayout(wave)
        self.btn_scope_handover = QPushButton('查看无感启动交接波形')
        self.btn_scope_quality = QPushButton('查看无感质量波形')
        self.btn_scope_handover.setToolTip('切到波形页并应用「无感启动交接」预设：控制角/交接角差/估计角/Iq 目标')
        self.btn_scope_quality.setToolTip('切到波形页并应用「无感质量」预设：反电势/磁链/残差')
        wave_layout.addWidget(self.btn_scope_handover); wave_layout.addWidget(self.btn_scope_quality)
        note = QLabel('启动前确认转子已静止。目标符号须匹配方向。\n反转应先 STOP，再明确选择新方向启动。\n不提供零速保持或无感绝对位置。\n\nRs / Ls 为每相值，磁链需独立核验。\n默认编码器；未完成模型不能启用观测或无感。\n整组应用不写 Flash；需要时在「整定与 Flash」显式保存。\n\n灰色间断代表当拍缺失，不参与统计。')
        note.setWordWrap(True); rl.addWidget(note); rl.addStretch()
        split.setSizes([800,460])
        self.btn_read.clicked.connect(self.read)
        self.btn_status.clicked.connect(self.refresh)
        self.btn_apply.clicked.connect(self.apply)
        self.btn_abort.clicked.connect(client.abort)
        self.btn_stop.clicked.connect(lambda: client.stop(self.axis))
        self.btn_start.clicked.connect(self.start)
        self.btn_revert.clicked.connect(self.load_values)
        self.btn_import.clicked.connect(self.import_dialog)
        self.btn_export.clicked.connect(self.export_dialog)
        self.btn_calc_kt.clicked.connect(self.calc_flux_from_kt)
        self.btn_calc_bemf.clicked.connect(self.calc_flux_from_bemf)
        self.btn_scope_handover.clicked.connect(lambda: self.jump_scope('无感启动交接'))
        self.btn_scope_quality.clicked.connect(lambda: self.jump_scope('无感质量'))
        self.motor.currentIndexChanged.connect(self.axis_changed)
        self.table.itemChanged.connect(self.update_diffs)
        self.source.currentIndexChanged.connect(self.update_diffs)
        self.observer.currentIndexChanged.connect(self.update_diffs)
        client.changed.connect(self.update_state)
        self.update_state()

    @property
    def axis(self): return self.motor.currentData()

    def apply_motor_count(self, count):
        self.motor.model().item(1).setEnabled(count > 1)
        if self.axis >= count: self.motor.setCurrentIndex(0)

    def candidate(self):
        return FeedbackConfig(self.source.currentData(), self.observer.currentData(),
            tuple(float(self.table.item(row,1).text()) for row in range(30)))

    def jump_scope(self, preset):
        if callable(self._open_scope):
            self._open_scope(preset, self.axis)

    def _fill_flux(self, value):
        self.table.blockSignals(True)
        self.table.item(2,1).setText('%.9g' % value)
        self.table.blockSignals(False)
        self.update_diffs()
        self.notice.setText('ψf 估算 %.6g Wb 已填入候选；仍须独立核验，整组应用后才改变设备 RAM' % value)

    def calc_flux_from_kt(self):
        try:
            self._fill_flux(flux_from_torque_constant(self.kt_input.value(), self.pairs_input.value()))
        except ValueError as exc:
            self.notice.setText(str(exc))

    def calc_flux_from_bemf(self):
        try:
            self._fill_flux(flux_from_bemf(self.bemf_input.value(), self.bemf_speed_input.value(), self.pairs_input.value()))
        except ValueError as exc:
            self.notice.setText(str(exc))

    def update_diffs(self, *_):
        config = self.client.configs.get(self.axis)
        count = 0
        self.table.blockSignals(True)
        try:
            candidate = self.candidate()
            if config:
                count = int(candidate.source != config.source) + int(candidate.observer != config.observer)
            for row in range(30):
                changed = bool(config and candidate.values[row] != config.values[row])
                count += changed
                self.table.item(row,3).setText(('%.8g%s' % (config.values[row], ' → 待应用' if changed else '')) if config else '未回读')
                self.table.item(row,1).setBackground(QColor('#FFF3CC' if changed else '#FFFFFF'))
            self.diff_label.setText('%d 项暂存差异 · CRC %08X' % (count, candidate.crc) if config else '未回读；先读取设备整组配置')
            unmeasured = [FIELDS[row][1] for row, (key, _, _) in enumerate(FIELDS)
                          if key in MODEL_KEYS and not candidate.values[row]]
            if unmeasured:
                self.model_warning.setText('模型未测量：%s 为 0；未填实测值无法启用观测/纯无感。' % '、'.join(unmeasured))
            else:
                self.model_warning.setText('')
        except (ValueError, OverflowError) as exc:
            self.diff_label.setText('候选数值非法：%s' % exc)
        finally: self.table.blockSignals(False)

    def load_values(self):
        config = self.client.configs.get(self.axis)
        if not config: return
        self.table.blockSignals(True)
        self.source.setCurrentIndex(config.source); self.observer.setCurrentIndex(config.observer)
        for row,value in enumerate(config.values): self.table.item(row,1).setText('%.9g' % value)
        self.table.blockSignals(False)
        self._loaded = self.axis, config.pack()
        self.update_diffs()

    def save_candidate(self, path):
        import json
        from pathlib import Path
        Path(path).write_text(json.dumps(self.candidate().to_dict(), ensure_ascii=False,
                                        indent=2, allow_nan=False) + '\n', encoding='utf-8')

    def load_candidate(self, path):
        import json
        from pathlib import Path
        config = FeedbackConfig.from_dict(json.loads(Path(path).read_text(encoding='utf-8-sig')))
        self.table.blockSignals(True)
        self.source.setCurrentIndex(config.source); self.observer.setCurrentIndex(config.observer)
        for row, value in enumerate(config.values): self.table.item(row,1).setText('%.9g' % value)
        self.table.blockSignals(False)
        self.update_diffs()
        self.notice.setText('JSON 已载入本地候选；整组应用后才改变设备 RAM')

    def import_dialog(self):
        path, _ = QFileDialog.getOpenFileName(self, '导入本地候选', '', 'JSON (*.json)')
        if path:
            try: self.load_candidate(path)
            except (ValueError, OSError, TypeError) as exc: self.notice.setText(str(exc))

    def export_dialog(self):
        path, _ = QFileDialog.getSaveFileName(self, '导出本地候选', 'feedback-config.json', 'JSON (*.json)')
        if path:
            try: self.save_candidate(path)
            except (ValueError, OSError) as exc: self.notice.setText(str(exc))

    def axis_changed(self):
        self.client._read_motor = self.axis
        self._loaded = None
        self._phase_log = []
        self.load_values(); self.refresh(); self.update_state()

    def read(self): self.client.read_config(self.axis)
    def refresh(self): self.client.read_status(self.axis); self.client.query()

    def apply(self):
        try:
            if not self.client.apply_config(self.axis, self.candidate()):
                self.notice.setText('未下发；需要完整状态、能力和停机配置快照')
        except ValueError as exc: self.notice.setText(str(exc))

    def start(self):
        if not self.client.start(self.axis,self.mode.currentData(),self.target.value(),self.direction.currentData(),self.allow_calibration.isChecked()):
            self.notice.setText(self.client.notice + '；未下发启动，请检查来源/状态/目标方向')

    def _phase_pipeline(self, phase):
        if phase is None or phase not in PHASE_NAMES:
            return '阶段流水：—'
        marks = ['【%s】' % PHASE_NAMES[phase] if index == phase else PHASE_NAMES[index]
                 for index in range(len(PHASE_ORDER))]
        return '阶段流水：%s' % ' → '.join(marks)

    def _update_phase_log(self, status):
        phase = status.get('phase')
        if phase is None:
            return
        if not self._phase_log or self._phase_log[-1][1] != phase:
            self._phase_log.append((self.client.clock(), phase))
            self._phase_log = self._phase_log[-6:]
        text = ' · '.join('%s@%.1fs' % (PHASE_NAMES.get(item, item), max(0.0, self.client.clock() - when))
                          for when, item in self._phase_log)
        self.phase_log.setText('阶段历史：%s' % text)

    def _update_monitor(self, status, config):
        self.phase_label.setText(self._phase_pipeline(status.get('phase') if status else None))
        if not status:
            self.monitor_label.setText('估计数值：尚无有效状态')
            self._clear_gates()
            return
        flags = status.get('flags', 0)
        if flags & 1:
            values = [status.get(key, 0.0) for key in
                      ('observer_angle','observer_speed','observer_emf','observer_flux',
                       'observer_phase_error','observer_residual','observer_v_alpha','observer_v_beta')]
            self.monitor_label.setText('估计数值（以 flags 判有效）\n电角 %.4f rad · 电角速度 %.3f rad/s\n反电势 %.4f V · 磁链 %.6f Wb\nPLL 相位误差 %.5f rad · 残差 %.5f A\nvα %.4f V · vβ %.4f V' % tuple(values))
        else:
            self.monitor_label.setText('估计数值：当拍估计无效（启动期常见；观测角/交接角差见波形页）')
        available, rows = quality_gates(status, config) if config else (False, ())
        self.gates_table.setEnabled(bool(available))
        for row, (label, value, op, limit, ok, unit) in enumerate(rows):
            self.gates_table.item(row,0).setText(label)
            self.gates_table.item(row,1).setText('%.5g%s' % (value, ' '+unit if unit else ''))
            self.gates_table.item(row,2).setText('%s %.5g%s' % (op, limit, ' '+unit if unit else ''))
            item = self.gates_table.item(row,3)
            item.setText('通过' if ok else '超限')
            item.setBackground(QColor('#D9F2D9' if ok else '#FBE3E5'))
            item.setForeground(QColor('#1B5E20' if ok else '#B42318'))
        if not available:
            self._clear_gates()

    def _clear_gates(self):
        for row in range(5):
            self.gates_table.item(row,1).setText('—')
            self.gates_table.item(row,2).setText('—')
            item = self.gates_table.item(row,3)
            item.setText('—')
            item.setBackground(QColor('#FFFFFF'))
            item.setForeground(QColor('#000000'))

    def update_state(self):
        c = self.client
        self.notice.setText(c.notice)
        ready = c.ready(self.axis)
        status = c.statuses.get(self.axis)
        config = c.configs.get(self.axis)
        self.btn_read.setEnabled(c.supports(self.axis) and bool(c.config))
        self.btn_status.setEnabled(c.supports(self.axis))
        self.btn_apply.setEnabled(ready and self.axis in c.configs)
        self.btn_start.setEnabled(c.can_start(self.axis))
        self.btn_stop.setEnabled(c.tracker.online)
        self.btn_abort.setEnabled(bool(c.txn and c.caps))
        self.btn_revert.setEnabled(self.axis in c.configs and not c.busy)
        self.btn_import.setEnabled(not c.busy)
        has_scope = callable(self._open_scope)
        self.btn_scope_handover.setEnabled(has_scope)
        self.btn_scope_quality.setEnabled(has_scope)
        self.table.setEnabled(not c.busy); self.source.setEnabled(not c.busy); self.observer.setEnabled(not c.busy)
        if status:
            self.status_label.setText('%s · %s\n阶段：%s · 原因：%s\nboot %08X · revision %d · run #%d · 连续锁定 %d ms' %
                (SOURCE_NAMES[status['source']],OBSERVER_NAMES[status['observer']],PHASE_NAMES[status['phase']],FAILURE_NAMES[status['reason']],
                 status['boot'],status['revision'],status['run_id'],status.get('locked_ms',0)))
            flags = status['flags']
            self.flags_label.setText('标志：%s' % (' · '.join(name for bit, name in FLAG_NAMES.items() if flags & bit) or '无'))
            self.compare_label.setText(('编码器参考对比\n电角误差 %.5g rad · 速度误差 %.5g rad/s' % (status.get('angle_error',0), status.get('speed_error',0))) if flags & 8 else '编码器参考对比不可用')
            self._update_phase_log(status)
            reason = status.get('reason')
            if status.get('phase') == 7 or reason:
                self.hint_label.setText('排查：%s' % FAILURE_HINTS.get(reason, '未知原因码 %s' % reason))
            else:
                self.hint_label.setText('')
        else:
            self.status_label.setText('尚无当前会话的有效状态')
            self.flags_label.setText('估计 / 锁定 / 参考：不可用')
            self.compare_label.setText('编码器参考对比不可用')
            self.hint_label.setText('')
            self._phase_log = []
            self.phase_log.setText('阶段历史：—')
        self._update_monitor(status, config)
        if config and self._loaded is None: self.load_values()
        self.update_diffs()
