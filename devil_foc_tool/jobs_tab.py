"""Autotune, board Flash and atomic loop selections, separate from scopes."""
import json
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGroupBox,
    QLabel, QComboBox, QPushButton, QCheckBox, QProgressBar, QTableWidget,
    QTableWidgetItem, QHeaderView, QFileDialog, QMessageBox, QAbstractItemView)
import protocol as p


class JobsTab(QWidget):
    def __init__(self, client, parent=None):
        super().__init__(parent)
        self.client = client
        root = QVBoxLayout(self)
        self.cap_label = QLabel()
        root.addWidget(self.cap_label)
        tune = QGroupBox('自动整定 · 换相参数')
        layout = QVBoxLayout(tune)
        warning = QLabel('电机会转动：确认转子有允许转动的空间、限流正确，能够随时停止。\n'
                         '保守流程：电流校准 → 极对数/方向辨识 → 13 点零位细扫 → 双向复验 → 应用 RAM。')
        warning.setWordWrap(True)
        layout.addWidget(warning)
        row = QHBoxLayout()
        self.motor_combo = QComboBox()
        self.motor_combo.addItem('M0', 0)
        row.addWidget(self.motor_combo)
        row.addWidget(QLabel('Preset：保守（0）'))
        self.save_check = QCheckBox('成功后保存整板 Flash')
        row.addWidget(self.save_check)
        self.start_btn = QPushButton('开始自动整定')
        self.start_btn.setObjectName('Primary')
        self.start_btn.clicked.connect(self._start)
        row.addWidget(self.start_btn)
        self.cancel_btn = QPushButton('取消当前任务')
        self.cancel_btn.clicked.connect(client.cancel)
        row.addWidget(self.cancel_btn)
        refresh = QPushButton('查询状态')
        refresh.clicked.connect(client.refresh)
        row.addWidget(refresh)
        self.export_btn = QPushButton('导出结果 JSON')
        self.export_btn.clicked.connect(self._export)
        row.addWidget(self.export_btn)
        layout.addLayout(row)
        self.progress_label = QLabel('尚无任务')
        self.progress_label.setWordWrap(True)
        layout.addWidget(self.progress_label)
        self.progress = QProgressBar()
        self.progress.setRange(0, 100)
        layout.addWidget(self.progress)
        self.stage_hint = QLabel('进度由设备上报；百分比不等于运行状态。')
        self.stage_hint.setWordWrap(True)
        layout.addWidget(self.stage_hint)
        self.freshness_label = QLabel('等待设备任务状态')
        self.freshness_label.setWordWrap(True)
        layout.addWidget(self.freshness_label)
        self.result_label = QLabel('旧 → 新：尚无验证结果')
        self.result_label.setWordWrap(True)
        layout.addWidget(self.result_label)
        root.addWidget(tune)
        flash = QGroupBox('整板 Flash · 与本地 JSON 文件独立')
        fl = QVBoxLayout(flash)
        self.config_label = QLabel('Flash 状态未查询')
        self.config_label.setWordWrap(True)
        fl.addWidget(self.config_label)
        row = QHBoxLayout()
        self.save_btn = QPushButton('保存 RAM 到 Flash')
        self.load_btn = QPushButton('从 Flash 读取到 RAM')
        self.defaults_btn = QPushButton('恢复编译默认值到 RAM')
        for button, action in ((self.save_btn, 'save'), (self.load_btn, 'load'), (self.defaults_btn, 'defaults')):
            button.clicked.connect(lambda _checked=False, a=action: client.config_action(a))
            row.addWidget(button)
        fl.addLayout(row)
        fl.addWidget(QLabel('读取/默认值只改变 RAM，并要求重新电流校准；显式保存才更新 Flash。本地 profile JSON 导入/导出不会保存到设备 Flash。'))
        root.addWidget(flash)
        algorithms = QGroupBox('三环算法组合 · 停机原子应用')
        al = QVBoxLayout(algorithms)
        row = QHBoxLayout()
        self.algorithm_combos = []
        for title in ('电流环', '速度环', '位置环'):
            row.addWidget(QLabel(title))
            combo = QComboBox()
            for code, label in p.ALGO_NAMES.items():
                combo.addItem(label, code)
            self.algorithm_combos.append(combo)
            row.addWidget(combo)
        self.apply_btn = QPushButton('整组应用 RAM')
        self.apply_btn.clicked.connect(lambda: client.apply_algorithms(self.motor_combo.currentData(), *(c.currentData() for c in self.algorithm_combos)))
        row.addWidget(self.apply_btn)
        read = QPushButton('读取当前参数与 dt')
        read.clicked.connect(client.refresh_parameters.emit)
        row.addWidget(read)
        al.addLayout(row)
        self.dt_label = QLabel('电流 dt = 50 µs（本板 20 kHz）；速度/位置 dt：待读取速度环分频。增益在参数页编辑。')
        al.addWidget(self.dt_label)
        algorithm_hint = QLabel('切换算法不会换算或整定增益；先在参数页核对所选算法的参数。\n'
            'LADRC 的 wc × dt ≤ 0.5、wo × dt ≤ 0.5 只是离散参数检查，不代表电机稳定。'
            'SMC 与 PID 共用 Kp，边界层内增益为 Kp+k_switch/phi，无积分且仍可能有残差或抖振。')
        algorithm_hint.setWordWrap(True)
        al.addWidget(algorithm_hint)
        root.addWidget(algorithms)
        self.table = QTableWidget(13, 10)
        self.table.setHorizontalHeaderLabels(['候选', '有效/原因', '零位 rad', '误差 RMS rad', '速度 RMS rad/s', '电流 RMS A', '峰值 A', '饱和率', '样本', '耗时 ms'])
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.verticalHeader().hide()
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setAlternatingRowColors(True)
        for index in range(13):
            self.table.setItem(index, 0, QTableWidgetItem(str(index + 1)))
        root.addWidget(self.table, 1)
        client.changed.connect(self.update_state)
        self.motor_combo.currentIndexChanged.connect(self.update_state)
        self.update_state()
        self.observation_timer = QTimer(self)
        self.observation_timer.setInterval(500)
        self.observation_timer.timeout.connect(self.update_progress_context)
        self.observation_timer.start()

    def _start(self):
        # The motion notice is persistent and the labeled start button is the
        # user's single explicit action; no hidden second start is issued.
        self.client.start_tune(self.motor_combo.currentData(), self.save_check.isChecked())

    def update_state(self):
        client = self.client
        if client.caps:
            mask = client.caps['config_mask'] | client.caps['tune_mask']
            motors = [axis for axis in range(2) if mask & (1 << axis)] or [0]
            if [self.motor_combo.itemData(i) for i in range(self.motor_combo.count())] != motors:
                selected = self.motor_combo.currentData()
                self.motor_combo.blockSignals(True)
                self.motor_combo.clear()
                for axis in motors:
                    self.motor_combo.addItem('M%d' % axis, axis)
                self.motor_combo.setCurrentIndex(max(0, self.motor_combo.findData(selected)))
                self.motor_combo.blockSignals(False)
        self.cap_label.setText(client.notice)
        ready = not client.busy and client.config is not None
        self.start_btn.setEnabled(ready and client.supports(p.CAP_AUTOTUNE, self.motor_combo.currentData(), 'tune_mask'))
        self.save_check.setEnabled(ready and client.supports(p.CAP_FLASH))
        self.cancel_btn.setEnabled(bool(client.session and client.session.active and not client.session.cancel_sent and client.supports(p.CAP_CANCEL)))
        for button in (self.save_btn, self.load_btn, self.defaults_btn):
            button.setEnabled(ready and client.supports(p.CAP_FLASH))
        self.apply_btn.setEnabled(ready and client.supports(p.CAP_PROFILES, self.motor_combo.currentData()))
        for combo in self.algorithm_combos:
            combo.setEnabled(self.apply_btn.isEnabled())
        config = client.config
        if config:
            saved = str(config['saved_revision']) if config['flags'] & 2 else '未知/不可比较'
            self.config_label.setText('RAM revision %d · dirty %s · 已保存 revision %s · generation %d · 有记录 %s\n上电载入：%s · 最后保存：%s · busy %s' % (
                config['ram_revision'], '是' if config['flags'] & 1 else '否', saved, config['generation'],
                '是' if config['flags'] & 4 else '否', '回退有效旧记录' if config['boot_load_result'] == 9 else p.STORE_RESULT_NAMES.get(config['boot_load_result'], '?'),
                p.STORE_RESULT_NAMES.get(config['last_save_result'], '?'), bool(config['busy'])))
        else:
            self.config_label.setText('Flash 状态未确认；不能把本地 JSON 或命令受理视为已保存')
        session = client.session
        self.export_btn.setEnabled(session is not None)
        if not session:
            self.update_progress_context()
            return
        status = session.status or {}
        self.progress_label.setText('boot %08X · #%08X · %s · 候选 %s/%s · %.1f s' % (session.boot, session.request_id, session.message,
            '—' if status.get('candidate_index', 255) == 255 else status['candidate_index'] + 1,
            status.get('candidate_total', 13), status.get('elapsed_ms', 0) / 1000.))
        self.progress.setValue(status.get('progress', 0))
        self.update_progress_context()
        summary = session.pages.get(0)
        if summary:
            self.result_label.setText('旧 → 新：极对数 %d → %d；方向 %+d → %+d；零位 %.6f → %.6f rad；有效 %s → %s\n误差 RMS %.5g rad · 速度 RMS %.5g rad/s · 电流 RMS %.5g A · 峰值 %.5g A' % (
                summary['old_pp'], summary['new_pp'], summary['old_dir'], summary['new_dir'], summary['old_offset'], summary['new_offset'], bool(summary['old_valid']), bool(summary['new_valid']), summary['error_rms'], summary['speed_rms'], summary['current_rms'], summary['peak_current']))
        else:
            self.result_label.setText('旧 → 新：结果页尚未确认')
        for index in range(13):
            candidate = session.pages.get(index + 1)
            for column in range(1, 10):
                self.table.setItem(index, column, QTableWidgetItem('—'))
            if not candidate:
                continue
            values = [('%s / %s' % ('通过' if candidate['valid'] else '无效', p.JOB_REASON_NAMES.get(candidate['reason'], '?')))]
            values += ['%.5g' % candidate[key] for key in ('offset', 'error_rms', 'speed_rms', 'current_rms', 'peak_current', 'saturation_ratio')]
            values += [str(candidate['samples']), str(candidate['elapsed_ms'])]
            for column, text in enumerate(values, 1):
                self.table.setItem(index, column, QTableWidgetItem(text))

    def update_progress_context(self):
        session = self.client.session
        if not session:
            self.progress.setFormat('%p%')
            self.stage_hint.setText('进度由设备上报；百分比不等于运行状态。')
            self.freshness_label.setText('等待设备任务状态')
            return
        status = session.status or {}
        state, stage = status.get('state'), status.get('stage')
        name = p.JOB_STATE_NAMES.get(state, session.outcome)
        self.progress.setFormat(name + ' · %p%')
        self.progress.setStyleSheet('QProgressBar::chunk { background: #dc3545; }' if state == 4 else
                                    'QProgressBar::chunk { background: #c88720; }' if state == 5 else '')
        if state in (3, 4, 5):
            self.stage_hint.setText('任务已结束：%s。停在 %d%% 是终止位置，不是仍在等待。' %
                                   (session.message, status.get('progress', 0)))
        else:
            hints = {1: '预检：检查母线、轴状态及配置。', 2: '电流校准：等待采样完成。',
                     3: '辨识：缓慢拖动转子，采集方向和极对数；完成后进入零位保持。',
                     4: '零位保持：等待角度稳定窗口，尚未开始细扫。',
                     5: '细扫：依次测试 13 个候选及双向往返，候选可能因不合格而跳过。',
                     6: '复验：重新检查最佳候选，合格后才应用 RAM。',
                     7: '提交 RAM：等待固件原子应用结果。', 8: '保存 Flash：等待设备终态，不重复保存。',
                     9: '恢复：等待设备停止并恢复原配置。'}
            self.stage_hint.setText(hints.get(stage, '等待设备确认阶段；动作不会自动重发。'))
        observation = self.client.observation()
        age = observation['reply_age_s']
        if not self.client.online:
            text = '连接已断开；显示最后收到的状态，结果可能未知。'
        elif age is None:
            text = '尚未收到当前任务状态；可查询或 STOP，勿重复开始。'
        elif session.active and age > 1.5:
            text = '已 %.1f s 未收到匹配任务回复；当前进度可能过期，结果待确认。可查询或 STOP。' % age
        else:
            text = '最近匹配回复 %.1f s 前 · 本阶段已观察 %.1f s · 设备累计 %.1f s' % (
                age, observation['stage_observed_s'], status.get('elapsed_ms', 0)/1000.)
        self.freshness_label.setText(text)

    def on_parameter(self, motor, pid, value):
        if motor != self.motor_combo.currentData():
            return
        if pid in (0x0116, 0x0117, 0x0118):
            combo = self.algorithm_combos[pid - 0x0116]
            combo.setCurrentIndex(combo.findData(int(value)))
        if pid == 0x0129:
            self.dt_label.setText('电流 dt = 50 µs（本板 20 kHz）；速度/位置 dt = %.6g s（分频 %.0f）。增益在参数页编辑。' % (50e-6 * value, value))

    def export_report(self, path):
        if self.client.session:
            with open(path, 'w', encoding='utf-8') as stream:
                json.dump(dict(self.client.session.report(), observation=self.client.observation(), previous_boot_reports=self.client.previous_reports), stream, ensure_ascii=False, indent=2, allow_nan=False)

    def _export(self):
        path, _ = QFileDialog.getSaveFileName(self, '导出整定结果（本地文件）', 'autotune-result.json', 'JSON (*.json)')
        if path:
            try:
                self.export_report(path)
            except (OSError, ValueError) as exc:
                QMessageBox.warning(self, '导出失败', str(exc))
