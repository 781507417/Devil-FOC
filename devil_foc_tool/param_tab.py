# -*- coding: utf-8 -*-
"""参数页：运行时读写电机/算法参数（掉电不保存），按环分组，支持枚举与只读。"""
from PyQt5.QtCore import pyqtSignal
from PyQt5.QtWidgets import (
    QFrame, QVBoxLayout, QHBoxLayout, QComboBox, QPushButton, QTableWidget,
    QTableWidgetItem, QAbstractItemView, QHeaderView, QMessageBox, QLabel,
    QLineEdit, QStyledItemDelegate,
)

import protocol
import theme

COL_NAME, COL_VALUE, COL_UNIT, COL_RANGE, COL_DESC = 0, 1, 2, 3, 4


class EnumDelegate(QStyledItemDelegate):
    """枚举参数使用下拉框编辑；普通参数保持默认编辑器。"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._pids = []       # 与表格行对应的参数 id

    def set_rows(self, pids):
        self._pids = pids

    def createEditor(self, parent, option, index):
        row = index.row()
        if 0 <= row < len(self._pids):
            spec = protocol.PARAMS[self._pids[row]]
            if spec['enum'] is not None and not spec['readonly']:
                combo = QComboBox(parent)
                for value in sorted(spec['enum']):
                    combo.addItem(spec['enum'][value], value)
                return combo
        return super().createEditor(parent, option, index)

    def setEditorData(self, editor, index):
        if isinstance(editor, QComboBox):
            row = index.row()
            text = index.model().data(index, 0) or ''  # Qt.DisplayRole
            # 显示文本形如 "LADRC (1)"，取标签部分解析
            candidate = text.split(' (')[0].strip()
            current = None
            for candidate in (candidate, text.strip()):
                try:
                    current = protocol.param_parse_input(self._pids[row],
                                                         candidate)
                    break
                except ValueError:
                    continue
            if current is not None:
                pos = editor.findData(current)
                if pos >= 0:
                    editor.setCurrentIndex(pos)
            return
        super().setEditorData(editor, index)

    def setModelData(self, editor, model, index):
        if isinstance(editor, QComboBox):
            model.setData(index, editor.currentData())  # 存数值
            return
        super().setModelData(editor, model, index)


class ParamTab(QFrame):
    param_get_requested = pyqtSignal(int, int)
    param_set_requested = pyqtSignal(int, int, float)

    def __init__(self, motor_count=2, parent=None):
        super().__init__(parent)
        self._pending_writes = {}
        self.transactions = None
        self._firmware = None
        self._motor_count = max(1, motor_count)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 4, 0, 0)
        layout.setSpacing(10)

        bar = QHBoxLayout()
        bar.setSpacing(8)
        bar.addWidget(QLabel('电机'))
        self.motor_combo = QComboBox()
        for m in range(self._motor_count):
            self.motor_combo.addItem('M%d' % m, m)
        self.motor_combo.currentIndexChanged.connect(
            lambda _: self._on_motor_switched())
        bar.addWidget(self.motor_combo)

        self.btn_read = QPushButton('读取全部')
        self.btn_read.clicked.connect(self._read_all)
        bar.addWidget(self.btn_read)
        self.btn_write = QPushButton('写入已修改项')
        self.btn_write.setObjectName('Primary')
        self.btn_write.clicked.connect(self._write_modified)
        bar.addWidget(self.btn_write)

        self.group_combo = QComboBox()
        self.group_combo.addItem('全部分组', None)
        for group in protocol.PARAM_GROUP_ORDER:
            self.group_combo.addItem(group, group)
        self.group_combo.currentIndexChanged.connect(lambda _: self._apply_filter())
        bar.addWidget(self.group_combo)

        self.filter_edit = QLineEdit()
        self.filter_edit.setPlaceholderText('搜索参数…')
        self.filter_edit.setMaximumWidth(200)
        self.filter_edit.textChanged.connect(self._apply_filter)
        bar.addWidget(self.filter_edit)

        bar.addStretch(1)
        hint = QLabel('写入只应用 RAM；保存/读取 Flash 在“整定与 Flash”页')
        hint.setObjectName('Muted')
        bar.addWidget(hint)
        layout.addLayout(bar)
        self.transaction_status = QLabel('未发送；写入需 ACK + 回读一致确认')
        layout.addWidget(self.transaction_status)

        card = QFrame()
        card.setObjectName('Card')
        card_layout = QVBoxLayout(card)
        card_layout.setContentsMargins(8, 8, 8, 8)

        self.table = QTableWidget(len(protocol.PARAMS), 5)
        self.table.setHorizontalHeaderLabels(['参数', '数值', '单位', '范围', '说明'])
        self.table.setAlternatingRowColors(True)
        self.table.verticalHeader().setVisible(False)
        self.table.horizontalHeader().setSectionResizeMode(
            QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setEditTriggers(QAbstractItemView.DoubleClicked |
                                   QAbstractItemView.EditKeyPressed)
        self.table.setShowGrid(False)
        self.table.verticalHeader().setDefaultSectionSize(30)

        self._row_pids = list(protocol.PARAMS_SORTED)
        muted = self.palette().mid()
        for row, pid in enumerate(self._row_pids):
            spec = protocol.PARAMS[pid]
            label = '[%s] %s' % (spec['group'], spec['name'])
            if spec['readonly']:
                label += ' (只读)'
            name_item = QTableWidgetItem(label)
            name_item.setData(0x0100, pid)   # Qt.UserRole
            name_item.setFlags(name_item.flags() & ~0x2)   # 名称只读
            self.table.setItem(row, COL_NAME, name_item)
            value_item = QTableWidgetItem('-')
            if spec['readonly'] or pid == protocol.MOTOR_PARAM_CURRENT_IMPEDANCE_KI:
                value_item.setFlags(value_item.flags() & ~0x2)
                value_item.setForeground(muted)
            if pid == protocol.MOTOR_PARAM_CURRENT_IMPEDANCE_KI:
                value_item.setToolTip('在波形页的模式 5 面板编辑和应用 Ki')
            self.table.setItem(row, COL_VALUE, value_item)
            unit_item = QTableWidgetItem(spec['unit'])
            unit_item.setFlags(unit_item.flags() & ~0x2)
            self.table.setItem(row, COL_UNIT, unit_item)
            range_text = '%.4g ~ %.4g' % (spec['lo'], spec['hi'])
            if spec.get('lo_open'):
                range_text = '(%.4g, %.4g]' % (spec['lo'], spec['hi'])
            if spec['enum'] is not None:
                range_text = ' / '.join(spec['enum'].values())
            range_item = QTableWidgetItem(range_text)
            range_item.setFlags(range_item.flags() & ~0x2)
            self.table.setItem(row, COL_RANGE, range_item)
            desc_item = QTableWidgetItem(spec['desc'])
            desc_item.setFlags(desc_item.flags() & ~0x2)
            self.table.setItem(row, COL_DESC, desc_item)
        self.table.itemChanged.connect(self._item_changed)

        self._delegate = EnumDelegate(self.table)
        self._delegate.set_rows(self._row_pids)
        self.table.setItemDelegateForColumn(COL_VALUE, self._delegate)

        card_layout.addWidget(self.table)
        layout.addWidget(card, 1)
        self._apply_filter()

    # ---------- 数据 ----------
    def current_motor(self):
        return self.motor_combo.currentData() or 0

    def _row_pid(self, row):
        return self.table.item(row, COL_NAME).data(0x0100)

    def bind_transactions(self, transactions):
        self.transactions = transactions
        transactions.value_received.connect(self.on_param_value)
        transactions.write_confirmed.connect(self._write_confirmed)
        transactions.failed.connect(self._transaction_failed)
        transactions.busy_changed.connect(self._busy_changed)

    def _busy_changed(self, busy):
        self.btn_read.setEnabled(not busy)
        self.btn_write.setEnabled(not busy)

    def _transaction_failed(self, motor, pid, reason):
        self.transaction_status.setText('M%d 0x%04X: %s（修改保留）' % (motor, pid, reason))

    def _write_confirmed(self, motor, pid, value, token):
        if self._pending_writes.get(pid) == token:
            del self._pending_writes[pid]
            self.table.blockSignals(True)
            item = self.table.item(self._row_pids.index(pid), COL_VALUE)
            item.setBackground(self.palette().base())
            item.setForeground(self.palette().text())
            self.table.blockSignals(False)
        self.transaction_status.setText('M%d 0x%04X 写入已 ACK + 回读确认' % (motor, pid))

    def _on_motor_switched(self):
        if self.transactions:
            self.transactions.cancel('切换电机，剩余批次已取消')
        self._pending_writes.clear()
        self.table.blockSignals(True)
        for row in range(len(self._row_pids)):
            item = self.table.item(row, COL_VALUE)
            item.setText('-')
            item.setBackground(self.palette().base())
            item.setForeground(self.palette().text())
        self.table.blockSignals(False)
        self._read_all()

    def _read_all(self):
        if self.transactions and not self.transactions.busy:
            self.transaction_status.setText('串行读取；本地未写修改不会被覆盖')
            for pid in self._row_pids:
                if protocol.param_supported(pid, self._firmware):
                    self.transactions.read(self.current_motor(), pid)

    def _item_changed(self, item):
        if item.column() != COL_VALUE:
            return
        row = item.row()
        pid = self._row_pid(row)
        if protocol.PARAMS[pid]['readonly'] or pid == protocol.MOTOR_PARAM_CURRENT_IMPEDANCE_KI:
            return
        motor = self.current_motor()
        self._pending_writes[pid] = (motor, item.text())
        self.table.blockSignals(True)
        item.setBackground(self.palette().highlight())
        item.setForeground(self.palette().highlightedText())
        self.table.blockSignals(False)

    def _write_modified(self):
        if not self.transactions or self.transactions.busy:
            return
        motor = self.current_motor()
        errors = []
        for pid, (pending_motor, text) in list(self._pending_writes.items()):
            spec = protocol.PARAMS[pid]
            if pending_motor != motor:
                errors.append('%s：属于 M%d，已跳过（切电机不会带过去）'
                              % (spec['name'], pending_motor))
                del self._pending_writes[pid]
                continue
            if spec['readonly']:
                del self._pending_writes[pid]
                errors.append('%s：只读参数' % spec['name'])
                continue
            try:
                value = protocol.param_parse_input(pid, text)
            except ValueError as exc:
                errors.append('%s：%s' % (spec['name'], exc))
                continue
            if not (spec['lo'] <= value <= spec['hi']):
                errors.append('%s：%.4g 超出 %.4g ~ %.4g'
                              % (spec['name'], value, spec['lo'], spec['hi']))
                continue
            self.transactions.write(motor, pid, value, (pending_motor, text))
        if errors:
            QMessageBox.warning(self, '部分参数未发送', '\n'.join(errors))

    def on_param_value(self, motor, pid, value):
        if motor != self.current_motor():
            return
        if pid not in protocol.PARAMS or pid in self._pending_writes:
            return
        for row in range(len(self._row_pids)):
            if self._row_pid(row) == pid:
                self.table.blockSignals(True)
                self.table.item(row, COL_VALUE).setText(
                    protocol.param_display(pid, value))
                self.table.blockSignals(False)
                return

    def _apply_filter(self, *_):
        needle = self.filter_edit.text().strip().lower()
        group = self.group_combo.currentData() if hasattr(self, 'group_combo') else None
        for row in range(len(self._row_pids)):
            pid = self._row_pid(row)
            spec = protocol.PARAMS[pid]
            searchable = '%s %s %s 0x%04x' % (spec['name'], spec['desc'],
                                              spec['group'], pid)
            visible = (protocol.param_supported(pid, self._firmware) and
                       (group is None or spec['group'] == group) and
                       ((not needle) or needle in searchable.lower()))
            self.table.setRowHidden(row, not visible)

    def set_firmware(self, firmware):
        self._firmware = firmware
        self.table.blockSignals(True)
        row = self._row_pids.index(protocol.MOTOR_PARAM_CURRENT_IMPEDANCE_KI)
        self.table.item(row, COL_VALUE).setText('-')
        self.table.blockSignals(False)
        self._apply_filter()

    def apply_motor_count(self, count):
        count = max(1, int(count))
        current = self.motor_combo.currentIndex()
        self.motor_combo.blockSignals(True)
        self.motor_combo.clear()
        for m in range(count):
            self.motor_combo.addItem('M%d' % m, m)
        self.motor_combo.setCurrentIndex(min(max(current, 0), count - 1))
        self.motor_combo.blockSignals(False)
