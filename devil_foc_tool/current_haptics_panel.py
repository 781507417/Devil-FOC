"""Current-unit drafts. Edits/captures never send targets or start output."""
import math
from dataclasses import replace
from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QGridLayout, QHBoxLayout,
    QLabel, QPushButton, QDoubleSpinBox, QDial, QLineEdit)
import protocol
from current_impedance_codec import CurrentImpedanceTarget, TARGET_KEYS

KI = protocol.MOTOR_PARAM_CURRENT_IMPEDANCE_KI


class CurrentHapticsPanel(QWidget):
    read_requested = pyqtSignal(int)
    capture_requested = pyqtSignal(int)
    ki_apply_requested = pyqtSignal(int, float, object)
    changed = pyqtSignal()
    FIELD_INFO = (
        ('position_rad', '位置 / 锚点 (rad)', -1e6, 1e6, .01),
        ('stiffness_a_rad', '刚度 (A/rad)', 0., 10000., .05),
        ('damping_a_s_rad', '阻尼 (A·s/rad)', 0., 10000., .01),
        ('velocity_limit_rad_s', '限速 (rad/s)', .0001, 2000., .1),
        ('current_limit_a', '电流上限 (A)', .0001, 100., .05),
    )

    def __init__(self, parent=None):
        super().__init__(parent)
        self.client = None
        self.motor, self.mode = 0, 'hold'
        self._drafts, self._revisions, self._anchors, self._proofs = {}, {}, set(), {}
        self._pending = None
        self._session = 0
        self._client_identity = None
        self._capture_pending = None
        self._loading = False
        self._ki_drafts, self._ki_values, self._ki_notices = {}, {}, {}
        self._ki_transactions = None
        layout = QVBoxLayout(self); layout.setContentsMargins(0, 0, 0, 0); layout.setSpacing(5)
        self.description = QLabel(); self.description.setWordWrap(True); self.description.setObjectName('Caption')
        layout.addWidget(self.description)
        self.knob_row = QWidget(); knob_layout = QHBoxLayout(self.knob_row); knob_layout.setContentsMargins(0,0,0,0)
        self.damping_dial = QDial(); self.damping_dial.setRange(0, 1000)
        self.damping_dial.setNotchesVisible(True); self.damping_dial.setFixedSize(72,72)
        knob_layout.addWidget(self.damping_dial)
        knob_note = QLabel('阻尼旋钮\n0–1 A·s/rad\n仅改变草稿'); knob_note.setObjectName('Caption')
        knob_layout.addWidget(knob_note, 1); layout.addWidget(self.knob_row)
        grid = QGridLayout(); grid.setContentsMargins(0,0,0,0); grid.setVerticalSpacing(4)
        self.fields, self.labels = {}, {}
        for row, (key, label, lo, hi, step) in enumerate(self.FIELD_INFO):
            name = QLabel(label); spin = QDoubleSpinBox()
            spin.setDecimals(4); spin.setRange(lo,hi); spin.setSingleStep(step); spin.setMinimumWidth(100)
            spin.valueChanged.connect(self._edited)
            grid.addWidget(name,row,0); grid.addWidget(spin,row,1)
            self.fields[key], self.labels[key] = spin, name
        grid.setColumnStretch(1,1); layout.addLayout(grid)
        row = QHBoxLayout()
        self.capture_btn = QPushButton('取当前位置')
        self.read_btn = QPushButton('读取状态 / 限幅')
        row.addWidget(self.capture_btn); row.addWidget(self.read_btn); layout.addLayout(row)
        self.hint = QLabel(); self.hint.setWordWrap(True); self.hint.setObjectName('Caption'); layout.addWidget(self.hint)
        self.actual = QLabel('设备回读：未读取'); self.actual.setWordWrap(True); self.actual.setObjectName('Caption'); layout.addWidget(self.actual)
        self.ki_row = QWidget()
        ki_layout = QGridLayout(self.ki_row)
        ki_layout.setContentsMargins(0, 0, 0, 0)
        self.ki_edit = QLineEdit()
        ki_label = QLabel('Ki (A/(rad*s))')
        ki_label.setBuddy(self.ki_edit)
        self.ki_edit.setPlaceholderText('0–1000')
        self.ki_edit.setMinimumWidth(60)
        self.ki_apply_btn = QPushButton('应用 Ki')
        self.ki_hint = QLabel()
        self.ki_hint.setWordWrap(True)
        self.ki_hint.setObjectName('Caption')
        ki_layout.addWidget(ki_label, 0, 0)
        ki_layout.addWidget(self.ki_edit, 0, 1)
        ki_layout.addWidget(self.ki_apply_btn, 0, 2)
        ki_layout.addWidget(self.ki_hint, 1, 0, 1, 3)
        layout.addWidget(self.ki_row)
        self.ki_edit.textEdited.connect(self._ki_edited)
        self.ki_apply_btn.clicked.connect(self._apply_ki)
        self.capture_btn.clicked.connect(self.capture_position)
        self.read_btn.clicked.connect(lambda: self.read_requested.emit(self.motor))
        self.damping_dial.valueChanged.connect(lambda value: self.fields['damping_a_s_rad'].setValue(value / 1000.))
        self._load()

    def bind(self, client):
        self.client = client
        client.changed.connect(self.refresh); client.applied.connect(self._applied)
        self.refresh()

    def bind_ki(self, transactions, write_error):
        self._ki_transactions, self._ki_write_error = transactions, write_error
        transactions.value_received.connect(self._ki_read)
        transactions.write_confirmed.connect(self._ki_confirmed)
        transactions.failed.connect(self._ki_failed)
        self.refresh()

    def _ki_supported(self):
        return bool(self._ki_transactions and self.client and self.client.supports(self.motor)
                    and protocol.param_supported(KI, self.client.firmware))

    def _ki_edited(self, text):
        self._ki_drafts[self.motor] = (text, object())
        self._ki_notices.pop(self.motor, None)
        self.refresh()

    def _apply_ki(self):
        if not self._ki_supported() or self._ki_write_error(self.motor):
            return
        draft = self._ki_drafts.get(self.motor)
        if draft is None:
            return
        try:
            value = protocol.param_parse_input(KI, draft[0])
        except ValueError as exc:
            self._ki_notices[self.motor] = str(exc)
            self.refresh()
            return
        self._ki_notices.pop(self.motor, None)
        self.ki_apply_requested.emit(self.motor, value, draft)

    def _ki_read(self, motor, pid, value):
        if pid == KI:
            self._ki_values[motor] = value
            self.refresh()

    def _ki_confirmed(self, motor, pid, value, token):
        if pid == KI and self._ki_drafts.get(motor) == token:
            self._ki_drafts.pop(motor, None)
            self._ki_notices[motor] = 'Ki 已确认。请重新应用完整目标并等待回读，再手动启动。'

    def _ki_failed(self, motor, pid, reason):
        if pid == KI and motor in self._ki_drafts:
            self._ki_notices[motor] = reason
            self.refresh()

    def _refresh_ki(self):
        supported = self._ki_supported()
        self.ki_row.setVisible(supported)
        if self.mode == 'damping':
            damping = ('Ki 为 0 时仅提供阻尼；非零 Ki 会对零位的位置误差积分。'
                       if supported else '仅提供与转速相反的阻力；没有位置回弹。')
            self.description.setText(damping + ' 单位为电流，不需要 Kt。')
        if not supported:
            return
        motor = self.motor
        read = self._ki_values.get(motor)
        draft = self._ki_drafts.get(motor)
        display = '' if read is None else protocol.param_display(KI, read)
        text = draft[0] if draft else display
        if text != self.ki_edit.text():
            self.ki_edit.setText(text)
        error = self._ki_write_error(motor)
        self.ki_apply_btn.setEnabled(draft is not None and error is None)
        self.ki_apply_btn.setToolTip(error or '写入当前轴 Ki 到 RAM')
        status = self._ki_notices.get(motor) or error or ('草稿待应用' if draft else '设备值')
        self.ki_hint.setText('%s · 回读 %s\n同轴模式 5 共用 Ki。写入要求所有轴停止、无故障且输出关闭。'
                             % (status, display or '—'))

    def _key(self): return self.motor, self.mode

    def _default(self):
        return CurrentImpedanceTarget(stiffness_a_rad=3., damping_a_s_rad=.08,
                                      current_limit_a=.5, velocity_limit_rad_s=1.)

    def set_motor(self, motor):
        if self.motor != motor: self._capture_pending = None; self.motor = motor; self._load()

    def set_mode(self, mode):
        if mode not in ('hold', 'damping', 'position'): raise ValueError('Unknown haptics preset')
        if self.mode != mode: self._capture_pending = None; self.mode = mode; self._load()

    def _load(self):
        target = self._drafts.setdefault(self._key(), self._default())
        self._loading = True
        for key, spin in self.fields.items(): spin.setValue(getattr(target,key))
        self._loading = False
        self.fields['position_rad'].setReadOnly(self.mode == 'hold')
        for key in ('position_rad','stiffness_a_rad'):
            self.labels[key].setVisible(self.mode != 'damping'); self.fields[key].setVisible(self.mode != 'damping')
        self.knob_row.setVisible(self.mode == 'damping')
        self.capture_btn.setVisible(self.mode != 'damping')
        self.description.setText({'hold':'保持捕获的位置；刚度决定回弹，阻尼减缓运动。',
            'damping':'仅提供与转速相反的阻力；没有位置回弹。',
            'position':'柔顺位置：电流刚度控制；单圈最短路径。'}[self.mode] + ' 单位为电流，不需要 Kt。')
        self.refresh()

    def target(self):
        values = {key: spin.value() for key, spin in self.fields.items()}
        if self.mode == 'damping': values.update(position_rad=0., stiffness_a_rad=0.)
        return CurrentImpedanceTarget(velocity_rad_s=0., current_ff_a=0., **values)

    def _edited(self, *_):
        if self._loading: return
        self._drafts[self._key()] = self.target()
        self._revisions[self._key()] = self._revisions.get(self._key(),0) + 1
        self.refresh()

    def _fresh_state(self):
        state = self.client.axis_context.get(self.motor,(None,None,None))[0] if self.client else None
        return state if (state and state.get('_valid') and
            self.client.clock() - state.get('_received_at',0) <= 1.5 and math.isfinite(state.get('angle_mech',float('nan')))) else None

    def capture_position(self):
        if not self.client or not self.client.supports(self.motor): return
        self.invalidate_confirmation(self.motor)
        self._anchors.discard(self._key())
        self._capture_pending = dict(key=self._key(), session=self._session, identity=self._client_identity,
                                    requested_at=self.client.clock(), seq=None)
        self.capture_requested.emit(self.motor)
        self.refresh()

    def capture_queued(self, seq):
        if self._capture_pending and seq is not None: self._capture_pending['seq'] = seq

    def accept_capture_status(self, state, seq, generation, boot):
        item = self._capture_pending
        if (not item or item['seq'] is None or seq != item['seq'] or item['key'] != self._key()
            or item['session'] != self._session or item['identity'] != (generation,boot)):
            return
        stamp=state.get('_received_at',0)
        if (state.get('motor') != self.motor or not state.get('_valid') or
            stamp <= item['requested_at'] or not 0 <= self.client.clock()-stamp <= .25
            or not math.isfinite(state.get('angle_mech',float('nan')))):
            return
        feedback,when=self.client.axis_context.get(self.motor,(None,None,None))[1:]
        if (not feedback or when is None or self.client.clock()-when > 1.5 or
            feedback.get('boot') != boot or feedback.get('source') not in (0,1)):
            self._capture_pending=None
            self.hint.setText('先读取当前编码器反馈来源，再取当前位置。')
            return
        self._capture_pending=None
        self.fields['position_rad'].setValue(state['angle_mech'])
        self._anchors.add(self._key())
        self._edited()

    def error(self):
        if self._capture_pending: return '正在读取点击后的新鲜位置；未捕获、未下发目标'
        if self.mode == 'hold' and self._key() not in self._anchors: return '先取当前位置作为锚点；调节刚度不会移动锚点'
        target = self.target()
        if self.mode != 'damping' and target.stiffness_a_rad <= 0: return '位置保持需要正的电流刚度'
        if self.mode == 'damping' and target.damping_a_s_rad <= 0: return '阻尼为零时没有阻力；调节后再应用'
        return self.client.error(self.motor,target) if self.client else '等待固件 1.9 能力确认'

    def apply(self):
        if self.error() is not None: self.refresh(); return False
        target = self.target().normalized()
        intent = dict(key=self._key(), revision=self._revisions.get(self._key(),0),
            session=self._session, wire=target.pack(), identity=None)
        self._pending = intent
        ok = self.client.apply(self.motor,target)
        if ok and self.client.pending:
            item = self.client.pending
            intent['identity'] = item['boot'], item['generation'], item['request_id']
        elif not ok: self._pending = None
        self.refresh(); return ok

    def _applied(self, snapshot):
        intent = self._pending
        identity = snapshot['boot'], snapshot['generation'], snapshot['last_request']
        if not intent or intent['session'] != self._session or identity != intent['identity']: return
        actual = CurrentImpedanceTarget(**{key:snapshot[key] for key in TARGET_KEYS})
        if actual.pack() != intent['wire'] or snapshot['motor'] != intent['key'][0]: return
        self._proofs[snapshot['motor']] = dict(intent, config_revision=snapshot['revision'])
        self._pending = None; self.refresh()

    def start_error(self):
        if self._ki_supported() and self.motor in self._ki_drafts:
            return 'Ki 草稿未确认：请应用 Ki 并等待回读，再应用完整目标'
        if self._capture_pending: return '先等待新鲜位置捕获并应用目标'
        proof = self._proofs.get(self.motor)
        if (not proof or proof['key'] != self._key() or proof['revision'] != self._revisions.get(self._key(),0)
            or proof['wire'] != self.target().normalized().pack()): return '保持 / 阻尼目标仍是草稿：先应用并等待回读'
        snapshot = self.client.snapshots.get(self.motor) if self.client else None
        if (not snapshot or not snapshot['flags'] & 1 or snapshot['mode'] != 5
            or self.client.clock() - self.client.snapshot_times.get(self.motor,0) > 1.5):
            return '设备目标未确认或已清除；重新读取 / 应用'
        if (proof['identity'] != (snapshot['boot'], snapshot['generation'], snapshot['last_request'])
            or not self.client.config or proof['config_revision'] != self.client.config['ram_revision']
            or snapshot['revision'] != proof['config_revision']
            or CurrentImpedanceTarget(**{key:snapshot[key] for key in TARGET_KEYS}).pack() != proof['wire']):
            return '设备目标 / 配置已改变；重新应用当前草稿'
        state=self._fresh_state()
        if not state or state.get('mode') != 5: return '等待设备状态确认电流保持 / 阻尼模式'
        return self.client.error(self.motor, self.target())

    def invalidate_confirmation(self, motor=None, preserve_pending=False):
        if motor is None: self._proofs.clear()
        else: self._proofs.pop(motor, None)
        if not preserve_pending and self._pending and (motor is None or self._pending['key'][0] == motor): self._pending = None
        if not preserve_pending and self._capture_pending and (motor is None or self._capture_pending['key'][0] == motor): self._capture_pending=None
        self.refresh()

    def reset_session(self):
        self._ki_values.clear()
        self._ki_notices.clear()
        self._session += 1; self._anchors.clear(); self._capture_pending=None; self.invalidate_confirmation()

    def refresh(self, *_):
        if not hasattr(self,'hint'): return
        identity = (self.client.tracker.generation, (self.client.caps or {}).get('boot')) if self.client else None
        if identity != self._client_identity:
            self._client_identity = identity
            self._session += 1
            self._anchors.clear(); self._proofs.clear(); self._pending = None; self._capture_pending=None
            self._ki_values.clear()
            self._ki_notices.clear()
        if self._capture_pending and self.client.clock()-self._capture_pending['requested_at'] > 1.5:
            self._capture_pending=None
        self.damping_dial.blockSignals(True)
        self.damping_dial.setValue(min(1000,round(self.fields['damping_a_s_rad'].value()*1000)))
        self.damping_dial.blockSignals(False)
        self.capture_btn.setEnabled(bool(self.client and self.client.supports(self.motor) and not self._capture_pending))
        self.read_btn.setEnabled(bool(self.client and self.client.supports(self.motor)))
        error = self.error()
        confirmed = not error and self.start_error() is None
        self.hint.setText(error or ('当前目标已回读确认；修改后需再次应用。' if confirmed
                                   else '草稿可应用；一次提交完整目标，不自动启动。'))
        snapshot = self.client.snapshots.get(self.motor) if self.client else None
        if snapshot and snapshot['flags'] & 1:
            fresh = self.client.clock() - self.client.snapshot_times.get(self.motor,0) <= 1.5
            self.actual.setText('设备回读%s：位置 %.4g rad · 刚度 %.4g A/rad\n阻尼 %.4g A·s/rad · 电流上限 %.4g A\n电流目标 %.4g A · 误差 %.4g rad' %
                ('' if fresh else '（历史）', snapshot['position_rad'],snapshot['stiffness_a_rad'],snapshot['damping_a_s_rad'],snapshot['current_limit_a'],
                 snapshot['q_target_a'],snapshot['position_error_rad']))
        else: self.actual.setText('设备回读：未确认 / 目标已清除；输入框为草稿')
        self._refresh_ki()
        self.changed.emit()
