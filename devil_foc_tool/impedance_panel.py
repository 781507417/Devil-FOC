"""Explicit full-target impedance editor; drafts never transmit on change."""
import time
from PyQt5.QtCore import pyqtSignal
from PyQt5.QtWidgets import QGroupBox,QVBoxLayout,QGridLayout,QHBoxLayout,QLabel,QDoubleSpinBox,QPushButton
from impedance_codec import ImpedanceTarget,TARGET_KEYS
import protocol

class ImpedancePanel(QGroupBox):
    read_requested=pyqtSignal(int)
    start_requested=pyqtSignal(int)
    FIELD_INFO=(
        ('position_rad','目标位置','rad',-1000000.,1000000.,.05),
        ('velocity_rad_s','速度前馈','rad/s',-2000.,2000.,.1),
        ('torque_ff_nm','力矩前馈','Nm',-10000.,10000.,.001),
        ('stiffness_nm_rad','刚度 Kp','Nm/rad',0.,10000.,.01),
        ('damping_nm_s_rad','阻尼 Kd','Nm·s/rad',0.,10000.,.001),
        ('velocity_limit_rad_s','速度限幅','rad/s',.0001,2000.,.1),
        ('torque_limit_nm','力矩限幅','Nm',.0001,10000.,.001),
    )

    def __init__(self,motor,parent=None):
        super().__init__('混合阻抗 · 位置 + 速度前馈 + 力矩前馈',parent)
        self.motor=motor; self.client=None; self._start_intent=None
        layout=QVBoxLayout(self); layout.setSpacing(7)
        law=QLabel('τ = Kp × 最短位置误差 + Kd × (速度前馈 − 实际速度) + 力矩前馈\n'
                   'Kp 决定位置刚度，Kd 决定速度阻尼；两者均可为 0。')
        law.setWordWrap(True); law.setObjectName('Caption'); layout.addWidget(law)
        grid=QGridLayout(); grid.setHorizontalSpacing(10); grid.setVerticalSpacing(5)
        self.fields={}; defaults=ImpedanceTarget()
        for index,(key,label,unit,lo,hi,step) in enumerate(self.FIELD_INFO):
            row,col=divmod(index,2)
            caption=QLabel('%s (%s)'%(label,unit))
            spin=QDoubleSpinBox(); spin.setDecimals(4); spin.setRange(lo,hi)
            spin.setSingleStep(step); spin.setValue(getattr(defaults,key)); spin.setMinimumWidth(100)
            spin.valueChanged.connect(self.refresh)
            grid.addWidget(caption,row,col*2); grid.addWidget(spin,row,col*2+1)
            self.fields[key]=spin
        layout.addLayout(grid)
        buttons=QHBoxLayout()
        self.copy_btn=QPushButton('取当前位置')
        self.copy_btn.setToolTip('只更新位置草稿，保留速度/力矩前馈、刚度、阻尼和限幅')
        self.copy_btn.clicked.connect(self.copy_position)
        self.read_btn=QPushButton('读取状态 / 限幅')
        self.read_btn.clicked.connect(lambda: self.read_requested.emit(self.motor))
        self.apply_btn=QPushButton('应用完整目标'); self.apply_btn.setObjectName('Primary')
        self.apply_btn.clicked.connect(self.apply)
        for button in (self.copy_btn,self.read_btn,self.apply_btn): buttons.addWidget(button)
        layout.addLayout(buttons)
        self.start_btn=QPushButton('启动已确认的力矩阻抗目标')
        self.start_btn.clicked.connect(self._start)
        layout.addWidget(self.start_btn)
        self.hint=QLabel(); self.hint.setWordWrap(True); self.hint.setObjectName('Caption'); layout.addWidget(self.hint)
        self.receipt=QLabel('最近请求：尚未下发'); self.receipt.setWordWrap(True); layout.addWidget(self.receipt)
        self.actual=QLabel('设备回读：未读取'); self.actual.setWordWrap(True); self.actual.setObjectName('Caption'); layout.addWidget(self.actual)
        note=QLabel('位置按单圈最短角差控制。速度限幅在达到边界时抑制继续加速的力矩，仍允许制动；不保证外力/惯性下绝不超速。\n'
                    '仅 RAM 目标；停止、故障、校准或对齐会清除。先校准/对齐，再应用，最后按需启动。')
        note.setWordWrap(True); note.setObjectName('Caption'); layout.addWidget(note)
        self.refresh()

    def bind(self,client):
        self.client=client; client.changed.connect(self.refresh); self.refresh()

    def target(self): return ImpedanceTarget(**{key:spin.value() for key,spin in self.fields.items()})

    def copy_position(self):
        if self.client:
            state=self.client.axis_context.get(self.motor,(None,None,None))[0]
            if state and state.get('_valid') and self.client.clock()-state.get('_received_at',0)<=1.5:
                self.fields['position_rad'].setValue(state['angle_mech'])

    def apply(self):
        if self.client and self.client.apply(self.motor,self.target()):
            item=self.client.pending
            if item:
                self._start_intent=(item['boot'],item['request_id'],item['revision'],
                    self.client.tracker.generation,item['target'].pack())
        self.refresh()

    def start_error(self):
        if not self.client or not self._start_intent: return '先应用完整力矩阻抗目标并等待回读'
        client=self.client
        error=client.error(self.motor,self.target())
        if error: return error
        state=client.axis_context.get(self.motor,(None,None,None))[0]
        if not state or state['state']!=0 or state.get('mode')!=4 or not state.get('calibrated') or not state.get('aligned'):
            return '先停止、校准并对齐，再启动'
        snapshot=client.snapshots.get(self.motor)
        boot,request,revision,generation,wire=self._start_intent
        if (not snapshot or not snapshot['flags']&1 or snapshot['mode']!=4
            or client.clock()-client.snapshot_times.get(self.motor,0)>1.5
            or (snapshot['boot'],snapshot['last_request'],snapshot['revision'])!=(boot,request,revision)
            or client.tracker.generation!=generation or client.config['ram_revision']!=revision
            or self.target().normalized().pack()!=wire
            or ImpedanceTarget(**{key:snapshot[key] for key in TARGET_KEYS}).pack()!=wire):
            return '当前力矩阻抗草稿未匹配设备回读；重新应用'
        return None

    def invalidate_confirmation(self):
        self._start_intent=None; self.refresh()

    def _start(self):
        if self.start_error() is None: self.start_requested.emit(self.motor)

    def refresh(self,*_):
        if not hasattr(self,'hint'): return
        client=self.client
        error=client.error(self.motor,self.target()) if client else '等待设备能力确认'
        self.hint.setText(error or '七项同时下发；输入框修改不发送，应用不自动启停。')
        self.apply_btn.setEnabled(error is None)
        start_error=self.start_error()
        self.start_btn.setEnabled(start_error is None)
        self.start_btn.setToolTip(start_error or '仅启动已匹配完整回读的力矩阻抗目标')
        self.read_btn.setEnabled(bool(client and client.supports(self.motor)))
        state=client.axis_context.get(self.motor,(None,None,None))[0] if client else None
        fresh=bool(state and state.get('_valid') and client.clock()-state.get('_received_at',0)<=1.5)
        self.copy_btn.setEnabled(fresh)
        if client:
            self.receipt.setText('最近请求：'+client.notices.get(self.motor,'尚未下发'))
            snapshot=client.snapshots.get(self.motor)
            if snapshot:
                age=client.clock()-client.snapshot_times[self.motor]
                freshness='新鲜' if age<=1.5 else '历史 %.1f s 前'%age
                valid=bool(snapshot['flags']&1); active=bool(snapshot['flags']&2)
                text='设备回读 · %s · %s · 请求 #%d\n'%(freshness,'阻抗运行中' if active else '待启动目标' if valid else '目标已清除',snapshot['last_request'])
                if valid:
                    text+='位置 %.4g rad · 速度前馈 %.4g rad/s · 力矩前馈 %.4g Nm\n'%(snapshot['position_rad'],snapshot['velocity_rad_s'],snapshot['torque_ff_nm'])
                    text+='Kp %.4g · Kd %.4g · 限速 %.4g rad/s · 限矩 %.4g Nm\n'%(snapshot['stiffness_nm_rad'],snapshot['damping_nm_s_rad'],snapshot['velocity_limit_rad_s'],snapshot['torque_limit_nm'])
                if active:
                    text+='误差 %.4g rad · Iq目标 %.4g A · 指令力矩 %.4g Nm'%(snapshot['position_error_rad'],snapshot['q_target_a'],snapshot['torque_command_nm'])
                self.actual.setText(text.rstrip())
            else: self.actual.setText('设备回读：未读取；输入框为本机草稿')
