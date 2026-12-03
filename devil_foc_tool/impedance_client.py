"""Qt impedance lifecycle. One SET; uncertainty is resolved by read-only GET."""
import secrets
import math
import time
from PyQt5.QtCore import QObject,QTimer,pyqtSignal
from impedance_codec import (CAP_IMPEDANCE,set_payload,get_payload,parse_snapshot,classify_snapshot)

class ImpedanceClient(QObject):
    changed=pyqtSignal()
    busy_changed=pyqtSignal(bool)

    def __init__(self,tracker,parent=None,clock=time.perf_counter):
        super().__init__(parent)
        self.tracker,self.clock=tracker,clock
        self.caps=self.config=None
        self._boot=self._revision=None
        self._last_busy=False
        self.locked=False
        self.pending=None
        self.parameters={}
        self.axis_context={}
        self.snapshots={}
        self.snapshot_times={}
        self.outcomes={}
        self.notices={}
        self._last_poll=0.
        tracker.response.connect(self.on_response)
        tracker.command_event.connect(self.on_event)
        self.timer=QTimer(self); self.timer.setInterval(500)
        self.timer.timeout.connect(self.poll); self.timer.start()

    @property
    def busy(self): return self.pending is not None

    def _emit(self):
        if self.busy!=self._last_busy:
            self._last_busy=self.busy
            self.busy_changed.emit(self.busy)
        self.changed.emit()

    def set_context(self,caps,config,locked=False):
        if caps and self._boot is not None and self._boot!=caps['boot']:
            self.pending=None; self.snapshots.clear(); self.snapshot_times.clear()
            self.parameters.clear(); self.axis_context.clear(); self.outcomes.clear()
            self.notices={0:'设备已重启；旧目标已失效',1:'设备已重启；旧目标已失效'}
        if config and self._revision!=config['ram_revision']:
            self.parameters.clear()
        self.caps=caps
        self.config=config if caps and config and caps['boot']==config['boot'] else None
        if caps: self._boot=caps['boot']
        if config: self._revision=config['ram_revision']
        self.locked=locked
        self._emit()

    def set_axis_context(self,motor,state,feedback,feedback_time):
        self.axis_context[motor]=(state,feedback,feedback_time)

    def on_parameter(self,motor,pid,value):
        if pid in (0x0105,0x0107,0x0108) and self.config and math.isfinite(value):
            self.parameters.setdefault(motor,{})[pid]=value
            self._emit()

    def supports(self,motor):
        return bool(motor in (0,1) and self.tracker.online and self.caps and self.caps['boot']
            and not self.caps['init_reason'] and self.caps['feature_bits'] & CAP_IMPEDANCE
            and self.caps['config_mask'] & (1<<motor))

    def error(self,motor,target):
        if not self.supports(motor): return '需固件 1.6 混合阻抗能力；当前未确认'
        if not self.config or self.config['busy'] or self.locked or self.busy:
            return '任务或配置占用 / 待确认请求；仅可读取或停止'
        if any(item['key']==('motion',bytes((motor,))) for item in self.tracker.pending.values()):
            return '同轴启停/目标请求尚未回复'
        state,feedback,when=self.axis_context.get(motor,(None,None,None))
        if not state or not state.get('_valid',False) or self.clock()-state.get('_received_at',0)>1.5:
            return '先读取新鲜的轴状态'
        if state['faults'] or state['state'] not in (0,3): return '仅无故障停止/运行状态可应用'
        if state['state']==3 and not (state.get('calibrated') and state.get('aligned')):
            return '运行态须确认已校准且已对齐'
        if (not feedback or when is None or self.clock()-when>1.5 or feedback['boot']!=self.caps['boot']
                or feedback['revision']!=self.config['ram_revision']): return '先读取当前反馈来源与配置修订号'
        if feedback['source'] not in (0,1): return '纯无感不支持混合阻抗；使用编码器或对比模式'
        values=self.parameters.get(motor,{})
        try: target.validate(values.get(0x0108),values.get(0x0105),values.get(0x0107))
        except ValueError as exc: return str(exc)
        if len(values)!=3: return '先读取 Kt、电流限幅与速度限幅'
        return None

    def apply(self,motor,target,request_id=None):
        error=self.error(motor,target)
        if error:
            self.notices[motor]=error; self._emit(); return False
        request_id=request_id or secrets.randbelow(0xffffffff)+1
        target=target.normalized()
        boot=self.caps['boot']; revision=self.config['ram_revision']
        payload=set_payload(boot,request_id,revision,motor,target)
        self.pending=dict(boot=boot,request_id=request_id,motor=motor,target=target,revision=revision,stop=False)
        self.outcomes[motor]='pending'; self.notices[motor]='已请求；等待设备完整回读，不自动启动'
        self._emit()
        return self.tracker.submit(0x1a,payload,label='混合阻抗完整目标') is not None

    def read_status(self,motor):
        if not self.supports(motor): return False
        return self.tracker.submit(0x1b,get_payload(self.caps['boot'],motor),quiet=True) is not None

    def on_response(self,event):
        if event.get('response_cmd')!=0x8f: return
        try: result=parse_snapshot(event['response_payload'])
        except ValueError: return
        if not self.caps or result['boot']!=self.caps['boot']: return
        motor=result['motor']; self.snapshots[motor]=result; self.snapshot_times[motor]=self.clock()
        if self.pending and self.pending['motor']==motor:
            item=self.pending
            outcome=classify_snapshot(result,item['boot'],item['request_id'],item['target'])
            # STOP clears the target but deliberately preserves a fault latch.
            # Release uncertainty in STOPPED or FAULTED so CLEAR remains usable;
            # the ordinary fault/state guards still prevent applying a target.
            if item['stop'] and result['state'] in (0,4) and not result['flags'] & 1: outcome='cleared'
            # A revision change means the original configuration context no
            # longer proves the requested target, even with the same values.
            if outcome=='applied' and result['revision']!=item['revision']: outcome='unknown'
            self.outcomes[motor]=outcome
            self.notices[motor]={'applied':'已回读确认：目标在 RAM 中；运行以设备状态为准',
                'cleared':'目标已清除 / 已取消；不能启动旧目标',
                'unknown':'结果未知：请求号、配置或目标不一致；未重发，可停止后读取'}[outcome]
            if outcome!='unknown': self.pending=None
        self._emit()

    def on_event(self,event):
        cmd,phase=event['cmd'],event['phase']
        if cmd==7 and phase=='queued' and event['payload']:
            # Parameter writes change the configuration used to validate torque
            # and velocity caps. Require an explicit new readback afterwards.
            self.parameters.pop(event['payload'][0],None)
            self._emit()
        item=self.pending
        if cmd==3 and phase=='ack' and len(event['payload'])==2 and event['payload'][1]==0:
            motor=event['payload'][0]
            if item and item['motor']==motor: item['stop']=True
            self.read_status(motor)
        if not item or cmd!=0x1a: return
        payload=event['payload']
        if len(payload)!=41 or payload[:8]!=set_payload(item['boot'],item['request_id'],item['revision'],item['motor'],item['target'])[:8]: return
        motor=item['motor']
        if phase=='nak':
            self.pending=None; self.outcomes[motor]='rejected'; self.notices[motor]=event['detail']; self._emit()
        elif phase in ('timeout','cancelled','send_failed'):
            self.outcomes[motor]='unknown'; self.notices[motor]='结果未知；仅查询回读，不重发目标'
            self._emit()
            self.read_status(motor)

    def poll(self):
        if self.pending and self.clock()-self._last_poll>=.75:
            self._last_poll=self.clock(); self.read_status(self.pending['motor'])
        self.changed.emit()  # freshness changes even without a received packet

    def disconnected(self):
        self.caps=self.config=None
        self.parameters.clear(); self.axis_context.clear(); self.snapshots.clear(); self.snapshot_times.clear()
        self.notices={0:'连接断开；保留草稿，未自动重发',1:'连接断开；保留草稿，未自动重发'}
        self._emit()
