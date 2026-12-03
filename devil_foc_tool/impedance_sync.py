"""Synchronous impedance API with fresh read checks and no actuation retry."""
import secrets
import protocol as p
from impedance_codec import CAP_IMPEDANCE,get_payload,set_payload,parse_snapshot,classify_snapshot

class ImpedanceSync:
    def __init__(self,device): self.device=device

    def context(self,motor,write=False):
        if motor not in (0,1): raise ValueError('仅支持 M0/M1')
        caps=self.device.caps()
        if (not caps or not caps['boot'] or caps['init_reason'] or not caps['feature_bits']&CAP_IMPEDANCE
                or not caps['config_mask']&(1<<motor)):
            raise RuntimeError('此轴未提供混合阻抗能力')
        config=self.device.config_status()
        if not config or config['boot']!=caps['boot'] or write and config['busy']:
            raise RuntimeError('配置会话未确认或设备任务忙')
        return caps,config

    def _get(self,boot,motor):
        got=self.device.request(0x1b,get_payload(boot,motor),(0x8f,),retries=1)
        return parse_snapshot(got[1]) if got else None

    def status(self,motor=0):
        caps,_=self.context(motor)
        return self._get(caps['boot'],motor)

    def apply(self,motor,target,request_id=None):
        caps,config=self.context(motor,True)
        boot,revision=caps['boot'],config['ram_revision']
        got=self.device.request(p.CMD_FEEDBACK_STATUS,p.encode('FEEDBACK_STATUS',(boot,motor)),(p.RSP_FEEDBACK_STATE,),retries=1)
        feedback=p.decode(*got) if got else None
        if not feedback or feedback['source'] not in (0,1) or feedback['revision']!=revision or feedback['boot']!=boot:
            raise RuntimeError('需要当前修订号下的编码器/对比反馈；纯无感不支持混合阻抗')
        limits={pid:self.device.param_get(motor,pid) for pid in (0x0105,0x0107,0x0108)}
        if any(value is None for value in limits.values()): raise RuntimeError('Kt/限幅回读未完成')
        target.validate(limits[0x0108],limits[0x0105],limits[0x0107])
        state=self.device.status(motor)
        if not state or state['faults'] or state['state'] not in (0,3): raise RuntimeError('仅无故障停止/运行态可应用')
        if state['state']==3 and not (state['calibrated'] and state['aligned']): raise RuntimeError('运行态未确认校准/对齐')
        request_id=request_id or secrets.randbelow(0xffffffff)+1
        target=target.normalized()
        got=self.device.request(0x1a,set_payload(boot,request_id,revision,motor,target),(0x8f,),retries=1)
        result=parse_snapshot(got[1]) if got else self._get(boot,motor)
        outcome=classify_snapshot(result,boot,request_id,target) if result else 'unknown'
        if result and result['revision']!=revision and outcome=='applied': outcome='unknown'
        return dict(outcome=outcome,boot=boot,request_id=request_id,snapshot=result,
                    message='未自动启动、未保存 Flash；SET 不重发，丢回复只查询')
