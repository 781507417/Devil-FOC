"""Synchronous feedback operations, sharing canonical types/codecs with Qt."""
import secrets
import protocol as p
from sensorless_codec import CAP_FEEDBACK_CONFIG, CAP_SENSORLESS, ConfigPages, start_payload

class SensorlessSync:
    def __init__(self, device): self.device = device

    def context(self, motor=0, write=False):
        caps = self.device.caps()
        if (not caps or not caps['boot'] or caps['init_reason'] or
            not caps['feature_bits'] & CAP_FEEDBACK_CONFIG or not caps['config_mask'] & (1 << motor)):
            raise RuntimeError('此轴未提供反馈配置能力')
        config = self.device.config_status()
        if not config or config['boot'] != caps['boot'] or write and config['busy']:
            raise RuntimeError('配置会话未确认或设备任务忙')
        return caps, config

    def _request(self, cmd, values, response):
        got = self.device.request(cmd, p.encode(cmd, values), (response,), retries=1)
        return p.decode(*got) if got else None

    def status(self, motor=0):
        caps,_ = self.context(motor)
        return self._request(p.CMD_FEEDBACK_STATUS,(caps['boot'],motor),p.RSP_FEEDBACK_STATE)

    def read_config(self, motor=0, context=None):
        caps, config = context or self.context(motor)
        pages = ConfigPages(caps['boot'],config['ram_revision'],motor)
        result = None
        for page in (0,1):
            values=self._request(p.CMD_FEEDBACK_CFG_READ,(*pages.identity,page),p.RSP_FEEDBACK_PAGE)
            if values is None: raise RuntimeError('配置分页回读未确认')
            result=pages.add(values)
        return result

    def query(self, boot, txn=0):
        return self._request(p.CMD_FEEDBACK_CFG_QUERY,(boot,txn),p.RSP_FEEDBACK_RECEIPT)

    def apply_config(self,motor,candidate,txn=None):
        caps,config=self.context(motor,True)
        boot,revision=caps['boot'],config['ram_revision']
        txn=txn or secrets.randbelow(0xffffffff)+1
        status=self._request(p.CMD_FEEDBACK_STATUS,(boot,motor),p.RSP_FEEDBACK_STATE)
        if not status or status['flags'] & 64 or not status['source_mask'] & (1 << candidate.source) or not status['observer_mask'] & (1 << candidate.observer):
            raise RuntimeError('轴仍活动或不支持候选来源/算法')
        receipt=self._request(p.CMD_FEEDBACK_CFG_BEGIN,(boot,txn,revision,motor,1),p.RSP_FEEDBACK_RECEIPT)
        if receipt is None:
            return dict(outcome='unknown',receipt=self.query(boot,txn))
        for field,bits in candidate.fields():
            if receipt['state'] != 1 or receipt['base_revision'] != revision or receipt['motor'] != motor:
                raise RuntimeError('暂存回执身份/阶段不符，停止发送')
            receipt=self._request(p.CMD_FEEDBACK_CFG_FIELD,(boot,txn,field,bits),p.RSP_FEEDBACK_RECEIPT)
            if receipt is None or not receipt['received_bitmap'] & (1 << (field-1)):
                return dict(outcome='not_committed',receipt=self.query(boot,txn))
        try:
            receipt=self._request(p.CMD_FEEDBACK_CFG_FINISH,(boot,txn,1,candidate.crc),p.RSP_FEEDBACK_RECEIPT)
        except RuntimeError:
            receipt=self.query(boot,txn)
        if receipt is None: receipt=self.query(boot,txn)
        if not receipt: return dict(outcome='unknown',boot=boot,txn=txn)
        if receipt['state'] in (2,3):
            if receipt['candidate_crc'] != candidate.crc or receipt['base_revision'] != revision or receipt['motor'] != motor or receipt['current_revision'] != ((revision+1)&0xffffffff if receipt['state']==2 else revision):
                raise RuntimeError('提交回执 CRC/修订号/轴号不符，结果未知')
            confirmed=self.device.config_status()
            if not confirmed or confirmed['boot'] != boot or confirmed['ram_revision'] != receipt['current_revision']:
                raise RuntimeError('提交终态收到，但当前配置修订号尚未确认')
            actual=self.read_config(motor,(caps,confirmed))
            if actual.pack() != candidate.pack(): raise RuntimeError('提交后回读与候选不符')
        return receipt

    def start(self,motor,mode,target,direction,allow_calibration=False):
        caps,config=self.context(motor,True)
        if not caps['feature_bits'] & CAP_SENSORLESS: raise RuntimeError('未提供无感启动能力')
        before=self._request(p.CMD_FEEDBACK_STATUS,(caps['boot'],motor),p.RSP_FEEDBACK_STATE)
        if not before or before['source'] != 2 or before['flags'] & 64 or before['revision'] != config['ram_revision']:
            raise RuntimeError('需要停机的纯无感配置和当前修订号')
        payload=start_payload(caps['boot'],config['ram_revision'],motor,mode,target,direction,allow_calibration)
        got=self.device.request(p.CMD_SENSORLESS_START,payload,(p.RSP_FEEDBACK_STATE,),retries=1)
        status=p.decode(*got) if got else self._request(p.CMD_FEEDBACK_STATUS,(caps['boot'],motor),p.RSP_FEEDBACK_STATE)
        if not status or status['run_id'] == before['run_id']:
            return dict(outcome='unknown',message='未确认新的运行序号；START 未重发',status=status)
        return status

    def stop(self,motor=0): return self.device.action(motor,p.ACTION_STOP)
