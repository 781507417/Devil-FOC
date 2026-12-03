"""Deterministic protocol demo only: no observer or motor simulation claims."""
import math
import struct
import time
import protocol as p
from sensorless_codec import FeedbackConfig

# Deterministic startup timeline for the demo status response. Purely visual:
# it exercises GUI monitor rendering, never claims observer accuracy.
PHASE_TIMELINE = ((0.20, 1), (0.70, 2), (1.20, 3), (1.60, 4), (1.80, 5))
DEMO_FLUX = 0.01
DEMO_TAKEOVER = 150.0

class FeedbackDemo:
    def __init__(self,send):
        self.send=send
        self.boot=0x12345678;self.revision=1
        self.configs={0:FeedbackConfig(),1:FeedbackConfig()}
        self.candidate=None;self.txn=0;self.base=1;self.motor=0;self.bitmap=0
        self.state=0;self.reason=0;self.run_id={0:0,1:0};self.active={0:False,1:False}
        self.drop_commit=self.drop_start=False
        self.start_time={0:None,1:None}

    def _phase_for(self,motor,now):
        start=self.start_time[motor]
        if start is None:
            return 0,0.0
        elapsed=now-start
        phase=6
        for boundary,value in PHASE_TIMELINE:
            if elapsed<boundary:
                phase=value;break
        return phase,elapsed

    def _observer_values(self,phase,elapsed):
        if phase in (0,1,2):
            return (0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0)
        ramp=min(1.0,max(0.0,(elapsed-0.70)/0.50))
        speed=DEMO_TAKEOVER*ramp
        angle=(DEMO_TAKEOVER*ramp*(elapsed-0.70))%(2.0*math.pi)
        emf=DEMO_FLUX*speed
        error=0.20*(1.0-ramp)+0.02
        residual=0.015+0.01*(1.0-ramp)
        return (angle,speed,emf,DEMO_FLUX,error,residual,-emf*math.sin(angle),emf*math.cos(angle))

    def receipt(self):
        config=self.candidate or self.configs[self.motor]
        return struct.pack('<IIIIIQBBBB',self.boot,self.txn,self.base,self.revision,config.crc,self.bitmap,self.state,self.reason,self.motor,1)

    def status(self,motor):
        config=self.configs[motor]
        active=self.active[motor]
        phase,elapsed=self._phase_for(motor,time.monotonic()) if active else (0,0.0)
        estimate=phase>=4
        locked=phase==6
        flags=0x80|(0x40 if active else 0)|(0x01 if estimate else 0)|(0x02 if locked else 0)|(0x20 if phase>=3 else 0)|(0x10 if phase==6 else 0)
        observer=self._observer_values(phase,elapsed) if estimate else (0.0,)*8
        reference=(observer[0]+0.02,observer[1]*0.99) if estimate else (0.0,0.0)
        return struct.pack('<III12BII13f',self.boot,self.revision,self.run_id[motor],motor,config.source,config.observer,
            phase,flags,0,2,7,3,0,0,0,
            int(elapsed*1000),int(max(0.0,elapsed-1.80)*1000) if locked else 0,
            *observer,reference[0],reference[1],observer[0]-reference[0],observer[1]-reference[1],
            observer[0]/7.0 if phase==6 else 0.0)

    def handle(self,seq,cmd,data):
        if cmd==p.CMD_GET_CAPS:
            self.send(p.RSP_CAPS,p.encode('CAPS',(self.boot,1,511,3,3,13,1,2,0,0)))
        elif cmd==p.CMD_CONFIG_STATUS:
            self.send(p.RSP_CONFIG,p.encode('CONFIG',(self.boot,2,1,0,self.revision,0,0,0,int(self.state==1),0)))
        elif cmd in range(0x13,0x1a):
            if len(data)<4 or int.from_bytes(data[:4],'little') != self.boot:
                self.send(p.RSP_NAK,bytes((seq,9)));return True
            values=p.decode(cmd,data)
            if cmd==p.CMD_FEEDBACK_STATUS:self.send(p.RSP_FEEDBACK_STATE,self.status(values['motor']))
            elif cmd==p.CMD_FEEDBACK_CFG_READ:
                if values['revision'] != self.revision:self.send(p.RSP_NAK,bytes((seq,8)));return True
                motor,page=values['motor'],values['page'];chunk=self.configs[motor].pack()[page*96:(page+1)*96]
                self.send(p.RSP_FEEDBACK_PAGE,struct.pack('<IIBBBBBB',self.boot,self.revision,motor,1,page,2,len(chunk),0)+chunk)
            elif cmd==p.CMD_FEEDBACK_CFG_BEGIN:
                self.txn=values['txn'];self.base=values['revision'];self.motor=values['motor'];self.candidate=self.configs[self.motor]
                self.bitmap=0;self.state=1;self.reason=0;self.send(p.RSP_FEEDBACK_RECEIPT,self.receipt())
            elif cmd==p.CMD_FEEDBACK_CFG_FIELD:
                field,bits=values['field'],values['value_bits'];c=self.candidate
                if field in (1,2):self.candidate=FeedbackConfig(bits if field==1 else c.source,bits if field==2 else c.observer,c.values)
                else:
                    floats=list(c.values);floats[field-3]=struct.unpack('<f',struct.pack('<I',bits))[0]
                    self.candidate=FeedbackConfig(c.source,c.observer,tuple(floats))
                self.bitmap|=1 << (field-1);self.send(p.RSP_FEEDBACK_RECEIPT,self.receipt())
            elif cmd==p.CMD_FEEDBACK_CFG_FINISH:
                if values['op']==0:self.state=4
                elif self.candidate.crc != values['crc']:self.reason=6
                elif self.configs[self.motor] == self.candidate:self.state=3
                else:self.configs[self.motor]=self.candidate;self.revision+=1;self.state=2
                if not self.drop_commit:self.send(p.RSP_FEEDBACK_RECEIPT,self.receipt())
            elif cmd==p.CMD_FEEDBACK_CFG_QUERY:self.send(p.RSP_FEEDBACK_RECEIPT,self.receipt())
            elif cmd==p.CMD_SENSORLESS_START:
                motor=values['motor']
                if self.configs[motor].source != 2:self.send(p.RSP_NAK,bytes((seq,4)));return True
                self.run_id[motor]+=1;self.active[motor]=True
                self.start_time[motor]=time.monotonic()
                if not self.drop_start:self.send(p.RSP_FEEDBACK_STATE,self.status(motor))
        elif cmd==p.CMD_MOTOR_ACTION and data[1]==p.ACTION_STOP:
            self.active[data[0]]=False
            self.start_time[data[0]]=None
            if self.state==1:self.state=4;self.reason=8
            self.send(p.RSP_ACK,bytes((seq,0)))
        else:return False
        return True
