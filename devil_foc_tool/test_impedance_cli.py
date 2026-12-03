"""Synchronous impedance behavior using an in-memory request endpoint."""
import importlib.util
import unittest
import struct
from unittest.mock import patch
import protocol as p
from devil_cli import Device

TARGET=(1.25,2.,.03,.4,.02,10.,.2)

class Endpoint:
    def __init__(self,lost=False,cleared=False,source=0):
        self.calls=[]; self.lost=lost; self.cleared=cleared; self.source=source; self.target=TARGET; self.rid=0
    def caps(self): return dict(boot=7,init_reason=0,feature_bits=1023,config_mask=1)
    def config_status(self): return dict(boot=7,ram_revision=2,busy=0)
    def status(self,motor): return dict(state=3,faults=0,calibrated=True,aligned=True)
    def param_get(self,motor,pid): return {0x0105:2.,0x0107:100.,0x0108:.12}[pid]
    def request(self,cmd,payload,want,**kwargs):
        self.calls.append((cmd,payload,kwargs))
        if cmd==0x13:
            return 0x8c,struct.pack('<III12BII13f',7,2,0,0,self.source,0,0,128,0,4 if self.rid else 0,7,3,0,0,0,0,0,*([0.]*13))
        if cmd==0x1a:
            self.rid=int.from_bytes(payload[4:8],'little'); self.target=struct.unpack_from('<7f',payload,13)
            if self.lost:return None
        return 0x8f,struct.pack('<IIIBBBB11f',7,2,self.rid,0,4,0 if self.cleared else 3,12 if self.cleared else 15,
            *((0.,)*7 if self.cleared else self.target),*((0.,)*4 if self.cleared else (.1,.5,.06,2.)))

class ImpedanceCliTests(unittest.TestCase):
    def client(self,dev):
        self.assertIsNotNone(importlib.util.find_spec('impedance_sync'),'sync command missing')
        from impedance_sync import ImpedanceSync
        return ImpedanceSync(dev)
    def test_lost_reply_get_and_full_target_no_start_or_retry(self):
        from impedance_codec import ImpedanceTarget
        dev=Endpoint(lost=True)
        result=self.client(dev).apply(0,ImpedanceTarget(*TARGET),request_id=9)
        self.assertEqual(result['outcome'],'applied')
        self.assertEqual([c for c,_,_ in dev.calls],[0x13,0x1a,0x1b])
        self.assertEqual(dev.calls[1][2]['retries'],1)
    def test_cleared_target_is_failure_to_apply(self):
        from impedance_codec import ImpedanceTarget
        dev=Endpoint(cleared=True)
        self.assertEqual(self.client(dev).apply(0,ImpedanceTarget(*TARGET),request_id=9)['outcome'],'cleared')
    def test_sensorless_source_blocks_set(self):
        from impedance_codec import ImpedanceTarget
        dev=Endpoint(source=2)
        with self.assertRaises(RuntimeError):self.client(dev).apply(0,ImpedanceTarget(*TARGET))
        self.assertEqual([c for c,_,_ in dev.calls],[0x13])
    def test_generic_device_enforces_single_set_even_if_caller_requests_retry(self):
        dev=Device(None); dev._negotiated=True; dev.strict_seq=True
        with patch.object(dev,'send',return_value=1) as send:
            self.assertIsNone(dev.request(0x1a,b'x'*41,(0x8f,),timeout=0,retries=3))
        self.assertEqual(send.call_count,1)

    def test_second_apply_accepts_feedback_status_with_impedance_mode(self):
        from impedance_codec import ImpedanceTarget
        dev=Endpoint(); client=self.client(dev)
        self.assertEqual(client.apply(0,ImpedanceTarget(*TARGET),request_id=9)['outcome'],'applied')
        self.assertEqual(client.apply(0,ImpedanceTarget(2.,*TARGET[1:]),request_id=10)['outcome'],'applied')
        self.assertEqual([cmd for cmd,_,_ in dev.calls],[0x13,0x1a,0x13,0x1a])

if __name__=='__main__':unittest.main()
