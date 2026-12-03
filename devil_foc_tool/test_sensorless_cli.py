"""Shared CLI on actual binary memory endpoints; no port discovery or device."""
import importlib.util
import struct
import unittest
from devil_cli import Device
from test_loopback import make_pair, FirmwareEmulator
from sensorless_codec import FeedbackConfig
import protocol as p
class SensorlessCliTests(unittest.TestCase):
    def test_cli_codec_module_and_explicit_response_routing(self):
        self.assertIsNotNone(importlib.util.find_spec('sensorless_sync'),'shared CLI transaction missing')
        host,endpoint=make_pair();dev=Device(host);dev.strict_seq=True
        packet=struct.pack('<III12BII13f',7,2,1,0,2,0,6,3,0,2,7,3,0,0,0,100,20,*([0.]*13))
        request=struct.pack('<IB',7,0)
        dev.rx=[(1,p.RSP_FEEDBACK_STATE,packet)]
        self.assertEqual(dev._match_response(1,(p.RSP_FEEDBACK_STATE,),p.CMD_FEEDBACK_STATUS,request),(p.RSP_FEEDBACK_STATE,packet))
        dev.rx=[(1,p.RSP_FEEDBACK_STATE,struct.pack('<I',8)+packet[4:])]
        self.assertIsNone(dev._match_response(1,(p.RSP_FEEDBACK_STATE,),p.CMD_FEEDBACK_STATUS,request))
        host.close();endpoint.close()

    def test_memory_config_commit_loss_and_start_loss_never_retry(self):
        self.assertIsNotNone(importlib.util.find_spec('sensorless_sync'),'shared CLI transaction missing')
        from sensorless_sync import SensorlessSync
        from sensorless_demo import FeedbackDemo
        class Emulator(FirmwareEmulator):
            FW_VERSION=(1,5,0)
            def __init__(self,port):
                super().__init__(port);self.feedback=FeedbackDemo(self._send)
            def _handle(self,seq,cmd,payload):
                if not self.feedback.handle(seq,cmd,payload):super()._handle(seq,cmd,payload)
        host,endpoint=make_pair();emulator=Emulator(endpoint);emulator.start()
        try:
            client=SensorlessSync(Device(host))
            original=client.read_config(0)
            self.assertEqual(original.source,0)
            emulator.feedback.drop_commit=True
            candidate=FeedbackConfig(2,1,tuple(range(1,31)))
            report=client.apply_config(0,candidate,txn=9)
            self.assertEqual(report['state'],2)
            self.assertEqual(sum(cmd==p.CMD_FEEDBACK_CFG_FINISH for cmd,_ in emulator.received),1)
            self.assertEqual(client.read_config(0),candidate)
            emulator.feedback.drop_start=True
            status=client.start(0,2,30,1,True)
            self.assertEqual(status['run_id'],1)
            self.assertEqual(sum(cmd==p.CMD_SENSORLESS_START for cmd,_ in emulator.received),1)
        finally:emulator.running=False;emulator.join(1);host.close();endpoint.close()
    def test_unconfirmed_stop_returns_failure_exit_status(self):
        import contextlib,io
        from devil_cli import cmd_sensorless
        class FakeDevice:
            def action(self,motor,action):return False
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(cmd_sensorless(FakeDevice(),['stop','0']),1)

    def test_status_prints_human_readable_summary(self):
        import contextlib,io
        from devil_cli import cmd_sensorless, Device
        from sensorless_demo import FeedbackDemo
        class Emulator(FirmwareEmulator):
            FW_VERSION=(1,5,0)
            def __init__(self,port):
                super().__init__(port);self.feedback=FeedbackDemo(self._send)
            def _handle(self,seq,cmd,payload):
                if not self.feedback.handle(seq,cmd,payload):super()._handle(seq,cmd,payload)
        host,endpoint=make_pair();emulator=Emulator(endpoint);emulator.start()
        try:
            dev=Device(host);dev.strict_seq=True
            out=io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(cmd_sensorless(dev,['status','0']),0)
            text=out.getvalue()
            self.assertIn('"phase"',text)      # raw JSON stays available
            self.assertIn('阶段:',text)        # decoded phase/reason lines follow
            self.assertIn('标志:',text)
            self.assertIn('估计:',text)
            out=io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(cmd_sensorless(dev,['status','0'],json_only=True),0)
            self.assertNotIn('阶段:',out.getvalue())
        finally:emulator.running=False;emulator.join(1);host.close();endpoint.close()

if __name__=='__main__':unittest.main()
