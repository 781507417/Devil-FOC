"""Memory-only Qt transaction state/identity tests."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import importlib.util
import struct
import unittest
from PyQt5.QtWidgets import QApplication
import protocol as p
from command_tracker import CommandTracker
from sensorless_codec import FeedbackConfig
APP = QApplication.instance() or QApplication([])

class SensorlessClientTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.sent = []
        def send(cmd, payload, priority=False, seq=None):
            self.sent.append((seq, cmd, payload)); return seq
        self.tracker = CommandTracker(send, clock=lambda: self.now)
        self.tracker.begin_session(1); self.tracker.strict_seq = True

    def client(self):
        self.assertIsNotNone(importlib.util.find_spec('sensorless_client'), 'transaction client missing')
        from sensorless_client import SensorlessClient
        client = SensorlessClient(self.tracker, clock=lambda: self.now)
        client.set_context(dict(boot=7, feature_bits=511, config_mask=1, init_reason=0), dict(boot=7, ram_revision=2, busy=0))
        client.statuses[0] = dict(boot=7, revision=2, flags=128, source=2, source_mask=7, observer_mask=3, run_id=0)
        return client

    def receipt(self, state=1, bitmap=0, revision=2, crc=None):
        c = self.client_ref
        return struct.pack('<IIIIIQBBBB', 7, 9, 2, revision, c.candidate.crc if crc is None else crc, bitmap, state, 0, 0, 1)

    def receive(self, response, payload):
        seq, cmd, _ = self.sent[-1]
        self.tracker.on_transmitted(1, seq, cmd, self.now)
        return self.tracker.on_frame(1, seq, response, payload, self.now)

    def test_commit_loss_queries_once_and_never_recommits(self):
        c = self.client_ref = self.client()
        self.assertTrue(c.apply_config(0, FeedbackConfig(), txn=9))
        self.assertTrue(self.receive(p.RSP_FEEDBACK_RECEIPT, self.receipt()))
        for field in range(1,33):
            self.assertEqual(self.sent[-1][1], p.CMD_FEEDBACK_CFG_FIELD)
            self.assertEqual(struct.unpack_from('<H', self.sent[-1][2],8)[0], field)
            self.assertTrue(self.receive(p.RSP_FEEDBACK_RECEIPT,self.receipt(bitmap=(1 << field)-1)))
        self.assertEqual(self.sent[-1][1],p.CMD_FEEDBACK_CFG_FINISH)
        seq,cmd,_=self.sent[-1]; self.tracker.on_transmitted(1,seq,cmd,self.now)
        self.now+=2;self.tracker.expire()
        self.assertEqual(self.sent[-1][1],p.CMD_FEEDBACK_CFG_QUERY)
        self.assertTrue(c.busy)
        self.assertTrue(self.receive(p.RSP_FEEDBACK_RECEIPT,self.receipt(state=2,bitmap=(1<<32)-1,revision=3)))
        self.assertEqual(sum(cmd==p.CMD_FEEDBACK_CFG_FINISH for _,cmd,_ in self.sent),1)
        self.assertTrue(c.busy)
        packet=c.candidate.pack()
        self.assertTrue(self.receive(p.RSP_FEEDBACK_PAGE,struct.pack('<IIBBBBBB',7,3,0,1,0,2,96,0)+packet[:96]))
        self.assertTrue(self.receive(p.RSP_FEEDBACK_PAGE,struct.pack('<IIBBBBBB',7,3,0,1,1,2,32,0)+packet[96:]))
        self.assertTrue(c.busy)
        seq,item=next((seq,item) for seq,item in self.tracker.pending.items() if item['cmd']==p.CMD_CONFIG_STATUS)
        self.tracker.on_transmitted(1,seq,item['cmd'],self.now)
        self.assertTrue(self.tracker.on_frame(1,seq,p.RSP_CONFIG,p.encode('CONFIG',(7,2,1,0,3,0,0,0,0,0)),self.now))
        self.assertEqual(c.revision,3)
        self.assertFalse(c.busy)

    def test_start_once_loss_queries_status_reboot_clears_state(self):
        c=self.client_ref=self.client()
        self.assertTrue(c.start(0,2,30,-1,False) is False)
        self.assertTrue(c.start(0,2,30,1,True))
        seq,cmd,_=self.sent[-1];self.tracker.on_transmitted(1,seq,cmd,self.now)
        self.now+=2;self.tracker.expire()
        self.assertEqual(self.sent[-1][1],p.CMD_FEEDBACK_STATUS)
        self.assertEqual(sum(cmd==p.CMD_SENSORLESS_START for _,cmd,_ in self.sent),1)
        c.set_context(dict(boot=8,feature_bits=511,config_mask=1,init_reason=0),dict(boot=8,ram_revision=0,busy=0))
        self.assertFalse(c.statuses)

    def test_second_axis_requires_closed_peer_and_prior_calibration(self):
        c = self.client()
        caps = dict(c.caps, config_mask=3)
        c.statuses[1] = dict(boot=7, revision=2, flags=128, source=2, run_id=0)
        c.statuses[0].update(flags=64 | 35, phase=5)
        c.status_times.update({0: self.now, 1: self.now})
        c.set_context(caps, c.config, firmware='1.10.2')
        self.assertFalse(c.can_start(1))
        c.statuses[0]['phase'] = 6
        self.assertTrue(c.can_start(1))
        self.assertFalse(c.ready(1))
        c.statuses[1]['flags'] = 0
        self.assertFalse(c.can_start(1))
        c.statuses[1]['flags'] = 128
        c.set_context(caps, c.config, firmware='1.10.1')
        self.assertFalse(c.can_start(1))
        c.set_context(caps, c.config, firmware='1.10.2')
        self.now += 2
        self.assertFalse(c.can_start(1))
        c.status_times.update({0: self.now, 1: self.now})
        self.assertTrue(c.start(1, 2, 30, 1))
        self.assertEqual(self.sent[-1][1], p.CMD_SENSORLESS_START)
        self.assertFalse(c.start(0,2,30,1,True))

    def test_old_boot_status_rejected_and_job_client_ignores_feedback(self):
        c=self.client_ref=self.client()
        c.read_status(0)
        values=struct.pack('<III12BII13f',8,2,1,0,2,0,6,3,0,2,7,3,0,0,0,100,20,*([0.]*13))
        self.assertFalse(self.receive(p.RSP_FEEDBACK_STATE,values))
        from job_client import JobClient
        jobs=JobClient(self.tracker)
        jobs.on_response(dict(response_cmd=p.RSP_FEEDBACK_STATE,response_payload=b'invalid'))
        self.assertIsNone(jobs.session)

    def test_run_and_transaction_locks_and_rejected_candidate_abort(self):
        c=self.client_ref=self.client()
        c.statuses[0]['flags']=192
        self.assertFalse(c.apply_config(0,FeedbackConfig(),txn=9),'drive-active must block configuration')
        self.assertFalse(c.start(0,2,30,1,True))
        c.statuses[0]['flags']=128
        self.assertTrue(c.apply_config(0,FeedbackConfig(),txn=9))
        # CRC/config rejection is retained STAGING and must never auto-commit.
        seq,cmd,_=self.sent[-1];self.tracker.on_transmitted(1,seq,cmd,self.now)
        self.now+=2;self.tracker.expire()
        self.assertTrue(self.receive(p.RSP_FEEDBACK_RECEIPT,self.receipt(state=1)))
        self.assertTrue(c.busy)
        self.assertEqual(sum(cmd==p.CMD_FEEDBACK_CFG_FINISH for _,cmd,_ in self.sent),0)
        self.assertTrue(c.abort())
        self.assertTrue(self.receive(p.RSP_FEEDBACK_RECEIPT,self.receipt(state=4)))
        self.assertFalse(c.busy)

    def test_uncertain_start_survives_same_boot_reconnect_and_queries(self):
        c=self.client_ref=self.client()
        self.assertTrue(c.start(0,2,30,1,True))
        c.disconnected()
        self.tracker.end_session();self.tracker.begin_session(2)
        c.set_context(dict(boot=7,feature_bits=511,config_mask=1,init_reason=0),dict(boot=7,ram_revision=2,busy=0))
        self.now+=1;c.poll()
        self.assertEqual(self.sent[-1][1],p.CMD_FEEDBACK_STATUS)
        self.assertTrue(c.busy)

    def test_applied_receipt_requires_exact_revision_and_confirmed_readback(self):
        c=self.client_ref=self.client()
        self.assertTrue(c.apply_config(0,FeedbackConfig(),txn=9))
        # Device falsely claims APPLIED while revision did not advance.
        self.assertTrue(self.receive(p.RSP_FEEDBACK_RECEIPT,self.receipt(state=2,revision=2)))
        self.assertTrue(c.busy,'inconsistent applied receipt must remain unknown')
        self.assertNotIn(0,c.configs)

    def test_query_notfound_reconciles_reads_then_releases_unknown_without_rebegin(self):
        c=self.client_ref=self.client()
        self.assertTrue(c.apply_config(0,FeedbackConfig(),txn=9))
        seq,cmd,_=self.sent[-1];self.tracker.on_transmitted(1,seq,cmd,self.now)
        self.now+=2;self.tracker.expire()
        seq=self.sent[-1][0]
        self.assertTrue(self.receive(p.RSP_NAK,bytes((seq,10))))
        self.assertIn('保留',c.notice)
        # A current CONFIG response launches coherent readback, status stays read-only.
        def respond_pending(command,response,payload):
            seq,item=next((seq,item) for seq,item in self.tracker.pending.items() if item['cmd']==command)
            self.tracker.on_transmitted(1,seq,command,self.now)
            self.assertTrue(self.tracker.on_frame(1,seq,response,payload,self.now))
        respond_pending(p.CMD_CONFIG_STATUS,p.RSP_CONFIG,p.encode('CONFIG',(7,2,1,0,2,0,0,0,0,0)))
        packet=FeedbackConfig().pack()
        respond_pending(p.CMD_FEEDBACK_CFG_READ,p.RSP_FEEDBACK_PAGE,struct.pack('<IIBBBBBB',7,2,0,1,0,2,96,0)+packet[:96])
        respond_pending(p.CMD_FEEDBACK_CFG_READ,p.RSP_FEEDBACK_PAGE,struct.pack('<IIBBBBBB',7,2,0,1,1,2,32,0)+packet[96:])
        respond_pending(p.CMD_FEEDBACK_STATUS,p.RSP_FEEDBACK_STATE,struct.pack('<III12BII13f',7,2,0,0,0,0,0,128,0,0,7,3,0,0,0,0,0,*([0.]*13)))
        self.assertFalse(c.busy)
        self.assertIn('未知',c.notice)
        self.assertEqual(sum(cmd==p.CMD_FEEDBACK_CFG_BEGIN for _,cmd,_ in self.sent),1)
        self.assertEqual(sum(cmd==p.CMD_FEEDBACK_CFG_FINISH for _,cmd,_ in self.sent),0)

    def test_ordinary_job_unknown_window_blocks_feedback_writes(self):
        c=self.client_ref=self.client()
        import inspect
        self.assertIn('job_busy',inspect.signature(c.set_context).parameters,'native job lock missing')
        c.set_context(c.caps,c.config,job_busy=True)
        self.assertFalse(c.ready(0))
        self.assertFalse(c.apply_config(0,FeedbackConfig(),txn=9))
        self.assertFalse(c.start(0,2,30,1,True))
        self.assertTrue(c.read_status(0))
        c.set_context(c.caps,c.config,job_busy=False)
        self.assertTrue(c.ready(0))

if __name__=='__main__':unittest.main()
