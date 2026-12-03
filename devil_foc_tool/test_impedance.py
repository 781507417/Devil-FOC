"""Memory-only impedance contract and lifecycle tests; never opens a port."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import importlib.util
import struct
import unittest
from PyQt5.QtWidgets import QApplication
import protocol as p
from command_tracker import CommandTracker
APP = QApplication.instance() or QApplication([])

TARGET = (1.25, 2., .03, .4, .02, 10., .2)

def snapshot(boot=7, revision=2, request=9, motor=0, mode=4, state=3, flags=15, target=TARGET):
    return struct.pack('<IIIBBBB11f', boot, revision, request, motor, mode, state, flags,
                       *target, *((.1, .5, .06, 2.) if flags & 2 else (0.,)*4))

class ImpedanceContractTests(unittest.TestCase):
    def codec(self):
        self.assertIsNotNone(importlib.util.find_spec('impedance_codec'), 'impedance codec missing')
        import impedance_codec
        return impedance_codec

    def test_contract_sizes_and_identity(self):
        c = self.codec()
        target = c.ImpedanceTarget(*TARGET)
        payload = c.set_payload(7, 9, 2, 0, target)
        self.assertEqual(len(payload), 41)
        self.assertEqual(payload, struct.pack('<IIIB7f', 7, 9, 2, 0, *TARGET))
        self.assertEqual(len(c.get_payload(7, 0)), 5)
        self.assertTrue(p.response_matches(0x1a, payload, 0x8f, snapshot()))
        for changed in (dict(boot=8), dict(request=10), dict(motor=1)):
            self.assertFalse(p.response_matches(0x1a, payload, 0x8f, snapshot(**changed)))
        self.assertTrue(p.response_matches(0x1b, c.get_payload(7, 0), 0x8f, snapshot(request=99)))
        self.assertEqual(p.MODE_NAMES[4], '混合阻抗')

    def test_strict_snapshot_invariants(self):
        c = self.codec()
        self.assertEqual(c.parse_snapshot(snapshot())['last_request'], 9)
        for packet in (snapshot()[:-1], snapshot(flags=31), snapshot(flags=14),
                       snapshot(mode=3), snapshot(state=0), snapshot(target=(float('nan'),)+TARGET[1:])):
            with self.assertRaises(ValueError): c.parse_snapshot(packet)

    def test_validation_velocity_feedforward_separate_from_cap(self):
        c = self.codec()
        c.ImpedanceTarget(*TARGET).validate(kt=.12, current_limit=2., speed_limit=100.)
        for changes in (dict(velocity_rad_s=11.), dict(stiffness_nm_rad=-1.),
                        dict(torque_limit_nm=.25), dict(velocity_limit_rad_s=101.),
                        dict(torque_ff_nm=.3), dict(damping_nm_s_rad=10001.)):
            values = dict(zip(c.TARGET_KEYS, TARGET)); values.update(changes)
            with self.assertRaises(ValueError): c.ImpedanceTarget(**values).validate(.12, 2., 100.)
        with self.assertRaises(ValueError): c.ImpedanceTarget(*TARGET).validate(0., 2., 100.)

    def test_motion_serialization_and_no_ack_completion(self):
        c = self.codec()
        t = CommandTracker(lambda *args, **kwargs: kwargs['seq'], clock=lambda: 10.)
        t.timer.stop(); t.begin_session(1); t.strict_seq = True
        seq = t.submit(0x1a, c.set_payload(7, 9, 2, 1, c.ImpedanceTarget(*TARGET)))
        self.assertEqual(t.pending[seq]['motor'], 1)
        self.assertIsNone(t.submit(p.CMD_SET_TARGET, p.payload_set_target(1, 2, 3.)))
        t.on_transmitted(1, seq, 0x1a, 10.)
        self.assertFalse(t.on_frame(1, seq, p.RSP_ACK, bytes((seq, 0)), 10.))
        self.assertTrue(t.on_frame(1, seq, 0x8f, snapshot(motor=1), 10.))

    def test_position_normalized_before_wire_and_readback_comparison(self):
        c = self.codec()
        for position in (-.2, 7., 1000000.):
            target=c.ImpedanceTarget(position,*TARGET[1:])
            payload=c.set_payload(7,9,2,0,target)
            values=struct.unpack_from('<7f',payload,13)
            self.assertGreaterEqual(values[0],0.)
            self.assertLess(values[0],struct.unpack('<f',struct.pack('<f',6.283185307179586))[0])
            actual=c.parse_snapshot(snapshot(target=values))
            self.assertEqual(c.classify_snapshot(actual,7,9,target),'applied')

class ImpedanceClientTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('impedance_client'), 'impedance lifecycle missing')
        from impedance_client import ImpedanceClient
        from impedance_codec import ImpedanceTarget
        self.target = ImpedanceTarget(*TARGET)
        self.now = 10.; self.sent = []
        def send(cmd, payload, **kw): self.sent.append((kw['seq'],cmd,payload)); return kw['seq']
        self.tracker = CommandTracker(send, clock=lambda: self.now)
        self.tracker.timer.stop(); self.tracker.begin_session(1); self.tracker.strict_seq = True
        self.client = ImpedanceClient(self.tracker, clock=lambda: self.now)
        self.client.timer.stop()
        self.caps = dict(boot=7, feature_bits=1023, config_mask=1, init_reason=0)
        self.config = dict(boot=7, ram_revision=2, busy=0)
        self.client.set_context(self.caps, self.config)
        self.state = dict(state=3, mode=2, faults=0, calibrated=True, aligned=True, _valid=True, _received_at=self.now)
        self.feedback = dict(boot=7, revision=2, source=0)
        self.client.set_axis_context(0, self.state, self.feedback, self.now)
        for pid,val in ((0x0105,2.),(0x0107,100.),(0x0108,.12)):
            self.client.on_parameter(0,pid,val)

    def receive(self, cmd, packet):
        seq, request, _ = self.sent[-1]
        self.tracker.on_transmitted(1,seq,request,self.now)
        return self.tracker.on_frame(1,seq,cmd,packet,self.now)

    def test_lost_set_queries_only_and_confirms_exact_target(self):
        self.assertTrue(self.client.apply(0,self.target,request_id=9))
        seq,cmd,_=self.sent[-1]; self.tracker.on_transmitted(1,seq,cmd,self.now)
        self.now+=2.; self.tracker.expire()
        self.assertEqual(self.sent[-1][1],0x1b)
        self.assertTrue(self.client.busy)
        self.assertTrue(self.receive(0x8f,snapshot()))
        self.assertFalse(self.client.busy)
        self.assertEqual(self.client.outcomes[0],'applied')
        self.assertEqual(sum(cmd==0x1a for _,cmd,_ in self.sent),1)

    def test_stop_cleared_receipt_cannot_look_applied(self):
        self.assertTrue(self.client.apply(0,self.target,request_id=9))
        self.assertTrue(self.receive(0x8f,snapshot(state=0,flags=12,target=(0.,)*7)))
        self.assertEqual(self.client.outcomes[0],'cleared')
        self.assertFalse(self.client.busy)

    def test_draft_guards_and_revision_invalidation(self):
        for change in (dict(source=2),dict(boot=8),dict(revision=1)):
            feedback=dict(self.feedback,**change)
            self.client.set_axis_context(0,self.state,feedback,self.now)
            self.assertFalse(self.client.apply(0,self.target))
        self.client.set_axis_context(0,dict(self.state,_received_at=7.),self.feedback,self.now)
        self.assertFalse(self.client.apply(0,self.target))
        self.client.set_context(self.caps,dict(self.config,ram_revision=3))
        self.assertFalse(self.client.parameters)
        self.assertEqual(self.sent,[])

    def test_mismatched_readback_stays_unknown_and_reboot_releases(self):
        self.assertTrue(self.client.apply(0,self.target,request_id=9))
        self.assertTrue(self.receive(0x8f,snapshot(target=(2.,)+TARGET[1:])))
        self.assertTrue(self.client.busy)
        self.client.disconnected()
        self.assertTrue(self.client.busy)
        self.client.set_context(dict(self.caps,boot=8),dict(self.config,boot=8))
        self.assertFalse(self.client.busy)
        self.assertFalse(self.client.snapshots)

    def test_same_boot_reconnect_recovers_by_get_without_set_retry(self):
        self.assertTrue(self.client.apply(0,self.target,request_id=9))
        self.client.disconnected()
        self.tracker.end_session(); self.tracker.begin_session(2)
        self.client.set_context(self.caps,self.config)
        self.now+=1.;self.client.poll()
        seq,cmd,_=self.sent[-1]
        self.assertEqual(cmd,0x1b)
        self.tracker.on_transmitted(2,seq,cmd,self.now)
        self.assertTrue(self.tracker.on_frame(2,seq,0x8f,snapshot(),self.now))
        self.assertFalse(self.client.busy)
        self.assertEqual(sum(cmd==0x1a for _,cmd,_ in self.sent),1)

    def test_pending_ordinary_motion_prevents_ambiguous_new_request(self):
        self.tracker.submit(p.CMD_SET_TARGET,p.payload_set_target(0,2,1.))
        self.assertFalse(self.client.apply(0,self.target,request_id=9))
        self.assertFalse(self.client.busy)
        self.assertEqual([cmd for _,cmd,_ in self.sent],[p.CMD_SET_TARGET])

    def test_parameter_write_invalidates_cached_limit_before_next_apply(self):
        self.tracker.submit(p.CMD_PARAM_SET,p.payload_param_set(0,0x0108,.1))
        self.assertFalse(self.client.apply(0,self.target,request_id=9))
        self.assertNotIn(0,self.client.parameters)

    def test_confirmed_stop_can_clear_unknown_request_while_axis_faulted(self):
        self.assertTrue(self.client.apply(0,self.target,request_id=9))
        seq,cmd,_=self.sent[-1]; self.tracker.on_transmitted(1,seq,cmd,self.now)
        self.now+=2.;self.tracker.expire()
        fault=snapshot(request=8,state=4,flags=4,target=(0.,)*7)
        self.assertTrue(self.receive(0x8f,fault))
        self.assertTrue(self.client.busy)
        stop=self.tracker.submit(p.CMD_MOTOR_ACTION,p.payload_motor_action(0,p.ACTION_STOP))
        self.assertTrue(self.receive(p.RSP_ACK,bytes((stop,0))))
        self.assertEqual(self.sent[-1][1],0x1b)
        self.assertTrue(self.receive(0x8f,fault))
        self.assertFalse(self.client.busy,'FAULTED with a cleared target must not lock out fault recovery')
        self.assertEqual(self.client.outcomes[0],'cleared')

if __name__=='__main__': unittest.main()
