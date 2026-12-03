"""Offline current-unit haptics contract and lifecycle, with independent bytes."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import importlib.util
import struct
import unittest
from PyQt5.QtWidgets import QApplication
from command_tracker import CommandTracker
import protocol as p
APP = QApplication.instance() or QApplication([])
TARGET = (1.25, 0., 0., .5, .05, 1., .2)


def snapshot(boot=7, revision=2, request=9, motor=0, mode=5, state=3, flags=15, target=TARGET):
    return struct.pack('<IIIBBBB11f', boot, revision, request, motor, mode, state, flags,
                       *target, *((.1, .05, .05, .2) if flags & 2 else (0.,) * 4))


class CurrentImpedanceTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('current_impedance_codec'))
        from current_impedance_codec import CurrentImpedanceTarget
        from current_impedance_client import CurrentImpedanceClient
        self.target = CurrentImpedanceTarget(*TARGET)
        self.now = 10.
        self.sent = []
        def send(cmd, payload, **kwargs):
            self.sent.append((kwargs['seq'], cmd, bytes(payload)))
            return kwargs['seq']
        self.tracker = CommandTracker(send, clock=lambda: self.now)
        self.tracker.timer.stop(); self.tracker.begin_session(1); self.tracker.strict_seq = True
        self.client = CurrentImpedanceClient(self.tracker, clock=lambda: self.now)
        self.client.timer.stop()
        self.caps = dict(boot=7, feature_bits=4096, config_mask=1, init_reason=0)
        self.config = dict(boot=7, ram_revision=2, busy=0)
        self.client.set_context(self.caps, self.config, '1.9.0')
        self.state = dict(state=3, mode=0, faults=0, calibrated=True, aligned=True,
                          _valid=True, _received_at=self.now, angle_mech=1.25)
        self.feedback = dict(boot=7, revision=2, source=0)
        self.client.set_axis_context(0, self.state, self.feedback, self.now)
        self.client.on_parameter(0, 0x0105, 2.)
        self.client.on_parameter(0, 0x0107, 100.)
        self.confirmed = []
        self.client.applied.connect(self.confirmed.append)

    def tearDown(self):
        if hasattr(self, 'client'):
            self.client.disconnected(); self.tracker.end_session()
            self.client.deleteLater(); self.tracker.deleteLater(); APP.processEvents()

    def receive(self, payload, response=0x92):
        seq, cmd, _ = self.sent[-1]
        self.tracker.on_transmitted(1, seq, cmd, self.now)
        return self.tracker.on_frame(1, seq, response, payload, self.now)

    def test_independent_layout_and_protocol_routing(self):
        import current_impedance_codec as c
        value = c.set_payload(7, 9, 2, 0, self.target)
        self.assertEqual(value, struct.pack('<IIIB7f', 7, 9, 2, 0, *TARGET))
        self.assertEqual(c.get_payload(7, 0), struct.pack('<IB', 7, 0))
        self.assertEqual(p.decode(0x92, snapshot())['current_command_a'], struct.unpack('<f', struct.pack('<f', .05))[0])
        self.assertTrue(p.response_matches(0x1f, value, 0x92, snapshot()))
        self.assertFalse(p.response_matches(0x1f, value, 0x92, snapshot(request=10)))
        self.assertFalse(p.response_matches(0x1f, value, 0x8f, snapshot()))
        self.assertIn(5, p.MODE_NAMES)

    def test_no_kt_required_and_wire_limits_are_checked(self):
        self.client.on_parameter(0, 0x0108, 0.)
        self.assertIsNone(self.client.error(0, self.target))
        from dataclasses import replace
        for target in (replace(self.target, current_limit_a=2.1),
                       replace(self.target, velocity_limit_rad_s=101.),
                       replace(self.target, current_ff_a=.21),
                       replace(self.target, stiffness_a_rad=-1),
                       replace(self.target, damping_a_s_rad=float('nan'))):
            self.assertIsNotNone(self.client.error(0, target))
        self.assertEqual(self.sent, [])

    def test_version_and_capability_both_required(self):
        for version, bits in (('1.8.0', 4096), ('1.9.0', 2048)):
            self.client.set_context(dict(self.caps, feature_bits=bits), self.config, version)
            self.assertFalse(self.client.read_status(0))
            self.assertFalse(self.client.apply(0, self.target))
        self.assertEqual(self.sent, [])

    def test_fresh_state_source_revision_and_exclusivity_guards(self):
        for state, feedback, locked in (
            (dict(self.state, _received_at=7.), self.feedback, False),
            (dict(self.state, faults=1), self.feedback, False),
            (self.state, dict(self.feedback, source=2), False),
            (self.state, dict(self.feedback, revision=1), False),
            (self.state, self.feedback, True)):
            self.client.set_axis_context(0, state, feedback, self.now)
            self.client.locked = locked
            self.assertFalse(self.client.apply(0, self.target))
        self.assertEqual(self.sent, [])

    def test_atomic_set_exact_confirmation_and_motion_serialization(self):
        self.assertTrue(self.client.apply(0, self.target, request_id=9))
        self.assertEqual(self.sent[-1][1], 0x1f)
        self.assertIsNone(self.tracker.submit(p.CMD_SET_TARGET, p.payload_set_target(0, 2, 1.)))
        seq = self.sent[-1][0]
        self.assertFalse(self.receive(bytes((seq, 0)), p.RSP_ACK))
        self.assertEqual(self.confirmed, [])
        self.assertTrue(self.receive(snapshot()))
        self.assertFalse(self.client.busy)
        self.assertEqual(len(self.confirmed), 1)
        self.assertEqual(self.confirmed[0]['generation'], 1)

    def test_lost_set_recovers_with_get_only_and_mismatch_stays_unknown(self):
        self.assertTrue(self.client.apply(0, self.target, request_id=9))
        seq, cmd, _ = self.sent[-1]
        self.tracker.on_transmitted(1, seq, cmd, self.now)
        self.now += 2.; self.tracker.expire()
        self.assertEqual(self.sent[-1][1], 0x20)
        self.assertTrue(self.receive(snapshot(target=(2.,) + TARGET[1:])))
        self.assertTrue(self.client.busy)
        self.client.read_status(0)
        self.assertTrue(self.receive(snapshot()))
        self.assertFalse(self.client.busy)
        self.assertEqual(sum(cmd == 0x1f for _, cmd, _ in self.sent), 1)

    def test_stop_clears_target_and_never_confirms_old_draft(self):
        self.client.apply(0, self.target, request_id=9)
        self.assertTrue(self.receive(snapshot(state=0, flags=12, target=(0.,) * 7)))
        self.assertFalse(self.client.busy)
        self.assertEqual(self.confirmed, [])

    def test_disconnect_invalidates_context_without_replaying(self):
        self.client.apply(0, self.target, request_id=9)
        self.client.disconnected(); self.tracker.end_session(); self.tracker.begin_session(2)
        self.client.set_context(self.caps, self.config, '1.9.0')
        self.assertFalse(self.client.apply(0, self.target))
        self.assertFalse(self.client.parameters)
        self.assertFalse(self.client.snapshots)
        self.assertEqual(sum(cmd == 0x1f for _, cmd, _ in self.sent), 1)

    def test_old_nm_get_can_report_cleared_target_while_mode5_active(self):
        from impedance_codec import parse_snapshot
        value = parse_snapshot(snapshot(mode=5, flags=12, target=(0.,) * 7))
        self.assertEqual(value['flags'] & 3, 0)

    def test_bad_current_snapshot_never_enters_worker_or_tracker(self):
        import current_impedance_codec as c
        from serial_link import SerialLink
        link = SerialLink(buffered_telemetry=True)
        for payload in (snapshot()[:-1], snapshot(flags=31), snapshot(mode=4),
                        snapshot(target=(float('nan'),) + TARGET[1:])):
            with self.assertRaises(ValueError): c.parse_snapshot(payload)
            link._dispatch(p.build_frame(0x92, payload))
        self.assertEqual(link.metrics_snapshot()['malformed_frames'], 4)

    def test_contradictory_valid_targets_cannot_confirm_pending_request(self):
        import current_impedance_codec as c
        self.client.apply(0,self.target,request_id=9)
        for mode,state in ((4,0),(5,1),(5,2),(5,4)):
            packet=snapshot(mode=mode,state=state,flags=13)
            with self.assertRaises(ValueError): c.parse_snapshot(packet)
            self.assertFalse(self.receive(packet))
            self.assertTrue(self.client.busy)
            self.assertEqual(self.confirmed,[])


if __name__ == '__main__': unittest.main()
