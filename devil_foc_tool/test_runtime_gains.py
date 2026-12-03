"""Offline FW 1.8 runtime-gain wire and lifecycle regressions; no devices."""
import importlib.util
import math
import struct
import unittest
from PyQt5.QtCore import QCoreApplication
from command_tracker import CommandTracker
from serial_link import SerialLink
import protocol

APP = QCoreApplication.instance() or QCoreApplication([])
OLD = (1., 2., .1)
NEW = (3., 4., .2)


def status(boot=7, request=0, expected=0, applied=0, revision=2, sample=0,
           motor=0, loop=0, algorithm=0, state=0, reason=0, flags=1,
           requested_algorithm=0, reserved=0, requested=(0., 0., 0.), current=OLD):
    return struct.pack('<6I8B6f', boot, request, expected, applied, revision, sample,
                       motor, loop, algorithm, state, reason, flags,
                       requested_algorithm, reserved, *requested, *current)


class CodecTests(unittest.TestCase):
    def codec(self):
        self.assertIsNotNone(importlib.util.find_spec('runtime_gains'),
                             'FW 1.8 runtime-gain codec/client is missing')
        import runtime_gains
        return runtime_gains

    def test_golden_set_get_status_layouts(self):
        c = self.codec()
        packet = c.set_payload(0x11223344, 0x55667788, 0x01020304, 1, 2, 0,
                               (1.25, 2.5, .5))
        self.assertEqual(packet.hex(),
                         '443322118877665504030201010200000000a03f000020400000003f')
        self.assertEqual(c.get_payload(0x11223344, 0x55667788, 1, 2).hex(),
                         '44332211887766550102')
        value = c.parse_status(status())
        self.assertEqual(value['current_revision'], 2)
        self.assertEqual(value['current_algo'], 0)
        self.assertEqual(struct.pack('<3f', *value['current_values']), struct.pack('<3f', *OLD))
        self.assertEqual(protocol.CMD_RUNTIME_GAINS_SET, 0x1d)
        self.assertEqual(protocol.CMD_RUNTIME_GAINS_GET, 0x1e)
        self.assertEqual(protocol.RSP_RUNTIME_GAINS_STATUS, 0x91)
        self.assertEqual(protocol.decode(0x91, status()), value)

    def test_exact_identity_and_zero_request_reads_latest_receipt(self):
        c = self.codec()
        request = c.set_payload(7, 9, 2, 0, 0, 0, NEW)
        packet = status(request=9, expected=2, state=1, requested=NEW)
        self.assertTrue(protocol.response_matches(0x1d, request, 0x91, packet))
        for change in (dict(boot=8), dict(request=10), dict(motor=1), dict(loop=1)):
            self.assertFalse(protocol.response_matches(0x1d, request, 0x91,
                status(request=change.pop('request', 9), expected=2, state=1,
                       requested=NEW, **change)))
        self.assertTrue(protocol.response_matches(0x1e, c.get_payload(7, 0, 0, 0), 0x91, packet))
        self.assertFalse(protocol.response_matches(0x1e, c.get_payload(7, 10, 0, 0), 0x91, packet))

    def test_all_algorithms_use_existing_parameter_bounds_and_wire_float32(self):
        c = self.codec()
        expected = {(0, 0): (0x101, 0x102, 0x113), (1, 1): (0x11a, 0x11d, 0x120),
                    (2, 2): (0x111, 0x124, 0x127)}
        for key, ids in expected.items():
            self.assertEqual(c.parameter_ids(*key), ids)
        c.set_payload(7, 9, 2, 0, 0, 1, (.0001, .1, .1))
        for values in ((math.nan, 1., 1.), (1., math.inf, 1.), (-1., 2., 3.),
                       (1001., 2., 3.), (1., 2.), (1., 2., 3., 4.)):
            with self.assertRaises(ValueError): c.set_payload(7, 9, 2, 0, 0, 0, values)

    def test_ladrc_input_gain_accepts_firmware_range_above_old_host_cap(self):
        # A hypothetical 20 uH current plant has b0=1/L=50000 A/(V*s).
        # This is an independent units/range fixture, not a motor estimate.
        # The board and runtime-gain contract allow b0 through 1e6 on all loops.
        codec = self.codec()
        for loop in range(3):
            for gain in (50000., 1000000.):
                try:
                    packet = codec.set_payload(7, 9, 2, 0, loop, 1, (gain, 10., 30.))
                except ValueError as exc:
                    self.fail('Firmware-valid b0 was rejected by the host: %s' % exc)
                self.assertEqual(struct.unpack_from('<3f', packet, 16), (gain, 10., 30.))
            with self.assertRaises(ValueError):
                codec.set_payload(7, 9, 2, 0, loop, 1, (1000001., 10., 30.))

    def test_status_validation_and_serial_worker_reject_malformed_frames(self):
        c = self.codec()
        packets = [status()[:-1], status(reserved=1), status(flags=8), status(state=5),
                   status(motor=2), status(loop=3), status(algorithm=3),
                   status(current=(math.nan, 2., 3.))]
        link = SerialLink(buffered_telemetry=True)
        for packet in packets:
            with self.assertRaises(ValueError): c.parse_status(packet)
            link._dispatch(protocol.build_frame(0x91, packet))
        self.assertEqual(link.metrics_snapshot()['malformed_frames'], len(packets))
        link._dispatch(protocol.build_frame(0x91, status()))
        self.assertEqual(link.metrics_snapshot()['malformed_frames'], len(packets))


class ClientTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('runtime_gains'),
                             'FW 1.8 runtime-gain lifecycle is missing')
        from runtime_gains import RuntimeGainsClient
        self.now = 10.
        self.sent = []
        def send(cmd, payload, **kw):
            self.sent.append((kw['seq'], cmd, bytes(payload)))
            return kw['seq']
        self.tracker = CommandTracker(send, clock=lambda: self.now)
        self.tracker.timer.stop()
        self.tracker.begin_session(1)
        self.tracker.strict_seq = True
        self.client = RuntimeGainsClient(self.tracker, clock=lambda: self.now)
        self.client.timer.stop()
        self.caps = dict(boot=7, contract=1, feature_bits=2048, config_mask=3, init_reason=0)
        self.config = dict(boot=7, ram_revision=2, busy=0)
        self.client.set_context(self.caps, self.config, '1.8.0', locked=False)
        self.applied = []
        self.client.applied.connect(self.applied.append)

    def tearDown(self):
        if hasattr(self, 'client'):
            self.client.disconnected()
            self.tracker.end_session()
            self.client.deleteLater()
            self.tracker.deleteLater()
            APP.processEvents()

    def receive(self, packet, response=0x91):
        seq, cmd, _ = self.sent[-1]
        self.tracker.on_transmitted(self.tracker.generation, seq, cmd, self.now)
        return self.tracker.on_frame(self.tracker.generation, seq, response, packet, self.now)

    def read_current(self, **changes):
        self.assertTrue(self.client.read(0, 0))
        self.assertTrue(self.receive(status(**changes)))

    def applied_packet(self, **changes):
        values = dict(request=9, expected=2, applied=3, revision=3, sample=42,
                      state=2, flags=5, requested=NEW, current=NEW)
        values.update(changes)
        return status(**values)

    def test_old_firmware_or_missing_capability_never_sends_new_commands(self):
        for firmware, bits in (('1.7.0', 2048), ('1.8.0', 1024), ('unknown', 2048)):
            self.client.set_context(dict(self.caps, feature_bits=bits), self.config, firmware)
            self.assertFalse(self.client.supports(0))
            self.assertFalse(self.client.read(0, 0))
            self.assertFalse(self.client.apply(0, 0, 0, NEW))
        self.assertEqual(self.sent, [])

    def test_successful_get_is_required_and_current_revision_overrides_old_job_config(self):
        self.assertFalse(self.client.apply(0, 0, 0, NEW))
        self.read_current(revision=5)
        self.assertTrue(self.client.apply(0, 0, 0, NEW, request_id=9))
        self.assertEqual(struct.unpack_from('<I', self.sent[-1][2], 8)[0], 5)
        self.assertEqual(self.tracker.pending[self.sent[-1][0]]['motor'], 0)

    def test_queued_is_not_applied_and_exact_readback_emits_once(self):
        self.read_current()
        self.assertTrue(self.client.apply(0, 0, 0, NEW, request_id=9))
        self.assertTrue(self.receive(status(request=9, expected=2, state=1, requested=NEW)))
        self.assertTrue(self.client.busy)
        self.assertEqual(self.applied, [])
        self.assertEqual(self.sent[-1][1], 0x1e)
        self.assertTrue(self.receive(self.applied_packet()))
        self.assertFalse(self.client.busy)
        self.assertEqual(len(self.applied), 1)
        self.assertEqual(self.applied[0]['request_id'], 9)
        self.assertEqual(self.applied[0]['generation'], 1)
        self.client.poll()
        self.assertEqual(len(self.applied), 1)

    def test_timeout_queries_request_id_only_and_never_replays_set(self):
        self.read_current()
        self.assertTrue(self.client.apply(0, 0, 0, NEW, request_id=9))
        seq, cmd, _ = self.sent[-1]
        self.tracker.on_transmitted(1, seq, cmd, self.now)
        self.now += 2.
        self.tracker.expire()
        self.assertEqual(self.sent[-1][1:], (0x1e, struct.pack('<IIBB', 7, 9, 0, 0)))
        self.assertTrue(self.receive(self.applied_packet()))
        self.assertFalse(self.client.busy)
        self.assertEqual(sum(cmd == 0x1d for _, cmd, _ in self.sent), 1)

    def test_changed_intent_or_missing_match_flag_cannot_confirm_old_write(self):
        self.read_current()
        draft = list(NEW)
        self.assertTrue(self.client.apply(0, 0, 0, draft, request_id=9))
        draft[0] = 99.
        self.assertEqual(struct.unpack_from('<3f', self.sent[-1][2], 16),
                         struct.unpack('<3f', struct.pack('<3f', *NEW)))
        self.assertTrue(self.receive(self.applied_packet(requested=(9., 4., .2))))
        self.assertTrue(self.client.busy)
        self.assertEqual(self.applied, [])
        self.assertTrue(self.client.read(0, 0))
        self.assertTrue(self.receive(self.applied_packet(flags=1)))
        self.assertTrue(self.client.busy)
        self.assertEqual(self.applied, [])

    def test_same_decimal_wire_rounding_confirms_but_one_bit_change_does_not(self):
        self.read_current()
        self.assertTrue(self.client.apply(0, 0, 0, NEW, request_id=9))
        wire = bytearray(self.applied_packet())
        wire[-1] ^= 1
        self.assertTrue(self.receive(bytes(wire)))
        self.assertTrue(self.client.busy)
        self.assertEqual(self.applied, [])

    def test_wrong_boot_axis_loop_or_id_is_ignored_by_tracker(self):
        self.read_current()
        self.assertTrue(self.client.apply(0, 0, 0, NEW, request_id=9))
        for change in (dict(boot=8), dict(motor=1), dict(loop=1), dict(request=10)):
            self.assertFalse(self.receive(self.applied_packet(**change)))
        self.assertTrue(self.client.busy)
        self.assertEqual(self.applied, [])

    def test_bounded_get_recovery_stays_locked_until_manual_reconciliation(self):
        self.read_current()
        self.assertTrue(self.client.apply(0, 0, 0, NEW, request_id=9))
        for _ in range(30):
            self.now += 2.
            self.tracker.expire()
            self.client.poll()
        self.assertTrue(self.client.busy)
        self.assertFalse(self.client.apply(0, 0, 0, NEW))
        self.assertLessEqual(sum(cmd == 0x1e for _, cmd, _ in self.sent), 9)
        count = len(self.sent)
        self.now += 100.
        self.client.poll()
        self.assertEqual(len(self.sent), count)
        self.assertTrue(self.client.read(0, 0))
        self.assertTrue(self.receive(self.applied_packet()))
        self.assertFalse(self.client.busy)
        self.assertEqual(sum(cmd == 0x1d for _, cmd, _ in self.sent), 1)

    def test_reconnect_clears_current_proof_and_does_not_resume_write(self):
        self.read_current()
        self.assertTrue(self.client.apply(0, 0, 0, NEW, request_id=9))
        count = len(self.sent)
        self.client.disconnected()
        self.tracker.end_session()
        self.tracker.begin_session(2)
        self.client.set_context(self.caps, self.config, '1.8.0')
        self.assertFalse(self.client.busy)
        self.assertEqual(self.client.statuses, {})
        self.assertFalse(self.client.apply(0, 0, 0, NEW))
        self.client.poll()
        self.assertEqual(len(self.sent), count)

    def test_external_lock_or_different_algorithm_blocks_write(self):
        self.read_current()
        self.client.set_context(self.caps, self.config, '1.8.0', locked=True)
        self.assertFalse(self.client.apply(0, 0, 0, NEW))
        self.client.set_context(self.caps, self.config, '1.8.0', locked=False)
        self.assertFalse(self.client.apply(0, 0, 1, (1., 1., 1.)))
        self.assertEqual(sum(cmd == 0x1d for _, cmd, _ in self.sent), 0)

    def test_gain_edit_delay_keeps_same_session_revision_proof_valid(self):
        self.read_current()
        self.now += 10.
        self.client.set_context(dict(self.caps), dict(self.config), '1.8.0')
        self.assertTrue(self.client.apply(0, 0, 0, NEW, request_id=9))
        self.assertEqual([cmd for _, cmd, _ in self.sent], [0x1e, 0x1d])

    def test_revision_conflict_never_retries_set_and_known_revision_change_needs_get(self):
        self.read_current()
        self.client.set_context(self.caps, dict(self.config, ram_revision=3), '1.8.0')
        self.assertFalse(self.client.apply(0, 0, 0, NEW, request_id=9))
        self.read_current(revision=3)
        self.assertTrue(self.client.apply(0, 0, 0, NEW, request_id=9))
        seq = self.sent[-1][0]
        self.assertTrue(self.receive(bytes((seq, 8)), response=protocol.RSP_NAK))
        self.assertTrue(self.client.busy)
        self.assertEqual(self.sent[-1][1], 0x1e)
        self.assertEqual(sum(cmd == 0x1d for _, cmd, _ in self.sent), 1)

    def test_late_set_reply_cannot_overwrite_newer_applied_get_snapshot(self):
        self.read_current()
        self.assertTrue(self.client.apply(0, 0, 0, NEW, request_id=9))
        seq, cmd, _ = self.sent[-1]
        self.tracker.on_transmitted(1, seq, cmd, self.now)
        self.now += .6
        self.client.poll()
        self.assertTrue(self.receive(self.applied_packet()))
        self.assertFalse(self.client.busy)
        self.assertTrue(self.tracker.on_frame(1, seq, 0x91,
            status(request=9, expected=2, state=1, requested=NEW), self.now))
        self.assertEqual(self.client.statuses[(0, 0)]['request_state'], 2)
        self.assertEqual(self.client.statuses[(0, 0)]['current_revision'], 3)

    def test_malformed_apply_values_are_rejected_without_sending(self):
        self.read_current()
        self.assertFalse(self.client.apply(0, 0, 0, None))
        self.assertEqual([cmd for _, cmd, _ in self.sent], [0x1e])

    def test_authoritative_set_nak_reconciles_fresh_current_read_without_replay(self):
        for code in (8, 4):
            with self.subTest(code=code):
                self.read_current()
                self.assertTrue(self.client.apply(0, 0, 0, NEW, request_id=9 + code))
                seq = self.sent[-1][0]
                self.assertTrue(self.receive(bytes((seq, code)), response=protocol.RSP_NAK))
                self.assertTrue(self.client.busy)
                self.assertEqual(self.sent[-1][1:], (0x1e, struct.pack('<IIBB', 7, 0, 0, 0)))
                for change in (dict(boot=8), dict(motor=1), dict(loop=1)):
                    self.assertFalse(self.receive(status(**change)))
                    self.assertTrue(self.client.busy)
                self.assertTrue(self.receive(status()))
                self.assertFalse(self.client.busy)
                self.assertEqual(self.client.receipt['request_state'], 3)
                self.assertEqual(self.client.receipt['nak_code'], code)
                self.assertIn('拒绝', self.client.notice)
                self.assertEqual(self.applied, [])
        self.assertEqual(sum(cmd == 0x1d for _, cmd, _ in self.sent), 2)

    def test_read_queued_before_set_nak_cannot_unlock_rejected_request(self):
        self.read_current()
        self.assertTrue(self.client.read(0, 0))
        old_seq = self.sent[-1][0]
        self.tracker.on_transmitted(1, old_seq, 0x1e, self.now)
        self.assertTrue(self.client.apply(0, 0, 0, NEW, request_id=9))
        self.now += .1
        seq = self.sent[-1][0]
        self.assertTrue(self.receive(bytes((seq, 8)), response=protocol.RSP_NAK))
        self.assertTrue(self.tracker.on_frame(1, old_seq, 0x91, status(), self.now))
        self.assertTrue(self.client.busy, 'only a GET issued after the NAK can reconcile it')
        self.assertTrue(self.client.read(0, 0))
        self.assertTrue(self.receive(status()))
        self.assertFalse(self.client.busy)
        self.assertEqual(sum(cmd == 0x1d for _, cmd, _ in self.sent), 1)

    def test_full_local_window_rejects_before_creating_uncertain_write(self):
        self.read_current()
        for pid in range(0x101, 0x107):
            self.tracker.submit(protocol.CMD_PARAM_GET, protocol.payload_param_get(0, pid))
        self.assertFalse(self.client.apply(0, 0, 0, NEW, request_id=9))
        self.assertFalse(self.client.busy)
        self.assertEqual(sum(cmd == 0x1d for _, cmd, _ in self.sent), 0)

    def test_rejected_receipt_retains_reason_and_never_emits_applied(self):
        self.read_current()
        self.assertTrue(self.client.apply(0, 0, 0, NEW, request_id=9))
        self.assertTrue(self.receive(status(request=9, expected=2, state=3,
                                            reason=16, requested=NEW)))
        self.assertFalse(self.client.busy)
        self.assertEqual(self.client.receipt['reason'], 16)
        self.assertTrue(self.client.notice)
        self.assertEqual(self.applied, [])

    def test_identical_context_emits_no_recursive_changed_signal(self):
        changes = []
        self.client.changed.connect(lambda: changes.append(True))
        self.client.set_context(dict(self.caps), dict(self.config), '1.8.0', locked=False)
        self.assertEqual(changes, [])


if __name__ == '__main__':
    unittest.main()
