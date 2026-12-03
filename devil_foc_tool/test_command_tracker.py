"""Deterministic command correlation regression; no device or serial access."""
import unittest
from PyQt5.QtCore import QCoreApplication
import protocol as p
from command_tracker import CommandTracker

APP = QCoreApplication.instance() or QCoreApplication([])


class TrackerTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.sent = []
        self.events = []
        self.replies = []
        def send(cmd, payload, **kwargs):
            self.sent.append((cmd, payload, kwargs))
            return kwargs['seq']
        self.t = CommandTracker(send, clock=lambda: self.now)
        self.t.timer.stop()
        self.t.command_event.connect(self.events.append)
        self.t.response.connect(self.replies.append)
        self.t.begin_session(1)
        self.t.strict_seq = True

    def tearDown(self):
        self.t.deleteLater()

    def test_sent_to_reply_high_resolution(self):
        seq = self.t.submit(p.CMD_MOTOR_ACTION, p.payload_motor_action(0, p.ACTION_START))
        self.t.on_transmitted(1, seq, p.CMD_MOTOR_ACTION, 10.0003)
        self.assertTrue(self.t.on_frame(1, seq, p.RSP_ACK, bytes([seq, 0]), 10.0023))
        self.assertAlmostEqual(self.replies[0]['rtt_ms'], 2.0)
        self.assertEqual(self.replies[0]['phase'], 'ack')
        self.assertIn('不代表', self.replies[0]['detail'])

    def test_wrong_sequence_or_session_not_accepted(self):
        seq = self.t.submit(p.CMD_SET_TARGET, p.payload_set_target(0, 0, .2))
        self.assertFalse(self.t.on_frame(0, seq, p.RSP_ACK, bytes([seq, 0]), 11))
        self.assertFalse(self.t.on_frame(1, seq + 1, p.RSP_ACK, bytes([seq, 0]), 11))
        self.assertEqual(len(self.t.pending), 1)

    def test_timeout_never_retries_and_quarantines_sequence(self):
        seq = self.t.submit(p.CMD_MOTOR_ACTION, p.payload_motor_action(0, p.ACTION_START))
        self.t.on_transmitted(1, seq, p.CMD_MOTOR_ACTION, 10)
        self.now = 12
        self.t.expire()
        self.assertEqual(len(self.sent), 1)
        self.assertEqual(self.events[-1]['phase'], 'timeout')
        self.t._seq = (seq - 1) & 255
        next_seq = self.t.submit(p.CMD_PING)
        self.assertNotEqual(seq, next_seq)

    def test_duplicate_motion_rejected_stop_allowed(self):
        self.assertIsNotNone(self.t.submit(p.CMD_SET_TARGET, p.payload_set_target(0, 0, .2)))
        self.assertIsNone(self.t.submit(p.CMD_MOTOR_ACTION, p.payload_motor_action(0, p.ACTION_START)))
        self.assertIsNotNone(self.t.submit(p.CMD_MOTOR_ACTION, p.payload_motor_action(0, p.ACTION_STOP)))
        self.assertTrue(self.sent[-1][2]['priority'])

    def test_bounded_window_reserves_stop_slots(self):
        for motor in range(6):
            self.assertIsNotNone(self.t.submit(p.CMD_GET_STATUS, bytes([motor])))
        self.assertIsNone(self.t.submit(p.CMD_GET_STATUS, bytes([6])))
        self.assertIsNotNone(self.t.submit(p.CMD_MOTOR_ACTION, bytes([0, p.ACTION_STOP])))
        self.assertIsNotNone(self.t.submit(p.CMD_MOTOR_ACTION, bytes([1, p.ACTION_STOP])))
        self.assertLessEqual(len(self.t.pending), 8)

    def test_old_data_header_zero_matches_motor_pid_only(self):
        import struct
        self.t.strict_seq = False
        seq = self.t.submit(p.CMD_PARAM_GET, p.payload_param_get(0, 0x101))
        self.t.on_transmitted(1, seq, p.CMD_PARAM_GET, 10)
        wrong = struct.pack('<BHf', 1, 0x101, 2.0)
        self.assertFalse(self.t.on_frame(1, 0, p.RSP_PARAM_VALUE, wrong, 11))
        good = struct.pack('<BHf', 0, 0x101, 2.0)
        self.assertTrue(self.t.on_frame(1, 0, p.RSP_PARAM_VALUE, good, 11))
        self.assertEqual(self.replies[-1]['seq'], seq)

    def test_ack_cannot_satisfy_data_read(self):
        seq = self.t.submit(p.CMD_GET_DIAG, b'\0')
        self.t.on_transmitted(1, seq, p.CMD_GET_DIAG, 10)
        self.assertFalse(self.t.on_frame(1, seq, p.RSP_ACK, bytes([seq, 0]), 11))
        self.assertTrue(self.t.on_frame(1, seq, p.RSP_NAK, bytes([seq, 1]), 11))
        self.assertEqual(self.events[-1]['phase'], 'nak')

    def test_cancel_before_write_clears_request(self):
        seq = self.t.submit(p.CMD_PING)
        self.t.on_cancelled(1, seq, p.CMD_PING)
        self.assertFalse(self.t.pending)
        self.assertEqual(self.events[-1]['phase'], 'cancelled')

    def test_new_session_rejects_queued_old_events(self):
        seq = self.t.submit(p.CMD_MOTOR_ACTION, bytes([0, p.ACTION_START]))
        self.t.begin_session(2)
        self.assertFalse(self.t.on_frame(1, seq, p.RSP_ACK, bytes([seq, 0]), 11))
        self.assertFalse(self.replies)

    def test_reentrant_cancel_from_queued_slot_prevents_actual_write(self):
        def cancel(event):
            if event['phase'] == 'queued':
                self.t.end_session()
        self.t.command_event.connect(cancel)
        self.assertIsNone(self.t.submit(p.CMD_MOTOR_ACTION, bytes([0, p.ACTION_START])))
        self.assertFalse(self.sent)
        self.assertFalse(self.t.pending)

    def test_response_before_actual_write_is_ignored(self):
        seq = self.t.submit(p.CMD_MOTOR_ACTION, bytes([0, p.ACTION_START]))
        self.assertFalse(self.t.on_frame(1, seq, p.RSP_ACK, bytes([seq, 0]), 11))
        self.assertIn(seq, self.t.pending)

    def test_stop_sequence_ids_survive_normal_sequence_exhaustion(self):
        self.t.recent = {seq: 100 for seq in range(254)}
        self.assertIsNone(self.t.submit(p.CMD_PING))
        self.assertEqual(self.t.submit(p.CMD_MOTOR_ACTION, bytes([0, p.ACTION_STOP])), 254)
        self.assertEqual(self.t.submit(p.CMD_MOTOR_ACTION, bytes([1, p.ACTION_STOP])), 255)

    def test_offline_does_not_write(self):
        self.t.end_session()
        self.assertIsNone(self.t.submit(p.CMD_PING))
        self.assertFalse(self.sent)


if __name__ == '__main__':
    unittest.main()
