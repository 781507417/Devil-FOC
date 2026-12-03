import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import unittest
import struct
from PyQt5.QtWidgets import QApplication
import protocol as p
from command_tracker import CommandTracker

APP = QApplication.instance() or QApplication([])


class JobClientTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.sent = []
        def send(cmd, payload, priority=False, seq=None):
            self.sent.append((seq, cmd, payload))
            return seq
        self.tracker = CommandTracker(send, clock=lambda: self.now)
        self.tracker.begin_session(1)
        self.tracker.strict_seq = True

    def receive(self, cmd, payload):
        seq, sent_cmd, _ = self.sent[-1]
        self.tracker.on_transmitted(1, seq, sent_cmd, self.now)
        return self.tracker.on_frame(1, seq, cmd, payload, self.now)

    def test_tracker_rejects_old_boot_job_page_and_wrong_length(self):
        self.assertTrue(hasattr(p, 'CMD_GET_JOB'))
        seq = self.tracker.submit(p.CMD_GET_JOB, struct.pack('<II', 7, 9))
        self.tracker.on_transmitted(1, seq, p.CMD_GET_JOB, self.now)
        job = struct.pack('<IIBBBBBBBBIII', 7, 9, 1, 0, 1, 5, 0, 2, 13, 30, 100, 2, 0)
        for bad in (job[:-1], struct.pack('<I', 8) + job[4:], job[:4] + struct.pack('<I', 10) + job[8:]):
            self.assertFalse(self.tracker.on_frame(1, seq, p.RSP_JOB, bad, self.now))
        self.assertTrue(self.tracker.on_frame(1, seq, p.RSP_JOB, job, self.now))

    def make_client(self):
        import job_client
        client = job_client.JobClient(self.tracker, clock=lambda: self.now)
        client.connected()
        self.receive(p.RSP_CAPS, p.encode('CAPS', (7, 1, 31, 1, 1, 13, 1, 1, 0, 0)))
        self.receive(p.RSP_CONFIG, p.encode('CONFIG', (7, 1, 1, 0, 2, 0, 0, 0, 0, 0)))
        return client

    def test_acceptance_loss_queries_exact_id_without_restarting_and_disconnect_unknown(self):
        self.assertTrue(os.path.exists(os.path.join(os.path.dirname(__file__), 'job_client.py')), 'job client missing')
        client = self.make_client()
        self.assertTrue(client.start_tune(0, False, request_id=9))
        self.assertTrue(client.busy)
        self.now += .21
        client.poll()
        self.assertEqual(self.sent[-1][1:], (p.CMD_GET_JOB, bytes.fromhex('0700000009000000')))
        self.now += .21
        client.poll()
        self.assertEqual(sum(cmd == p.CMD_AUTOTUNE_START for _, cmd, _ in self.sent), 1)
        client.disconnected()
        self.assertEqual(client.session.outcome, 'unknown')
        self.assertTrue(client.busy)

    def test_terminal_partial_success_and_cancel_are_not_retried(self):
        self.assertTrue(os.path.exists(os.path.join(os.path.dirname(__file__), 'job_client.py')), 'job client missing')
        client = self.make_client()
        client.start_tune(0, True, request_id=9)
        self.assertTrue(client.cancel())
        self.assertFalse(client.cancel())
        self.receive(p.RSP_JOB, p.encode('JOB', (7, 9, 1, 0, 4, 8, 17, 12, 13, 100, 10000, 3, 9)))
        self.assertFalse(client.busy)
        self.assertIn('RAM', client.session.message)
        self.assertIn('Flash', client.session.message)
        self.assertEqual(sum(cmd == p.CMD_CANCEL_JOB for _, cmd, _ in self.sent), 1)

    def test_capability_absence_and_reboot_prevent_writes(self):
        self.assertTrue(os.path.exists(os.path.join(os.path.dirname(__file__), 'job_client.py')), 'job client missing')
        client = self.make_client()
        client.caps['feature_bits'] = 0
        self.assertFalse(client.start_tune(0))
        client.caps['feature_bits'] = 31
        client.start_tune(0, request_id=9)
        client.accept_caps(dict(client.caps, boot=8))
        self.assertEqual(client.session.outcome, 'unknown')
        self.assertIsNone(client.config)

    def test_remote_active_job_is_discovered_before_allowing_writes(self):
        client = self.make_client()
        self.tracker.submit(p.CMD_CONFIG_STATUS)
        self.receive(p.RSP_CONFIG, p.encode('CONFIG', (7, 1, 1, 0, 2, 0, 0, 0, 1, 0)))
        self.assertEqual(self.sent[-1][1:], (p.CMD_GET_JOB, bytes.fromhex('0700000000000000')))
        self.receive(p.RSP_JOB, p.encode('JOB', (7, 99, 1, 0, 1, 5, 0, 2, 13, 30, 100, 2, 0)))
        self.assertEqual(client.session.request_id, 99)
        self.assertTrue(client.busy)

    def test_result_page_timeout_retries_only_read_and_load_refreshes_parameters(self):
        client = self.make_client()
        refreshed = []
        client.refresh_parameters.connect(lambda: refreshed.append(True))
        self.assertTrue(client.config_action('load', request_id=9))
        self.receive(p.RSP_JOB, p.encode('JOB', (7, 9, 3, 0, 3, 7, 0, 255, 0, 100, 100, 3, 1)))
        self.assertEqual(refreshed, [True])
        client.session.kind = 1
        client._results_pending = [0]
        self.now += .21
        client.poll()
        seq, cmd, _ = self.sent[-1]
        self.assertEqual(cmd, p.CMD_GET_JOB_RESULT)
        self.tracker.on_transmitted(1, seq, cmd, self.now)
        self.now += 1.3
        self.tracker.expire()
        self.now += .21
        client.poll()
        self.assertEqual(sum(cmd == p.CMD_GET_JOB_RESULT for _, cmd, _ in self.sent), 2)
        self.assertEqual(sum(cmd == p.CMD_CONFIG_LOAD for _, cmd, _ in self.sent), 1)

    def test_algorithm_apply_is_single_atomic_group_and_queries_are_5hz(self):
        client = self.make_client()
        self.assertTrue(client.apply_algorithms(0, 2, 1, 0))
        self.assertEqual(self.sent[-1][1:], (p.CMD_APPLY_ALGORITHMS, bytes.fromhex('070000000002010002000000')))
        self.receive(p.RSP_CONFIG, p.encode('CONFIG', (7, 1, 1, 0, 3, 0, 0, 0, 0, 0)))
        client.start_tune(request_id=9)
        before = len(self.sent)
        self.now += .1
        client.poll()
        self.assertEqual(len(self.sent), before)
        self.now += .1
        client.poll()
        self.assertEqual(self.sent[-1][1], p.CMD_GET_JOB)
        self.receive(p.RSP_JOB, p.encode('JOB', (7, 9, 1, 0, 1, 5, 0, 2, 13, 30, 100, 3, 0)))
        self.now += .2
        client.poll()
        self.assertEqual(sum(cmd == p.CMD_GET_JOB for _, cmd, _ in self.sent), 2)

    def test_idle_revision_and_legacy_zero_id_busy_are_refreshed(self):
        client = self.make_client()
        self.now += 1.01
        client.poll()
        self.assertEqual(self.sent[-1][1], p.CMD_CONFIG_STATUS)
        self.assertEqual(sum(cmd == p.CMD_CONFIG_STATUS for _, cmd, _ in self.sent), 2)
        self.receive(p.RSP_CONFIG, p.encode('CONFIG', (7, 1, 1, 0, 5, 0, 0, 0, 1, 0)))
        self.assertTrue(client.busy)
        self.receive(p.RSP_JOB, p.encode('JOB', (7, 0, 1, 0, 1, 3, 0, 255, 13, 30, 100, 5, 0)))
        self.assertIsNone(client.session)
        self.now += 1.01
        client.poll()
        self.assertEqual(self.sent[-1][1], p.CMD_CONFIG_STATUS)

        self.receive(p.RSP_CONFIG, p.encode('CONFIG', (7, 1, 1, 0, 6, 0, 0, 0, 0, 0)))
        self.assertFalse(client.busy)
        client.start_tune(request_id=9)
        self.assertEqual(self.sent[-1][2][-4:], bytes.fromhex('06000000'))

    def test_new_boot_busy_discovers_new_job_and_stops_old_result_pages(self):
        client = self.make_client()
        client.start_tune(request_id=9)
        client._results_pending = [1, 2]
        client.disconnected()
        client.online = True
        client.accept_caps(dict(client.caps or {}, boot=8, contract=1, feature_bits=31, tune_mask=1,
            config_mask=1, max_candidates=13, presets=1, schema=1, init_reason=0, reserved=0))
        self.assertEqual(client._results_pending, [])
        self.tracker.submit(p.CMD_CONFIG_STATUS)
        self.receive(p.RSP_CONFIG, p.encode('CONFIG', (8, 1, 1, 0, 2, 0, 0, 0, 1, 0)))
        self.assertEqual(self.sent[-1][1:], (p.CMD_GET_JOB, bytes.fromhex('0800000000000000')))
        self.receive(p.RSP_JOB, p.encode('JOB', (8, 99, 1, 0, 1, 5, 0, 2, 13, 30, 100, 2, 0)))
        self.assertEqual((client.session.boot, client.session.request_id), (8, 99))
        self.assertEqual(client.previous_reports[-1]['outcome'], 'unknown')

    def test_legacy_parameter_write_ack_invalidates_stale_revision(self):
        client = self.make_client()
        self.tracker.submit(p.CMD_PARAM_SET, p.payload_param_set(0, 0x0101, .2))
        seq = self.sent[-1][0]
        self.receive(p.RSP_ACK, bytes((seq, 0)))
        self.assertIsNone(client.config)
        self.assertFalse(client.start_tune(request_id=9))
        self.assertEqual(self.sent[-1][1], p.CMD_CONFIG_STATUS)

    def test_terminal_old_boot_is_labeled_history_and_cannot_fetch_old_pages(self):
        client = self.make_client()
        client.start_tune(request_id=9)
        client.session.accept(p.decode(p.RSP_JOB, p.encode('JOB', (7, 9, 1, 0, 3, 7, 0, 12, 13, 100, 100, 3, 11))))
        client._results_pending = [0, 1]
        client.accept_caps(dict(client.caps, boot=8))
        self.assertIn('历史结果', client.session.message)
        self.assertIn('不代表当前', client.session.message)
        self.assertIsNone(client.config)
        before = sum(cmd == p.CMD_GET_JOB_RESULT for _, cmd, _ in self.sent)
        self.now += .21
        client.poll()
        self.assertEqual(sum(cmd == p.CMD_GET_JOB_RESULT for _, cmd, _ in self.sent), before)


if __name__ == '__main__':
    unittest.main()
