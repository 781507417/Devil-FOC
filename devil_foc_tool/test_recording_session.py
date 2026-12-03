"""Offline recording lifecycle tests; no transport or hardware discovery."""
import csv
import io
import os
import tempfile
import threading
import time
import unittest
from pathlib import Path

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5.QtWidgets import QApplication
from capture import CaptureRecorder
from recording_session import RecordingSession
from recording_panel import RecordingPanel
from capture_tab import CaptureTab

APP = QApplication.instance() or QApplication([])


def sample(motor=0, generation=7, mask=3):
    return dict(motor=motor, generation=generation, mask=mask,
                rx_monotonic=100.0, iq_a=2.5, id_a=8.0)


class GatedFile(io.StringIO):
    def __init__(self, fail=False):
        super().__init__()
        self.entered = threading.Event()
        self.gate = threading.Event()
        self.fail = fail

    def write(self, text):
        self.entered.set()
        if not self.gate.wait(3):
            raise OSError('disk gate timeout')
        if self.fail:
            raise OSError('simulated disk full')
        return super().write(text)


class RecordingTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.session = RecordingSession()
        self.addCleanup(self.session.stop, 2)
        self.session.set_connected(True, generation=7)
        self.sent = []
        self.session.telem_config_requested.connect(lambda *args: self.sent.append(args))

    def path(self, name='record.csv'):
        return Path(self.folder.name) / name

    def test_all_axes_ack_gate_and_duplicate_reply(self):
        self.assertTrue(self.session.start(self.path(), {0: (1, 10), 1: (2, 20)}))
        self.assertEqual(self.sent, [(0, 1, 10), (1, 2, 20)])
        self.assertEqual(self.session.snapshot()['state'], 'waiting')
        self.assertFalse(self.session.enqueue(sample()))
        self.session.on_subscription_result(0, 1, 10, True)
        self.session.on_subscription_result(0, 1, 10, True)
        self.assertFalse(self.session.enqueue(sample()))
        self.session.on_subscription_result(1, 2, 20, True)
        self.assertEqual(self.session.snapshot()['state'], 'recording')
        self.assertTrue(self.session.enqueue(sample()))

    def test_profile_copy_filters_generation_axis_and_unselected_channels(self):
        configs = {0: (1, 10)}
        self.assertTrue(self.session.start(self.path(), configs))
        configs[0] = (3, 1)
        self.session.on_subscription_result(0, 1, 10, True)
        raw = sample()
        self.assertEqual(self.session.enqueue_batch([raw, sample(1), sample(generation=6)]), 1)
        self.assertEqual(raw['mask'], 3)
        self.assertEqual(self.session.snapshot()['filtered'], 2)
        self.assertEqual(self.session.snapshot()['dropped'], 0)
        self.assertTrue(self.session.stop(2))
        with self.path().open(encoding='utf-8', newline='') as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]['mask'], '1')
        self.assertEqual(rows[0]['iq_a'], '2.5')
        self.assertEqual(rows[0]['id_a'], '')

    def test_stop_waiting_ignores_late_ack(self):
        self.session.start(self.path(), {0: (1, 10)})
        self.assertTrue(self.session.stop(2))
        self.session.on_subscription_result(0, 1, 10, True)
        self.assertFalse(self.session.enqueue(sample()))
        self.assertEqual(self.session.snapshot()['state'], 'stopped')
        self.assertEqual(self.sent, [(0, 1, 10), (0, 0, 10)])

    def test_one_axis_failure_revokes_all_once(self):
        self.session.start(self.path(), {0: (1, 10), 1: (2, 20)})
        self.session.on_subscription_result(0, 1, 10, True)
        self.session.on_subscription_result(1, 2, 20, False, 'subscription timeout')
        self.session.on_subscription_result(1, 2, 20, False, 'duplicate')
        self.session.stop(2)
        self.assertEqual(self.sent, [(0, 1, 10), (1, 2, 20), (0, 0, 10), (1, 0, 20)])
        self.assertEqual(self.session.snapshot()['state'], 'error')
        self.assertIn('subscription timeout', self.session.snapshot()['error'])

    def test_sync_failure_does_not_request_remaining_axes_or_recurse(self):
        def respond(motor, mask, divider):
            self.session.on_subscription_result(motor, mask, divider, False, 'offline')
        self.session.telem_config_requested.connect(respond)
        self.session.start(self.path(), {0: (1, 10), 1: (2, 20)})
        self.session.stop(2)
        self.assertEqual(self.sent, [(0, 1, 10), (0, 0, 10)])
        self.assertEqual(self.session.snapshot()['state'], 'error')

    def test_connection_generation_change_ends_recording(self):
        self.session.start(self.path(), {0: (1, 10)})
        self.session.on_subscription_result(0, 1, 10, True)
        self.session.set_connected(True)
        self.assertTrue(self.session.enqueue(sample()))
        self.session.set_connected(True, generation=8)
        self.assertFalse(self.session.enqueue(sample(generation=8)))
        self.session.stop(2)
        self.assertEqual(self.session.snapshot()['state'], 'error')

    def test_cancel_failure_visible_and_no_retry(self):
        self.session.start(self.path(), {0: (1, 10)})
        self.session.stop(2)
        self.session.on_subscription_result(0, 0, 10, False, 'cancel timeout')
        self.assertIn('cancel timeout', self.session.snapshot()['error'])
        self.assertEqual(len(self.sent), 2)

    def test_exclusive_file_failure_sends_no_subscription(self):
        self.path().write_text('keep me', encoding='utf-8')
        self.assertFalse(self.session.start(self.path(), {0: (1, 10)}))
        self.assertEqual(self.sent, [])
        self.assertEqual(self.path().read_text(encoding='utf-8'), 'keep me')

    def test_disk_error_timer_revokes_subscription(self):
        stream = GatedFile(fail=True)
        session = RecordingSession(CaptureRecorder(opener=lambda *a, **kw: stream))
        sent = []
        session.telem_config_requested.connect(lambda *args: sent.append(args))
        session.set_connected(True, 7)
        try:
            session.start('unused', {0: (1, 10)})
            session.on_subscription_result(0, 1, 10, True)
            self.assertTrue(stream.entered.wait(1))
            self.assertTrue(session.enqueue(sample()))
            stream.gate.set()
            deadline = time.monotonic() + 2
            while len(sent) < 2 and time.monotonic() < deadline:
                APP.processEvents()
                time.sleep(.01)
            self.assertEqual(sent, [(0, 1, 10), (0, 0, 10)])
            self.assertIn('disk full', session.snapshot()['error'])
            self.assertFalse(session.enqueue(sample()))
        finally:
            stream.gate.set()
            session.stop(2)

    def test_slow_writer_blocks_replacement_and_counts_queue_loss_separately(self):
        stream = GatedFile()
        session = RecordingSession(CaptureRecorder(queue_capacity=2, opener=lambda *a, **kw: stream))
        session.set_connected(True, 7)
        try:
            session.start('unused', {0: (1, 10)})
            session.on_subscription_result(0, 1, 10, True)
            self.assertTrue(stream.entered.wait(1))
            self.assertEqual(session.enqueue_batch([sample()] * 5 + [sample(1)]), 2)
            self.assertEqual(session.snapshot()['dropped'], 3)
            self.assertEqual(session.snapshot()['filtered'], 1)
            self.assertFalse(session.stop(0))
            self.assertFalse(session.start('replacement', {1: (2, 1)}))
            self.assertEqual(session.snapshot()['configs'], {0: (1, 10)})
        finally:
            stream.gate.set()
            self.assertTrue(session.stop(2))

    def test_two_panels_share_waiting_and_stop_controls(self):
        first = RecordingPanel(self.session, lambda: {0: (1, 10)})
        second = RecordingPanel(self.session, lambda: {1: (2, 20)})
        self.addCleanup(first.close)
        self.addCleanup(second.close)
        first.path_edit.setText(str(self.path()))
        first.start_btn.click()
        self.assertFalse(first.start_btn.isEnabled())
        self.assertFalse(second.start_btn.isEnabled())
        self.assertTrue(second.stop_btn.isEnabled())
        self.assertEqual(second.path_edit.text(), str(self.path()))
        self.assertIn('等待', second.status_label.text())
        second.stop_btn.click()
        self.session.stop(2)
        self.assertTrue(first.start_btn.isEnabled())
        self.assertNotEqual(first.path_edit.text(), str(self.path()))

    def test_detail_tab_locks_fixed_profile_and_preview_never_enqueues(self):
        tab = CaptureTab(session=self.session)
        self.addCleanup(tab.close)
        tab.apply_motor_count(2)
        tab.path_edit.setText(str(self.path()))
        tab.start_btn.click()
        self.assertEqual(set(self.session.snapshot()['configs']), {0, 1})
        self.assertFalse(tab.divider_spin.isEnabled())
        self.assertFalse(tab.axis_boxes[0].isEnabled())
        self.assertFalse(next(iter(tab.channel_boxes.values())).isEnabled())
        for motor, (mask, divider) in self.session.snapshot()['configs'].items():
            self.session.on_subscription_result(motor, mask, divider, True)
        tab.on_telemetry_batch([sample()] * 10)
        tab._refresh()
        self.assertEqual(self.session.snapshot()['accepted'], 0)
        self.assertTrue(tab.close_recording(2))
        self.assertTrue(tab.divider_spin.isEnabled())

    def test_detail_legacy_start_entry_still_uses_ack_gated_session(self):
        tab = CaptureTab(session=self.session)
        self.addCleanup(tab.close)
        tab.set_connected(True)
        tab.path_edit.setText(str(self.path()))
        tab._start()
        self.assertEqual(self.session.snapshot()['state'], 'waiting')
        self.assertFalse(self.session.enqueue(sample()))
        self.assertEqual(len(self.sent), 1)

    def test_panels_show_closed_file_and_pending_cancel_until_each_axis_ack(self):
        panels = [RecordingPanel(self.session, compact=compact) for compact in (False, True)]
        for panel in panels:
            self.addCleanup(panel.close)
        self.session.start(self.path(), {0: (1, 10), 1: (2, 20)})
        self.session.on_subscription_result(0, 1, 10, True)
        self.session.on_subscription_result(1, 2, 20, True)
        self.assertTrue(self.session.stop(2))
        self.assertEqual(self.session.snapshot()['state'], 'stopped')
        for panel in panels:
            with self.subTest(compact=panel.compact):
                self.assertIn('文件已关闭', panel.status_label.text())
                self.assertIn('M0、M1订阅取消等待确认', panel.status_label.text())
                self.assertTrue(panel.start_btn.isEnabled())
        self.session.on_subscription_result(0, 0, 10, True)
        for panel in panels:
            self.assertIn('M1订阅取消等待确认', panel.status_label.text())
            self.assertNotIn('M0', panel.status_label.text())
        self.session.on_subscription_result(1, 0, 20, True)
        for panel in panels:
            self.assertNotIn('取消等待确认', panel.status_label.text())
            self.assertNotIn('取消等待确认', panel.status_label.toolTip())
        self.assertEqual(self.session.snapshot()['state'], 'stopped')

    def test_panels_replace_pending_cancel_notice_with_terminal_error(self):
        panels = [RecordingPanel(self.session, compact=compact) for compact in (False, True)]
        for panel in panels:
            self.addCleanup(panel.close)
        self.session.start(self.path(), {0: (1, 10)})
        self.session.on_subscription_result(0, 1, 10, True)
        self.assertTrue(self.session.stop(2))
        for panel in panels:
            with self.subTest(compact=panel.compact):
                self.assertIn('M0订阅取消等待确认', panel.status_label.text())
        self.session.on_subscription_result(0, 0, 10, False, 'cancel timeout')
        for panel in panels:
            self.assertNotIn('取消等待确认', panel.status_label.text())
            visible_error = panel.error_label if panel.compact else panel.status_label
            self.assertIn('cancel timeout', visible_error.text())
            if panel.compact:
                self.assertFalse(panel.error_label.isHidden())
            self.assertTrue(panel.start_btn.isEnabled())
        self.assertEqual(self.session.snapshot()['state'], 'error')

    def test_inflight_raw_batch_cannot_cross_into_replacement_file(self):
        self.session.start(self.path(), {0: (1, 10)})
        self.session.on_subscription_result(0, 1, 10, True)
        paused = threading.Event()
        resume = threading.Event()
        underlying = self.session._lock

        class PausingLock:
            """Pause the raw thread between chunks, with no lock held."""
            armed = True

            def __enter__(self):
                underlying.acquire()

            def __exit__(lock_self, *args):
                should_pause = (threading.current_thread().name == 'raw-test'
                                and lock_self.armed
                                and self.session.recorder.snapshot()['accepted'] >= 256)
                if should_pause:
                    lock_self.armed = False
                underlying.release()
                if should_pause:
                    paused.set()
                    resume.wait(3)

        self.session._lock = PausingLock()
        worker = threading.Thread(target=self.session.enqueue_batch,
                                  args=([sample()] * 512,), name='raw-test')
        worker.start()
        try:
            self.assertTrue(paused.wait(1))
            self.assertTrue(self.session.stop(2))
            self.assertTrue(self.session.start(self.path('new.csv'), {0: (1, 10)}))
            self.session.on_subscription_result(0, 1, 10, True)
        finally:
            resume.set()
            worker.join(2)
        self.assertFalse(worker.is_alive())
        self.assertEqual(self.session.snapshot()['accepted'], 0)


if __name__ == '__main__':
    unittest.main()
