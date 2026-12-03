"""Offline telemetry admission and USB-reset recovery through the real GUI broker.

No port enumeration or transport handle is opened; only the final wire-send
boundary is replaced by an in-memory collector.
"""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import struct
import tempfile
import time
import unittest
from unittest.mock import patch, PropertyMock
from PyQt5.QtWidgets import QApplication
from main import MainWindow
from telemetry_subscriptions import TelemetrySubscriptions
from transport_stats import LAYOUT
import protocol

APP = QApplication.instance() or QApplication([])


def until(predicate, timeout=.35):
    deadline = time.perf_counter() + timeout
    while time.perf_counter() < deadline:
        APP.processEvents()
        if predicate():
            return True
        time.sleep(.002)
    return bool(predicate())


class TelemetryRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.w = MainWindow(refresh_ports=False)
        for timer in (self.w.poll_timer, self.w.health_timer, self.w.view_timer,
                      self.w.commands.timer, self.w.jobs.timer):
            timer.stop()
        self.w.link._generation = 7
        self.connected = patch.object(type(self.w.link), 'is_open',
                                      new_callable=PropertyMock, return_value=True)
        self.connected.start()
        self.w.commands.begin_session(7)
        self.w._ready = True
        self.w._set_operational(True)
        self.w.jobs.caps = {'boot': 123, 'feature_bits': 0}
        self.sent = []
        self.w.commands.send = lambda cmd, payload, **kw: (
            self.sent.append((cmd, bytes(payload), kw['seq'])) or kw['seq'])

    def tearDown(self):
        self.w.recording.stop(2)
        self.connected.stop()
        with patch('main.QMessageBox.warning'):
            self.w.close()
        APP.processEvents()
        self.w.deleteLater()
        self.temp.cleanup()

    def configs(self):
        return [struct.unpack('<BIB', payload) for cmd, payload, _ in self.sent
                if cmd == protocol.CMD_TELEM_CONFIG]

    def fill_window(self):
        for pid in range(0x101, 0x107):
            self.w.commands.submit(protocol.CMD_PARAM_GET,
                                   protocol.payload_param_get(0, pid))
        self.assertEqual(len(self.w.commands.pending), 6)

    def free_window(self):
        for seq, item in list(self.w.commands.pending.items()):
            if item['cmd'] != protocol.CMD_TELEM_CONFIG:
                self.w.commands._finish(seq, 'reply', 'offline read completed')

    def ack(self):
        seq, item = next((seq, item) for seq, item in self.w.commands.pending.items()
                         if item['cmd'] == protocol.CMD_TELEM_CONFIG)
        now = time.perf_counter()
        self.w.commands.on_transmitted(7, seq, item['cmd'], now)
        self.assertTrue(self.w.commands.on_frame(7, seq, protocol.RSP_ACK,
                                                 bytes((seq, 0)), now))

    def stats(self, resets, boot=123, generation=7, backend=0):
        payload = LAYOUT.pack(boot, backend, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, resets)
        self.w._on_response(dict(response_cmd=protocol.RSP_TRANSPORT_STATS,
                                 response_payload=payload, generation=generation,
                                 received_at=time.perf_counter()))

    def test_scope_start_waits_for_local_capacity_then_sends_once(self):
        self.fill_window()
        self.w.scope_tab.start_btn.setChecked(True)
        self.assertEqual(self.configs(), [])
        self.assertIsNotNone(self.w.scope_tab._pending_config,
                             'local capacity must not make device state uncertain')
        self.free_window()
        self.assertTrue(until(lambda: len(self.configs()) == 1))
        self.assertEqual(self.configs(), [(0, 73, 5)])
        self.ack()
        self.assertEqual(self.w.scope_tab._active_config, (0, 73, 5))

    def test_cancel_while_locally_deferred_never_sends_abandoned_start(self):
        self.fill_window()
        self.w.scope_tab.start_btn.setChecked(True)
        self.w.scope_tab.start_btn.setChecked(False)
        self.assertEqual(self.w.subscriptions.desired(0), (0, 1))
        self.free_window()
        self.assertTrue(until(lambda: bool(self.configs())))
        self.assertEqual(self.configs(), [(0, 0, 1)])
        self.ack()
        self.assertIsNone(self.w.scope_tab._pending_config)
        self.assertFalse(self.w.scope_tab.start_btn.isChecked())

    def test_cancel_sent_start_waits_for_real_stop_ack(self):
        self.w.scope_tab.start_btn.setChecked(True)
        self.w.scope_tab.start_btn.setChecked(False)
        self.assertEqual(self.configs(), [(0, 73, 5)])
        self.ack()
        self.assertEqual(self.configs(), [(0, 73, 5), (0, 0, 1)])
        self.assertEqual(self.w.scope_tab._pending_config, (0, 0, 1))
        self.ack()
        self.assertIsNone(self.w.scope_tab._pending_config)
        self.assertIsNone(self.w.scope_tab._active_config)

    def test_disconnection_discards_deferred_demand(self):
        self.fill_window()
        self.w.scope_tab.start_btn.setChecked(True)
        self.w._on_session_changed(7, False)
        self.free_window()
        until(lambda: False, .12)
        self.assertEqual(self.configs(), [])
        self.assertEqual(self.w.subscriptions.desired(0), (0, 1))

    def test_local_capacity_deferral_has_a_deadline_and_does_not_restart(self):
        with patch.object(TelemetrySubscriptions, 'DEFER_TIMEOUT_S', .08, create=True):
            self.fill_window()
            self.w.scope_tab.start_btn.setChecked(True)
            self.assertIsNotNone(self.w.scope_tab._pending_config)
            self.assertTrue(until(lambda: self.w.scope_tab._pending_config is None))
            self.free_window()
            until(lambda: False, .12)
            self.assertEqual(self.configs(), [])

    def test_usb_reset_restores_scope_and_recording_union_once(self):
        self.w.scope_tab.start_btn.setChecked(True)
        self.ack()
        path = os.path.join(self.temp.name, 'record.csv')
        self.assertTrue(self.w.recording.start(path, {0: (2, 20)}))
        self.ack()
        self.assertEqual(self.configs(), [(0, 73, 5), (0, 75, 5)])
        self.stats(4)
        self.stats(5)
        self.assertEqual(self.configs(), [(0, 73, 5), (0, 75, 5), (0, 75, 5)])
        self.ack()
        self.stats(5)
        self.assertEqual(len(self.configs()), 3)
        self.assertEqual(self.w.subscriptions.desired(0), (75, 5))
        self.assertEqual(self.w.recording.snapshot()['state'], 'recording')
        self.assertTrue(all(cmd == protocol.CMD_TELEM_CONFIG for cmd, _, _ in self.sent))

    def test_reset_serializes_after_pending_config_and_honors_cancellation(self):
        self.stats(2)
        self.w.scope_tab.start_btn.setChecked(True)
        self.stats(3)
        self.assertEqual(self.configs(), [(0, 73, 5)])
        self.w.scope_tab.start_btn.setChecked(False)
        self.ack()
        self.assertEqual(self.configs(), [(0, 73, 5), (0, 0, 1)])
        self.ack()
        self.assertIsNone(self.w.scope_tab._pending_config)

    def test_reset_during_start_requires_new_config_ack_before_confirmation(self):
        self.stats(2)
        self.w.scope_tab.start_btn.setChecked(True)
        self.stats(3)
        self.ack()
        self.assertEqual(self.configs(), [(0, 73, 5), (0, 73, 5)])
        self.assertIsNone(self.w.scope_tab._active_config)
        self.assertEqual(self.w.scope_tab._pending_config, (0, 73, 5))
        self.ack()
        self.assertEqual(self.w.scope_tab._active_config, (0, 73, 5))

    def test_confirmed_reset_reapplies_after_old_config_times_out(self):
        self.stats(2)
        self.w.scope_tab.start_btn.setChecked(True)
        self.stats(3)
        seq = next(iter(self.w.commands.pending))
        self.w.commands._finish(seq, 'timeout', 'pre-reset reply was discarded')
        self.assertEqual(self.configs(), [(0, 73, 5), (0, 73, 5)])
        self.ack()
        self.assertEqual(self.w.scope_tab._active_config, (0, 73, 5))

    def test_reset_with_no_remaining_owner_does_not_resurrect_stream(self):
        self.w.scope_tab.start_btn.setChecked(True)
        self.ack()
        self.w.scope_tab.start_btn.setChecked(False)
        self.ack()
        self.stats(2)
        self.stats(3)
        self.assertEqual(self.configs(), [(0, 73, 5), (0, 0, 1)])

    def test_old_boot_or_generation_stats_never_replay_subscriptions(self):
        self.w.scope_tab.start_btn.setChecked(True)
        self.ack()
        self.stats(5)
        self.stats(6, boot=122)
        self.stats(6, generation=6)
        self.assertEqual(self.configs(), [(0, 73, 5)])
        self.assertEqual(self.w._device_transport_stats['usb_reset_count'], 5)

    def test_usb_reset_counter_wrap_is_forward_progress(self):
        self.w.scope_tab.start_btn.setChecked(True)
        self.ack()
        self.stats(0xffffffff)
        self.stats(0)
        self.assertEqual(self.configs(), [(0, 73, 5), (0, 73, 5)])

    def test_wire_timeout_still_does_not_retry_without_reset_evidence(self):
        self.w.scope_tab.start_btn.setChecked(True)
        seq = next(iter(self.w.commands.pending))
        self.w.commands._finish(seq, 'timeout', 'offline ambiguous wire timeout')
        until(lambda: False, .12)
        self.assertEqual(self.configs(), [(0, 73, 5)])


if __name__ == '__main__':
    unittest.main()
