"""Integrated GUI/worker/capture tests using memory endpoints only."""
import csv
import json
import os
import tempfile
import time
import unittest
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5.QtWidgets import QApplication
import protocol as p
from test_loopback import make_pair, FirmwareEmulator
from serial_link import SerialLink
from main import MainWindow

APP = QApplication.instance() or QApplication([])


def until(predicate, timeout=3):
    deadline = time.perf_counter() + timeout
    while time.perf_counter() < deadline:
        APP.processEvents()
        if predicate():
            return True
        time.sleep(.001)
    return False


class PipelineTests(unittest.TestCase):
    def setUp(self):
        self.host, self.device = make_pair()
        self.emulator = FirmwareEmulator(self.device)
        self.emulator.start()
        self.link = SerialLink(factory=lambda _: self.host, buffered_telemetry=True)
        self.window = MainWindow(link=self.link, refresh_ports=False)
        self.window.port_combo.addItem('Memory only', 'MEMORY')
        self.window.toggle_connect()
        self.assertTrue(until(lambda: self.window._ready))
        self.assertEqual(self.window.tabs.count(), 10)
        self.assertIn('电机视图',[self.window.tabs.tabText(i) for i in range(self.window.tabs.count())])
        self.assertTrue(until(lambda: len(self.window._states) == 2))

    def tearDown(self):
        self.window.close()
        self.assertTrue(until(lambda: not self.link.isRunning() and
                              not self.window.capture_tab.recorder.snapshot()['alive']))
        self.emulator.running = False
        self.emulator.join(1)
        self.window.deleteLater()
        APP.processEvents()

    def test_bulk_parameters_and_per_axis_command_result(self):
        self.window.param_tab._read_all()
        self.assertTrue(until(lambda: not self.window.param_transactions.busy))
        self.assertGreaterEqual(self.window.commands.stats['reply'], 48)
        untouched = self.window.control_tab.panels[1].result_label.text()
        self.window._send_target(0, p.TARGET_CURRENT, .2)
        self.assertTrue(until(lambda: self.window.commands.stats['ack'] >= 1))
        self.assertIn('ACK', self.window.control_tab.panels[0].result_label.text())
        self.assertEqual(self.window.control_tab.panels[1].result_label.text(), untouched)

    def test_capture_continues_while_gui_not_pumping(self):
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, 'capture.csv')
            recorder = self.window.capture_tab.recorder
            self.assertTrue(self.window.recording.start(path,self.window.scope_tab.recording_config()))
            self.window.scope_tab.start_btn.setChecked(True)
            self.assertTrue(until(lambda: recorder.snapshot()['written'] >= 10))
            before = recorder.snapshot()['accepted']
            time.sleep(.15)  # deliberately do not deliver Qt telemetry/view events
            self.assertGreater(recorder.snapshot()['accepted'], before)
            self.assertTrue(until(lambda: self.window.scope_tab._count[0] >= 10))
            self.assertTrue(self.window.recording.stop(2))
            with open(path, newline='', encoding='utf-8') as stream:
                rows = list(csv.DictReader(stream))
            self.assertGreater(len(rows), 10)
            self.assertIn('rx_monotonic', rows[0])
            self.assertIn('sample_seq', rows[0])
            self.window._update_health()
            report = os.path.join(folder, 'diag.json')
            self.window.comm_tab.export_report(report)
            with open(report, encoding='utf-8') as stream:
                decoded = json.load(stream)
            self.assertTrue(decoded['protocol_ready'])
            self.assertIn('rtt_p95_ms', decoded['commands'])
            self.assertTrue(decoded['command_history'])

    def test_axis_switch_stops_previous_stream_before_new_stream(self):
        self.window.scope_tab.start_btn.setChecked(True)
        self.assertTrue(until(lambda: self.window.scope_tab._active_config is not None))
        start = len(self.emulator.received)
        self.window.scope_tab.motor_combo.setCurrentIndex(1)
        self.assertTrue(until(lambda: self.window.scope_tab._active_config is not None and
                              self.window.scope_tab._active_config[0] == 1))
        configs = [payload for cmd, payload in self.emulator.received[start:] if cmd == p.CMD_TELEM_CONFIG]
        self.assertGreaterEqual(len(configs), 2)
        self.assertEqual(configs[0][0], 0)
        self.assertEqual(int.from_bytes(configs[0][1:5], 'little'), 0)
        self.assertEqual(configs[1][0], 1)
        self.assertNotEqual(int.from_bytes(configs[1][1:5], 'little'), 0)

    def test_stop_all_reaches_both_axes_with_normal_sequences_exhausted(self):
        self.window.poll_timer.stop()
        self.window.commands.recent.update({seq: time.perf_counter() + 30 for seq in range(254)})
        start = len(self.emulator.received)
        self.window._stop_all()
        def stopped():
            axes = {payload[0] for cmd, payload in self.emulator.received[start:]
                    if cmd == p.CMD_MOTOR_ACTION and payload[1] == p.ACTION_STOP}
            return axes == {0, 1}
        self.assertTrue(until(stopped))

    def test_old_generation_reply_ignored_and_status_stale_visible(self):
        self.assertTrue(self.window._ready)
        old = self.window.commands.stats['reply']
        self.window.commands.on_frame(self.link.generation - 1, 1, p.RSP_INFO,
                                      bytes([1, 1, 1, 3, 0]), time.perf_counter())
        self.assertEqual(self.window.commands.stats['reply'], old)
        panel = self.window.control_tab.panels[0]
        panel._last_status['_received_at'] = time.perf_counter() - 10
        self.window.control_tab.mark_stale(time.perf_counter())
        self.assertEqual(panel.state_label.text(), '状态过期')


if __name__ == '__main__':
    unittest.main()
