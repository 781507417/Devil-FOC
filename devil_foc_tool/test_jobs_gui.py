"""Real Qt widgets and memory transport; never opens a serial device."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import unittest
import tempfile
import json
from PyQt5.QtWidgets import QApplication
import protocol as p
from test_loopback import make_pair, FirmwareEmulator
from test_gui_pipeline import until
from serial_link import SerialLink
from main import MainWindow

APP = QApplication.instance() or QApplication([])


class JobsGuiTests(unittest.TestCase):
    def setUp(self):
        host, device = make_pair()
        self.emulator = FirmwareEmulator(device)
        self.emulator.start()
        self.link = SerialLink(factory=lambda _: host, buffered_telemetry=True)
        self.window = MainWindow(link=self.link, refresh_ports=False)
        self.window.port_combo.addItem('Memory only', 'MEMORY')
        self.window.toggle_connect()
        self.assertTrue(until(lambda: self.window._ready))
        self.assertTrue(until(lambda: not self.window.commands.pending))

    def tearDown(self):
        self.window.close()
        until(lambda: not self.link.isRunning())
        self.emulator.running = False
        self.emulator.join(1)
        self.window.deleteLater()
        APP.processEvents()

    def prepare(self):
        self.assertTrue(hasattr(self.window, 'jobs'), 'independent jobs page missing')
        client = self.window.jobs
        client.online = True
        client.accept_caps(dict(boot=7, contract=1, feature_bits=31, tune_mask=1, config_mask=1, max_candidates=13, presets=1, schema=1, init_reason=0, reserved=0))
        client.config = dict(boot=7, schema=1, flags=1, boot_load_result=2, ram_revision=2, saved_revision=0, generation=0, last_save_result=2, busy=0, reserved=0)
        client._emit()
        return client

    def test_capabilities_disable_new_operations_on_legacy(self):
        self.assertTrue(hasattr(self.window, 'jobs_tab'), 'independent jobs page missing')
        self.assertFalse(self.window.jobs_tab.start_btn.isEnabled())
        self.assertFalse(self.window.jobs_tab.save_btn.isEnabled())

    def test_active_job_blocks_all_write_paths_but_stop_reads_and_scope_work(self):
        client = self.prepare()
        self.assertTrue(client.start_tune(request_id=9))
        queued = lambda: len([e for e in self.window.commands.history if e['phase'] == 'queued'])
        before = queued()
        self.window._send_action(0, p.ACTION_CALIBRATE)
        self.window._send_target(0, p.TARGET_POSITION, .2)
        self.window._send_parameter(p.CMD_PARAM_SET, p.payload_param_set(0, 0x0101, .1))
        self.window._send_text('m0 start')
        self.assertEqual(queued(), before)
        self.assertFalse(self.window.control_tab.panels[0].btn_start.isEnabled())
        self.assertFalse(self.window.param_tab.btn_write.isEnabled())
        self.assertFalse(self.window.console_tab.btn_send.isEnabled())
        self.assertTrue(self.window.control_tab.panels[0].btn_stop.isEnabled())
        self.window._send_action(0, p.ACTION_STOP)
        self.window._send_parameter(p.CMD_PARAM_GET, p.payload_param_get(0, 0x0101))
        self.assertEqual(queued(), before + 2)
        self.assertTrue(self.window.scope_tab.isEnabled())

    def test_partial_result_export_and_unknown_disconnect(self):
        client = self.prepare()
        client.start_tune(request_id=9)
        status = dict(boot=7, request_id=9, kind=1, motor=0, state=4, stage=8, reason=17, candidate_index=12, candidate_total=13, progress=100, elapsed_ms=20000, ram_revision=3, result_flags=9)
        client.session.accept(status)
        client._emit()
        self.assertIn('Flash', self.window.jobs_tab.progress_label.text())
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, 'result.json')
            self.window.jobs_tab.export_report(path)
            with open(path, encoding='utf-8') as stream:
                self.assertEqual(json.load(stream)['status']['result_flags'], 9)
        client.session.outcome = 'running'
        client.disconnected()
        self.assertIn('结果未知', self.window.jobs_tab.progress_label.text())

    def test_config_axis_mask_allows_m1_algorithms_but_not_m1_tune(self):
        client = self.prepare()
        client.caps['config_mask'] = 3
        client._emit()
        combo = self.window.jobs_tab.motor_combo
        self.assertEqual(combo.count(), 2)
        combo.setCurrentIndex(combo.findData(1))
        self.assertFalse(self.window.jobs_tab.start_btn.isEnabled())
        self.assertTrue(self.window.jobs_tab.apply_btn.isEnabled())

    def test_load_refresh_reads_supported_parameters_on_both_axes(self):
        seen = set()
        self.window.param_transactions.value_received.connect(lambda motor, pid, _value: seen.add((motor, pid)))
        self.window._refresh_job_parameters()
        self.assertTrue(until(lambda: not self.window.param_transactions.busy, timeout=5))
        self.assertEqual(seen, {(motor, pid) for motor in range(2) for pid in p.PARAMS
                                if pid != p.MOTOR_PARAM_CURRENT_IMPEDANCE_KI})


if __name__ == '__main__':
    unittest.main()
