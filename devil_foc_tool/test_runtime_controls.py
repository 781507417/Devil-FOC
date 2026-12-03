"""Offline runtime target and autotune visibility regressions; no serial ports."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
os.environ.setdefault('QT_QPA_FONTDIR', 'C:/Windows/Fonts')
import time
import struct
import unittest
from unittest.mock import patch
from PyQt5.QtWidgets import QApplication
import protocol as p
from control_tab import MotorPanel
from main import MainWindow
from command_tracker import CommandTracker
from job_client import JobClient
from job_state import JobSession
from jobs_tab import JobsTab

APP = QApplication.instance() or QApplication([])

def state(**kwargs):
    result = dict.fromkeys(p.STATUS_FLOAT_KEYS, 0.0)
    result.update(motor=0, state=3, mode=2, faults=0, calibrated=True,
        aligned=True, last_command_ok=True, command_count=4, saturation_count=0,
        angle_mech=1.25, speed=4.0, torque=.15, iq_a=.3, vbus=24,
        _valid=True, _received_at=time.perf_counter())
    result.update(kwargs)
    return result

class RuntimeControlsTests(unittest.TestCase):
    def test_drafts_never_transmit_and_modes_keep_separate_values(self):
        panel = MotorPanel(0)
        sent = []
        panel.target_requested.connect(lambda *args: sent.append(args))
        panel.update_status(state())
        panel.set_operational(True)
        panel.mode_combo.setCurrentIndex(2)
        panel.value_spin.setValue(6.0)
        panel.mode_combo.setCurrentIndex(3)
        panel.btn_feedback.click()
        self.assertAlmostEqual(panel.value_spin.value(), 1.25)
        self.assertEqual(sent, [])
        panel.btn_send.click()
        self.assertEqual(sent, [(0, p.TARGET_POSITION, 1.25)])
        panel.mode_combo.setCurrentIndex(2)
        self.assertEqual(panel.value_spin.value(), 6.0)
        self.assertIn('运行中', panel.btn_send.text())
        panel.close()

    def test_torque_limit_uses_readback_kt_and_cannot_send_unconfigured(self):
        panel = MotorPanel(0)
        panel.update_status(state())
        panel.set_operational(True)
        panel.mode_combo.setCurrentIndex(1)
        self.assertFalse(panel.btn_send.isEnabled())
        panel.on_parameter(0x0105, 2.0)
        panel.on_parameter(0x0108, 0.0)
        self.assertFalse(panel.btn_send.isEnabled())
        self.assertIn('Kt', panel.target_hint.text())
        panel.on_parameter(0x0108, .12)
        self.assertTrue(panel.btn_send.isEnabled())
        self.assertAlmostEqual(panel.value_spin.maximum(), .24)
        self.assertIsNotNone(panel.target_error(p.TARGET_TORQUE, .25))
        panel.close()

    def test_runtime_packet_changes_mode_without_start_or_stop(self):
        w = MainWindow(refresh_ports=False)
        w._states[0] = state()
        w.control_tab.update_status(w._states[0])
        panel = w.control_tab.panels[0]
        panel.on_parameter(0x0105, 2.)
        panel.on_parameter(0x0108, .12)
        sent = []
        with patch.object(w, '_write_guard', return_value=True), patch.object(w.commands, 'submit', side_effect=lambda cmd, payload, **kw: sent.append((cmd, payload)) or 1):
            for mode, value in ((1, .1), (2, 6.), (3, 1.2)):
                w._send_target(0, mode, value)
        self.assertEqual(sent, [(p.CMD_SET_TARGET, p.payload_set_target(0, mode, value)) for mode, value in ((1, .1), (2, 6.), (3, 1.2))])
        w.close()

    def test_displayed_torque_boundary_handles_float32_and_conservative_rounding(self):
        panel = MotorPanel(0)
        panel.update_status(state())
        panel.set_operational(True)
        panel.on_parameter(0x0105, 2.)
        panel.on_parameter(0x0108, struct.unpack('<f', struct.pack('<f', .12))[0])
        panel.mode_combo.setCurrentIndex(1)
        panel.value_spin.setValue(panel.value_spin.maximum())
        self.assertAlmostEqual(panel.value_spin.value(), .24)
        self.assertIsNone(panel.target_error(1, panel.value_spin.value()))
        panel.on_parameter(0x0108, .1198)  # .2396 Nm cannot display as .240 safely
        self.assertLessEqual(panel.value_spin.maximum(), .2396)
        self.assertIsNone(panel.target_error(1, panel.value_spin.maximum()))
        panel.close()

    def test_stale_and_source2_config_cannot_bypass_target_guards(self):
        from sensorless_codec import FeedbackConfig
        w = MainWindow(refresh_ports=False)
        w._states[0] = state(_received_at=time.perf_counter()-2)
        w.control_tab.update_status(w._states[0])
        with patch.object(w, '_write_guard', return_value=True), patch.object(w.commands, 'submit') as submit:
            w._send_target(0, 2, 3.)
            submit.assert_not_called()
            w._states[0] = state()
            w.control_tab.update_status(w._states[0])
            w.sensorless.configs[0] = FeedbackConfig(source=2)
            w.sensorless.statuses[0] = dict(source=0, flags=0)
            w._send_target(0, 3, 1.)
            submit.assert_not_called()
        w.close()

    def test_pure_sensorless_active_cannot_switch_modes_and_stop_remains(self):
        w = MainWindow(refresh_ports=False)
        w._states[0] = state(mode=2)
        w.control_tab.update_status(w._states[0])
        w.sensorless.statuses[0] = dict(source=2, flags=64)
        with patch.object(w, '_guard', return_value=True), patch.object(w.commands, 'submit') as submit:
            w._send_target(0, 0, .1)
            submit.assert_not_called()
            w._send_target(0, 2, 7.)
            submit.assert_called_once()
        w.close()

    def test_pending_request_does_not_replace_actual_device_mode(self):
        panel = MotorPanel(0)
        panel.update_status(state(mode=2))
        panel.note_target(3, 1.2, 'queued')
        self.assertEqual(panel.labels['mode'].text(), '速度')
        self.assertIn('位置', panel.request_label.text())
        self.assertIn('等待', panel.request_label.text())
        panel.note_target(3, 1.2, 'ack')
        self.assertIn('受理', panel.request_label.text())
        self.assertEqual(panel.labels['mode'].text(), '速度')
        panel.close()

class TuningVisibilityTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.tracker = CommandTracker(lambda *args, **kw: kw['seq'], clock=lambda: self.now)
        self.tracker.timer.stop()
        self.client = JobClient(self.tracker, clock=lambda: self.now)
        self.client.timer.stop()
        self.client.online = True
        self.client.caps = dict(boot=7, contract=1, feature_bits=31, tune_mask=1, config_mask=1, init_reason=0)
        self.client.session = JobSession(7, 9)
        self.tab = JobsTab(self.client)

    def tearDown(self):
        self.tab.close()
        self.tab.deleteLater()
        APP.processEvents()

    def receive(self, state_code=1, reason=0, elapsed=4000):
        self.client.on_response(dict(response_cmd=p.RSP_JOB, response_payload=p.encode('JOB',
            (7,9,1,0,state_code,3,reason,255,13,10,elapsed,2,0))))

    def test_failed_at_ten_percent_is_terminal_not_progress_animation(self):
        self.receive(4, 27)
        self.assertIn('失败', self.tab.progress.format())
        self.assertIn('有效样本不足', self.tab.progress_label.text())
        self.assertIn('结束', self.tab.stage_hint.text())
        self.assertEqual(self.tab.progress.value(), 10)

    def test_old_job_reply_is_shown_stale_without_restarting_or_advancing(self):
        self.receive()
        self.assertIn('辨识', self.tab.stage_hint.text())
        self.now += 2.
        self.tab.update_progress_context()
        self.assertIn('未收到', self.tab.freshness_label.text())
        self.assertEqual(self.tab.progress.value(), 10)
        self.assertEqual(self.client.session.status['elapsed_ms'], 4000)
        self.assertEqual(self.client.session.outcome, 'running')
        self.assertEqual(self.tracker.pending, {})
        self.assertFalse(self.tab.start_btn.isEnabled())
        self.assertFalse(self.tab.save_btn.isEnabled())

if __name__ == '__main__':
    unittest.main()
