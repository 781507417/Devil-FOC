"""Pure model, CSV and offscreen UI regressions; no transport imports or ports."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import math
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

from motor_view_model import MotorViewModel, VIEW_MASK
from motor_replay import load_replay, ReplayCancelled


class ModelTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.model = MotorViewModel(2, clock=lambda: self.now)
        self.model.set_connected(True)

    def sample(self, **extra):
        data = dict(motor=0, mask=VIEW_MASK, rx_monotonic=self.now,
                    generation=1, mode=3, state=3, faults=0,
                    angle_mech=6.2, speed=-3., iq_a=.5, vbus=24.,
                    torque=.06, iq_target=.6, pos_target=.1, pos_error=.1831853)
        data.update(extra)
        self.model.ingest_telemetry(data)

    def test_shortest_arc_and_direction_come_from_measured_speed(self):
        self.sample()
        value = self.model.snapshot(0)
        self.assertAlmostEqual(value['position_error'], .183185307, places=6)
        self.assertEqual(value['direction'], -1)
        self.assertAlmostEqual(value['rpm'], -3 * 60 / (2 * math.pi))
        self.assertIsNone(value['estimate_torque'])
        self.model.set_parameter(0, 0x0108, .12)
        self.assertAlmostEqual(self.model.snapshot(0)['estimate_torque'], .06)

    def test_missing_channel_does_not_refresh_its_age_and_nan_invalidates(self):
        self.sample()
        self.now += 1.
        self.sample(mask=1, iq_a=.7)
        self.now += .6
        value = self.model.snapshot(0)
        self.assertIsNone(value['angle_mech'])
        self.assertEqual(value['iq_a'], .7)
        self.sample(mask=1 << 4, angle_mech=float('nan'))
        self.assertIsNone(self.model.snapshot(0)['angle_mech'])

    def test_stop_fault_and_leaving_position_remove_target(self):
        self.sample()
        for changes in (dict(state=0), dict(state=4, faults=1), dict(mode=2)):
            self.sample(**changes)
            self.assertFalse(self.model.snapshot(0)['target_valid'])
            self.assertIsNone(self.model.snapshot(0)['position_error'])

    def test_sensorless_relative_angle_hides_position_target(self):
        self.sample()
        self.model.ingest_feedback(dict(motor=0, source=2, boot=7))
        self.sample(angle_mech=8.2)
        value = self.model.snapshot(0)
        self.assertEqual(value['source'], 2)
        self.assertEqual(value['angle_mech'], 8.2)
        self.assertFalse(value['target_valid'])
        self.now += 2.
        self.assertIsNone(self.model.snapshot(0)['source'])

    def test_impedance_pending_target_and_cleared_receipt_are_distinct(self):
        self.model.ingest_impedance(dict(motor=0, boot=7, mode=4, state=0,
            flags=13, position_rad=.4, torque_command_nm=0., q_target_a=0.))
        value = self.model.snapshot(0)
        self.assertTrue(value['target_valid'])
        self.assertEqual(value['target'], .4)
        self.assertIsNone(value['command_torque'])
        self.model.ingest_impedance(dict(motor=0, boot=7, mode=4, state=0, flags=12))
        self.assertFalse(self.model.snapshot(0)['target_valid'])

    def test_current_haptics_keeps_mode_and_target_without_nm_command(self):
        self.model.ingest_current_impedance(dict(motor=0,boot=7,mode=5,state=0,
            flags=13,position_rad=.7,current_command_a=0.,q_target_a=0.))
        value=self.model.snapshot(0)
        self.assertEqual(value['mode'],5)
        self.assertEqual(value['target'],.7)
        self.assertIsNone(value['command_torque'])
        self.assertIsNone(value['estimate_torque'])
        self.sample(mode=5)
        self.assertEqual(self.model.snapshot(0)['mode'],5)

    def test_disconnect_generation_and_source_change_clear_old_values(self):
        self.sample()
        self.model.set_connected(False)
        self.assertIsNone(self.model.snapshot(0)['angle_mech'])
        self.model.set_connected(True)
        self.sample(generation=2, mask=1, iq_a=.8)
        self.assertIsNone(self.model.snapshot(0)['angle_mech'])
        self.sample(generation=1, mask=1 << 4, angle_mech=1.)
        self.assertIsNone(self.model.snapshot(0)['angle_mech'])
        self.model.ingest_feedback(dict(motor=0, source=0, boot=7))
        self.sample(generation=2)
        self.model.ingest_feedback(dict(motor=0, source=2, boot=7))
        self.assertIsNone(self.model.snapshot(0)['angle_mech'])

    def test_axes_and_out_of_order_updates_are_isolated(self):
        self.sample()
        self.sample(motor=1, angle_mech=2.)
        self.sample(rx_monotonic=9., angle_mech=1.)
        self.assertEqual(self.model.snapshot(0)['angle_mech'], 6.2)
        self.assertEqual(self.model.snapshot(1)['angle_mech'], 2.)

    def test_stopped_impedance_cannot_revive_old_valid_receipt(self):
        self.sample(mode=4)
        self.model.ingest_impedance(dict(motor=0, boot=7, mode=4, state=3,
            flags=15, position_rad=.4, torque_command_nm=.1))
        self.now += .1
        self.sample(mode=4, state=0, mask=1, iq_a=0.)
        self.assertFalse(self.model.snapshot(0)['target_valid'])

    def test_reenter_position_needs_new_position_value(self):
        self.sample(mode=3)
        self.now += .1; self.sample(mode=2, mask=1)
        self.now += .1; self.sample(mode=3, mask=1)
        self.assertFalse(self.model.snapshot(0)['target_valid'])

    def test_queued_sample_before_source_change_cannot_restore_old_reference(self):
        self.model.ingest_feedback(dict(motor=0, source=0, boot=7))
        self.sample()
        self.now += .2
        self.model.ingest_feedback(dict(motor=0, source=2, boot=7))
        self.sample(rx_monotonic=10.1, angle_mech=4.)
        self.assertIsNone(self.model.snapshot(0)['angle_mech'])

    def test_newer_running_telemetry_target_supersedes_impedance_receipt(self):
        self.model.ingest_impedance(dict(motor=0, mode=4, state=3,
            flags=15, position_rad=.4, torque_command_nm=.1))
        self.now += .1
        self.sample(mode=4, pos_target=.8)
        self.assertEqual(self.model.snapshot(0)['target'], .8)
        self.now += .1
        self.model.ingest_impedance(dict(motor=0, mode=4, state=3,
            flags=15, position_rad=.9, torque_command_nm=.2))
        self.assertEqual(self.model.snapshot(0)['target'], .9)

    def test_invalid_status_blocks_queued_older_samples(self):
        self.sample()
        self.now += .2
        self.model.ingest_status(dict(motor=0, _valid=False))
        self.sample(rx_monotonic=10.1)
        self.assertIsNone(self.model.snapshot(0)['angle_mech'])

    def test_overflowing_derived_torque_is_unknown(self):
        self.model.set_parameter(0, 0x0108, 1e308)
        self.sample(iq_a=1e308)
        self.assertIsNone(self.model.snapshot(0)['estimate_torque'])
        self.sample(speed=1e307)
        self.assertTrue(math.isfinite(self.model.snapshot(0)['rpm']))


class ReplayTests(unittest.TestCase):
    def csv(self, content, **options):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'capture.csv'
            path.write_text(content, encoding='utf-8')
            return load_replay(path, **options)

    def test_legacy_missing_state_is_unknown_and_seek_is_deterministic(self):
        data = self.csv('time_s,motor,mask,angle_mech,speed\n0,0,24,1,2\n1,0,24,2,3\n')
        row = data.sample_at(.5, 0)
        self.assertEqual(row['angle_mech'], 1.)
        self.assertNotIn('state', row)
        self.assertNotIn('mode', row)
        self.assertEqual(data.sample_at(1., 0)['angle_mech'], 2.)
        self.assertEqual(data.sample_at(.5, 0), row)
        self.assertIsNone(data.sample_at(.5, 1))

    def test_metadata_and_time_reset_create_separate_segments(self):
        data = self.csv('time_s,motor,mask,angle_mech,generation,mode,state,faults\n'
                        '5,0,16,1,1,3,3,0\n6,0,16,2,1,3,3,0\n'
                        '0,0,16,3,2,4,0,0\n')
        self.assertEqual(data.segments, 2)
        self.assertGreater(data.duration, 1.)
        row = data.sample_at(data.duration, 0)
        self.assertEqual(row['segment'], 1)
        self.assertEqual(row['angle_mech'], 3.)
        self.assertEqual(row['mode'], 4)

    def test_nonfinite_missing_and_extra_columns_do_not_become_zero(self):
        data = self.csv('time_s,motor,mask,angle_mech,speed,unrelated\n0,0,24,nan,,x\n')
        row = data.sample_at(0, 0)
        self.assertTrue(math.isnan(row['angle_mech']))
        self.assertNotIn('speed', row)
        self.assertNotIn('unrelated', row)

    def test_bad_header_truncated_bad_number_and_nonfinite_time_rejected(self):
        for value in ('motor,angle_mech\n0,1\n', 'time_s,motor,angle_mech\n0,0\n',
                      'time_s,motor,angle_mech\n0,0,no\n', 'time_s,motor\nnan,0\n'):
            with self.subTest(value=value), self.assertRaises(ValueError): self.csv(value)

    def test_empty_row_limit_memory_limit_and_cancellation(self):
        with self.assertRaises(ValueError): self.csv('time_s,motor\n')
        contents = 'time_s,motor,angle_mech\n0,0,1\n1,0,2\n'
        with self.assertRaises(ValueError): self.csv(contents, max_rows=1)
        with self.assertRaises(ValueError): self.csv(contents, max_bytes=1)
        cancel = threading.Event(); cancel.set()
        with self.assertRaises(ReplayCancelled): self.csv(contents, cancel=cancel)

    def test_axis_without_data_in_new_session_does_not_show_previous_session(self):
        data = self.csv('time_s,motor,angle_mech,generation\n'
                        '0,1,1,1\n0.1,0,2,2\n')
        self.assertIsNone(data.sample_at(data.duration, 1))


class ViewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PyQt5.QtWidgets import QApplication
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        from motor_view_tab import MotorViewTab
        self.tab = MotorViewTab(2)
        self.sent = []
        self.tab.telem_config_requested.connect(lambda *args: self.sent.append(args))
        self.tab.set_connected(True)

    def tearDown(self):
        self.tab.shutdown(); self.tab.close(); self.app.processEvents()

    def test_only_explicit_view_subscription_emits_and_axis_stop_cancels_old(self):
        self.tab.on_parameter(0, 0x0108, .1)
        self.tab.on_status(dict(motor=0, state=3, mode=2, faults=0, angle_mech=1.))
        self.assertEqual(self.sent, [])
        self.tab.live_button.click()
        self.assertEqual(self.sent[-1], (0, VIEW_MASK, 20))
        self.tab.motor_combo.setCurrentIndex(1)
        self.assertEqual(self.sent[-2:], [(0, 0, 20), (1, VIEW_MASK, 20)])
        self.tab.live_button.click()
        self.assertEqual(self.sent[-1], (1, 0, 20))

    def test_replay_actions_emit_no_commands_and_do_not_reuse_live_context(self):
        data = ReplayTests().csv('time_s,motor,mask,angle_mech,speed\n0,0,24,1,2\n1,0,24,2,3\n')
        self.tab.on_parameter(0, 0x0108, .2)
        self.tab.set_replay_data(data, 'fixture.csv')
        self.tab.play_button.click()
        self.tab.seek_slider.setValue(1000)
        self.tab.motor_combo.setCurrentIndex(1)
        self.tab.rate_combo.setCurrentIndex(2)
        self.assertEqual(self.sent, [])
        self.assertEqual(self.tab.source_combo.currentData(), 'replay')
        self.assertIsNone(self.tab.current_snapshot()['state'])

    def test_hidden_view_does_not_schedule_rotor_updates(self):
        self.tab.set_render_active(False)
        self.assertFalse(self.tab.render_timer.isActive())
        self.tab.on_telemetry_batch([dict(motor=0, mask=16, angle_mech=1.)])
        self.assertEqual(self.tab.live_model.snapshot(0)['angle_mech'], 1.)
        self.tab.set_render_active(True)
        self.assertTrue(self.tab.render_timer.isActive())

    def test_fault_badge_is_not_a_healthy_green_live_badge(self):
        self.tab.on_status(dict(motor=0, state=4, mode=2, faults=8, angle_mech=1.))
        self.tab._refresh()
        self.assertIn('故障', self.tab.source_badge.text())

    def test_playback_stops_at_end_and_can_restart_without_writes(self):
        data = ReplayTests().csv('time_s,motor,angle_mech\n0,0,1\n1,0,2\n')
        self.tab.set_replay_data(data)
        with patch('motor_view_tab.time.perf_counter', return_value=100.):
            self.tab.play_button.click()
        with patch('motor_view_tab.time.perf_counter', return_value=102.):
            self.tab._tick()
            self.assertFalse(self.tab._playing)
            self.assertEqual(self.tab._replay_when, 1.)
            self.assertEqual(self.tab.current_snapshot()['angle_mech'], 2.)
            self.tab.play_button.click()
            self.assertTrue(self.tab._playing)
            self.assertEqual(self.tab._replay_when, 0.)
        self.assertEqual(self.sent, [])

    def test_background_import_delivers_data_and_cleans_up_worker(self):
        from PyQt5.QtTest import QTest
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'sample.csv'
            path.write_text('time_s,motor,angle_mech\n0,0,1\n', encoding='utf-8')
            self.assertTrue(self.tab.load_csv(path))
            for _ in range(100):
                QTest.qWait(10)
                if self.tab._loader is None:
                    break
            self.assertIsNone(self.tab._loader)
            self.assertEqual(self.tab.current_snapshot()['angle_mech'], 1.)
            self.assertEqual(self.sent, [])

    def test_shutdown_cancels_active_background_import(self):
        started = threading.Event()
        def blocked_import(path, cancel):
            started.set()
            cancel.wait(2.)
            raise ReplayCancelled()
        with patch('motor_view_tab.load_replay', side_effect=blocked_import):
            self.tab.load_csv('synthetic.csv')
            self.assertTrue(started.wait(1.))
            self.assertTrue(self.tab.shutdown())
            self.assertTrue(self.tab._loader.cancel.is_set())
            self.assertFalse(self.tab._loader.isRunning())
            self.app.processEvents()
        self.assertIsNone(self.tab._replay)
        self.assertEqual(self.sent, [])

    def test_background_csv_parser_error_is_reported_without_escaping_worker(self):
        import csv
        from motor_view_tab import ReplayLoader
        worker = ReplayLoader('synthetic.csv')
        messages = []
        worker.failed.connect(messages.append)
        with patch('motor_view_tab.load_replay', side_effect=csv.Error('field too large')):
            worker.run()
        self.assertEqual(messages, ['field too large'])

    def test_extreme_finite_csv_values_have_safe_derived_values_and_render(self):
        data = ReplayTests().csv('time_s,motor,angle_mech,pos_target,speed,iq_a,mode,state,faults\n'
                                '0,0,-1e308,1e308,1e308,1e308,3,3,0\n')
        self.tab.set_replay_data(data)
        value = self.tab.current_snapshot()
        # Check before invoking Qt's paint callback, where uncaught exceptions
        # can terminate the process instead of failing this test normally.
        self.assertTrue(math.isfinite(value['position_error']))
        self.assertLessEqual(abs(value['position_error']), math.pi)
        self.assertIsNone(value['rpm'])
        self.assertIsNone(value['angle_degrees'])
        self.tab._refresh()
        self.assertNotIn('inf', self.tab.values['speed'].text())
        self.assertNotIn('inf', self.tab.values['angle'].text())
        self.assertFalse(self.tab.rotor.grab().isNull())

    def test_axis_change_is_pending_until_matching_subscription_result(self):
        self.tab.live_button.click()
        self.tab.telem_config_result(0, VIEW_MASK, 20, True)
        self.assertIn('遥测已确认', self.tab.notice.text())

        notices = []
        self.tab.telem_config_requested.connect(lambda *args: notices.append(self.tab.notice.text()))
        self.tab.motor_combo.setCurrentIndex(1)
        self.assertTrue(all('M1' in item and '等待确认' in item for item in notices))
        self.tab.telem_config_result(0, 0, 20, True)
        self.assertIn('等待确认', self.tab.notice.text())
        self.tab.telem_config_result(1, 0, 20, True)
        self.assertIn('等待确认', self.tab.notice.text())
        self.tab.telem_config_result(1, VIEW_MASK, 20, True)
        self.assertIn('M1', self.tab.notice.text())
        self.assertIn('遥测已确认', self.tab.notice.text())

    def test_painter_rejects_nonfinite_snapshot_and_bounds_arc_integer(self):
        for error in (float('nan'), float('inf'), 1e308):
            self.tab.rotor.set_snapshot(dict(angle_mech=1., target=float('inf'),
                position_error=error, estimate_torque=float('inf')))
            self.assertFalse(self.tab.rotor.grab().isNull())


if __name__ == '__main__': unittest.main()
