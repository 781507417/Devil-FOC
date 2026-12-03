"""Offline scope workflow regressions; synthetic data, no discovery or devices."""
import csv
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import numpy as np
from PyQt5.QtWidgets import QApplication
from PyQt5.QtCore import QPointF
from scope_tab import ScopeTab

APP = QApplication.instance() or QApplication([])


class ScopeWorkflowTests(unittest.TestCase):
    def setUp(self):
        self.tab = ScopeTab(2)
        for timer in (self.tab._redraw_timer, self.tab._analysis_timer, self.tab._fps_timer):
            timer.stop()
        self.sent = []
        self.tab.telem_config_requested.connect(lambda *args: self.sent.append(args))

    def tearDown(self):
        self.tab.close()
        self.tab.deleteLater()
        APP.processEvents()

    def feed(self):
        self.tab.on_telemetry_batch([
            dict(motor=0, mask=1, rx_monotonic=100 + t, iq_a=v)
            for t, v in [(0, 0), (.1, 1), (.1, np.nan), (.4, 4), (2, 20), (2.1, 21)]])
        self.tab._redraw()

    def test_acquisition_draft_waits_for_apply_and_start_uses_draft(self):
        self.tab.start_btn.setChecked(True)
        self.tab.telem_config_result(*self.sent[-1], True)
        self.tab._apply_preset('电流环')
        self.tab.divider_spin.setValue(10)
        self.assertEqual(len(self.sent), 1, 'editing a draft must not reconfigure telemetry')
        self.tab.apply_btn.click()
        self.assertEqual(self.sent[-1], (0, 7, 10))
        self.tab.telem_config_result(*self.sent[-1], True)
        self.tab.start_btn.setChecked(False)
        self.tab.telem_config_result(*self.sent[-1], True)
        self.tab._apply_preset('三相电流')
        self.assertEqual(self.tab.recording_config(), {0: (1792, 10)})
        self.tab.start_btn.setChecked(True)
        self.assertEqual(self.sent[-1], (0, 1792, 10))

    def test_visibility_helpers_never_request_subscription_or_change_draft(self):
        self.assertTrue(hasattr(self.tab, 'visibility_boxes'), 'display controls must be independent')
        self.tab.start_btn.setChecked(True)
        self.tab.telem_config_result(*self.sent[-1], True)
        self.sent.clear()
        self.feed()
        original = self.tab.current_mask()
        self.tab.visibility_boxes['iq_a'].setChecked(False)
        self.assertFalse(self.tab._curves['iq_a'].isVisible())
        self.tab.show_only_channel('speed')
        self.assertEqual(set(self.tab._display_data[1]), {'speed'})
        self.assertTrue(np.isnan(self.tab._display_data[1]['speed']).all())
        self.tab.set_visible_channels([])
        self.tab.set_visible_channels(self.tab.visibility_boxes)
        self.assertEqual(self.tab.current_mask(), original)
        self.assertEqual(self.sent, [])

    def test_axis_navigation_does_not_apply_uncommitted_draft(self):
        self.tab._apply_preset('电流环')
        self.tab.start_btn.setChecked(True)
        self.tab.telem_config_result(*self.sent[-1], True)
        self.tab._apply_preset('三相电流')
        self.tab.divider_spin.setValue(20)
        self.tab.motor_combo.setCurrentIndex(1)
        self.assertEqual(self.sent[-1], (0, 0, 1))
        self.tab.telem_config_result(*self.sent[-1], True)
        self.assertEqual(self.sent[-1], (1, 7, 5))
        self.assertEqual(self.tab.recording_config(), {1: (1792, 20)})

    def test_seconds_window_uses_raw_timestamp_gaps_and_duplicate_times(self):
        self.assertTrue(hasattr(self.tab, 'window_mode_combo'), 'seconds window is missing')
        self.feed()
        self.tab.seconds_spin.setValue(2)
        self.tab.window_mode_combo.setCurrentIndex(1)
        np.testing.assert_allclose(self.tab._display_data[0], [.1, .1, .4, 2, 2.1])
        self.tab.seconds_spin.setValue(.2)
        np.testing.assert_allclose(self.tab._display_data[0], [2, 2.1])
        self.tab.divider_spin.setValue(100)
        np.testing.assert_allclose(self.tab._display_data[0], [2, 2.1])

    def test_snapshot_scopes_preserve_raw_nan_motor_and_frozen_copy(self):
        self.assertTrue(hasattr(self.tab, 'export_snapshot'), 'raw snapshot API is missing')
        self.feed()
        self.tab.selection_check.setChecked(True)
        self.tab._regions[0].setRegion((0, self.tab._display_data[0][3]))
        self.tab.plot.setXRange(.05, 2, padding=0)
        snap = self.tab.export_snapshot('selection')
        np.testing.assert_allclose(snap['time_s'], [.1, .1, .4])
        self.assertEqual(snap['motor'], 0)
        self.assertTrue(np.isnan(snap['values']['iq_a'][1]))
        self.assertEqual(len(self.tab.export_snapshot('window')['time_s']), 4)
        all_data = self.tab.export_snapshot('all')
        self.assertEqual(len(all_data['time_s']), 6)
        self.tab._clear()
        np.testing.assert_allclose(snap['rx_monotonic'], [100.1, 100.1, 100.4])
        self.assertEqual(all_data['values']['iq_a'][-1], 21)

    def test_cursor_reads_nearest_raw_sample_and_missing_values(self):
        self.assertTrue(hasattr(self.tab, 'cursor_snapshot'), 'raw cursor API is missing')
        self.feed()
        readout = self.tab.cursor_snapshot(.38)
        self.assertAlmostEqual(readout['time_s'], .4)
        self.assertEqual(readout['values']['iq_a'], 4)
        self.assertIsNone(readout['values']['speed'])
        self.tab.btn_pause.setChecked(True)
        self.tab.on_telemetry(dict(motor=0, mask=1, rx_monotonic=100.39, iq_a=999))
        self.assertEqual(self.tab.cursor_snapshot(.38)['values']['iq_a'], 4)

    def test_raw_cursor_and_snapshot_survive_plot_decimation(self):
        self.tab.window_spin.setValue(10000)
        self.tab.on_telemetry_batch([dict(motor=0, mask=1, rx_monotonic=100 + i * .001,
            iq_a=np.nan if i == 5432 else float(i)) for i in range(10000)])
        self.tab._redraw()
        self.assertLess(len(self.tab._curves['iq_a'].getData()[0]), 10000)
        sample = self.tab.cursor_snapshot(5.432)
        self.assertAlmostEqual(sample['time_s'], 5.432)
        self.assertIsNone(sample['values']['iq_a'])
        self.assertEqual(self.tab.cursor_snapshot(5.433)['values']['iq_a'], 5433)
        snapshot = self.tab.export_snapshot('window')
        self.assertEqual(len(snapshot['time_s']), 10000)
        self.assertTrue(np.isnan(snapshot['values']['iq_a'][5432]))

    def test_hover_cursor_uses_channel_units(self):
        self.feed()
        self.tab.resize(1200, 850)
        self.tab.show()
        APP.processEvents()
        position = self.tab.plot.getViewBox().mapViewToScene(
            QPointF(.4, 4))
        self.tab._on_cursor_move((position,))
        self.assertIn('0.400000 s', self.tab.cursor_label.text())
        self.assertIn(' A', self.tab.cursor_label.text())
        self.assertIn('—', self.tab.cursor_label.text())

    def test_window_csv_copies_before_dialog_and_includes_motor(self):
        self.assertTrue(hasattr(self.tab, 'export_snapshot'), 'raw snapshot API is missing')
        self.feed()
        self.tab.btn_pause.setChecked(True)
        self.tab.plot.setXRange(.05, .5, padding=0)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'window.csv'
            def dialog(*args):
                self.tab._clear()
                return str(path), ''
            with patch('scope_tab.QFileDialog.getSaveFileName', side_effect=dialog):
                self.tab._export_csv('window')
            with path.open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 3)
            self.assertEqual(rows[0]['motor'], '0')
            self.assertEqual(rows[1]['iq_a'], 'nan')
            self.assertAlmostEqual(float(rows[-1]['rx_monotonic']), 100.4)

    def test_duplicate_timestamp_exports_exclude_rows_before_point_window(self):
        self.tab.window_spin.setValue(200)
        self.tab.on_telemetry_batch([dict(motor=0, mask=9, rx_monotonic=100,
            iq_a=float(i), speed=float(i + 1000)) for i in range(201)])
        self.tab._redraw()
        self.tab.visibility_boxes['speed'].setChecked(False)
        self.assertEqual(self.tab._display_data[1]['iq_a'][0], 1)
        self.tab.selection_check.setChecked(True)
        self.tab._regions[0].setRegion((-.01, .01))
        for kind in ('window', 'selection'):
            snap = self.tab.export_snapshot(kind)
            self.assertEqual(len(snap['time_s']), 200)
            self.assertEqual(snap['values']['iq_a'][0], 1)
            self.assertEqual(snap['values']['speed'][0], 1001)
        self.assertEqual(len(self.tab.export_snapshot('all')['time_s']), 201)

    def test_visibility_preserves_frozen_zoom_and_manual_y_for_surviving_units(self):
        self.tab.on_telemetry_batch([dict(motor=0, mask=1, rx_monotonic=100 + i * .01,
            iq_a=float(i)) for i in range(200)])
        self.tab._redraw()
        self.tab.btn_pause.setChecked(True)
        self.tab.plot.setXRange(.5, .7, padding=0)
        self.tab.auto_y.setChecked(False)
        self.tab.plot.setYRange(45, 75, padding=0)
        expected = self.tab.export_snapshot('window')['values']['iq_a']
        for key, visible in [('id_a', True), ('vbus', False), ('vbus', True)]:
            with self.subTest(channel=key, visible=visible):
                self.tab.visibility_boxes[key].setChecked(visible)
                np.testing.assert_allclose(self.tab.plot.viewRange()[0], [.5, .7])
                np.testing.assert_allclose(self.tab.plot.viewRange()[1], [45, 75])
                self.assertFalse(self.tab.auto_y.isChecked())
                np.testing.assert_array_equal(self.tab.export_snapshot('window')['values']['iq_a'], expected)


if __name__ == '__main__':
    unittest.main()
