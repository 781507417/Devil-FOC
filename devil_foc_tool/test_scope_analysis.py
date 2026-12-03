"""Offline regression tests: statistics, frozen history and viewport semantics."""
import csv
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import numpy as np
from PyQt5.QtWidgets import QApplication
import protocol
import scope_tab
from scope_analysis import waveform_stats
from scope_view import PRESETS

APP = QApplication.instance() or QApplication([])


class StatisticsTests(unittest.TestCase):
    def test_dc_plus_ac_metrics(self):
        y = 2 + 3 * np.sin(2 * np.pi * np.arange(1000) / 1000)
        stats = waveform_stats(np.arange(1000), y)
        self.assertAlmostEqual(stats['mean'], 2)
        self.assertAlmostEqual(stats['rms'], np.sqrt(4 + 4.5))
        self.assertAlmostEqual(stats['std'], 3 / np.sqrt(2))
        self.assertAlmostEqual(stats['peak_to_peak'], 6)
        self.assertEqual(stats['count'], 1000)

    def test_inclusive_interval_and_nonfinite_coverage(self):
        stats = waveform_stats([0, 1, 2, 3, 4, np.nan], [50, 1, np.nan, 3, np.inf, 99], (4, 1))
        self.assertEqual((stats['count'], stats['total']), (2, 4))
        self.assertEqual(stats['mean'], 2)
        self.assertEqual(stats['std'], 1)
        self.assertEqual(stats['latest'], 3)

    def test_no_data_and_single_point(self):
        stats = waveform_stats([1], [np.nan])
        self.assertEqual(stats['count'], 0)
        self.assertIsNone(stats['mean'])
        single = waveform_stats([1], [-3])
        self.assertEqual(single['std'], 0)
        self.assertEqual(single['rms'], 3)
        self.assertEqual(single['peak_to_peak'], 0)

    def test_duplicate_times_are_sample_weighted(self):
        stats = waveform_stats([1, 1, 2], [1, 3, 5])
        self.assertEqual(stats['count'], 3)
        self.assertEqual(stats['mean'], 3)

    def test_invalid_shapes_and_bounds(self):
        for times, values in (([1], [1, 2]), ([[1]], [[1]])):
            with self.assertRaises(ValueError):
                waveform_stats(times, values)
        with self.assertRaises(ValueError):
            waveform_stats([1], [1], (np.nan, 1))


def sample(i):
    return dict(motor=0, mask=1, iq_a=float(i), rx_monotonic=100.0 + i * .001)


class ScopeAnalysisUiTests(unittest.TestCase):
    def setUp(self):
        self.capacity = patch.object(scope_tab, 'MAX_POINTS', 256)
        self.capacity.start()
        self.tab = scope_tab.ScopeTab(2)
        for timer in (self.tab._redraw_timer, self.tab._analysis_timer, self.tab._fps_timer):
            timer.stop()
        self.tab.window_spin.setValue(200)

    def tearDown(self):
        self.tab.close()
        self.tab.deleteLater()
        APP.processEvents()
        self.capacity.stop()

    def feed(self, count=250):
        self.tab.on_telemetry_batch([sample(i) for i in range(count)])
        self.tab._redraw()
        self.tab._refresh_analysis()

    def test_unit_lanes_and_presets_have_real_channels(self):
        self.assertEqual(len(self.tab._plots), 3)
        keys = set(self.tab.channel_boxes)
        for preset in PRESETS.values():
            self.assertTrue(set(preset) <= keys)
        self.tab._apply_preset('电流环')
        self.tab.set_visible_channels(PRESETS['电流环'])
        self.assertEqual(len(self.tab._plots), 1)
        self.assertEqual(self.tab.current_mask(), 7)
        self.tab.display_combo.setCurrentIndex(1)
        self.assertEqual(len(self.tab._plots), 1)

    def test_new_units_fit_after_manual_y_range(self):
        self.tab.on_telemetry(dict(motor=0, mask=(1 << len(protocol.TELEM_CHANNELS)) - 1,
            rx_monotonic=100, vbus=24, duty_a=.8, duty_b=.6, duty_c=.4))
        self.tab._redraw()
        self.tab.auto_y.setChecked(False)
        self.tab._plots[2].setYRange(20, 28, padding=0)
        self.tab._apply_preset('电压与调制')
        self.tab.set_visible_channels(PRESETS['电压与调制'])
        self.assertFalse(self.tab.auto_y.isChecked())
        self.assertEqual(len(self.tab._plots), 2)
        np.testing.assert_allclose(self.tab._plots[0].viewRange()[1], [20, 28])
        low, high = self.tab._plots[1].viewRange()[1]
        self.assertLessEqual(low, .4)
        self.assertGreaterEqual(high, .8)

    def test_freeze_survives_ring_overwrite_and_clear(self):
        self.feed()
        self.tab.btn_pause.setChecked(True)
        old = self.tab._curves['iq_a'].getData()[1].copy()
        self.tab.on_telemetry_batch([sample(i) for i in range(250, 900)])
        self.tab._redraw()
        np.testing.assert_array_equal(self.tab._curves['iq_a'].getData()[1], old)
        self.tab._refresh_analysis()
        self.assertAlmostEqual(self.tab._analysis_rows[0]['mean'], 149.5)
        self.assertEqual(self.tab.channel_values['iq_a'].text(), '249.0')
        self.tab._clear()
        self.assertEqual(self.tab.stats_table.item(0, 2).text(), '—')
        self.assertFalse(self.tab.btn_export_stats.isEnabled())

    def test_history_legend_and_resume_use_same_samples_as_plot(self):
        self.feed()
        self.tab.slider.setValue(self.tab.slider.maximum() - 50)
        self.assertTrue(self.tab._paused)
        self.assertEqual(self.tab._curves['iq_a'].getData()[1][-1], 199)
        self.assertEqual(self.tab.channel_values['iq_a'].text(), '199.0')
        self.tab.on_telemetry_batch([sample(i) for i in range(250, 300)])
        self.tab._go_latest()
        self.assertFalse(self.tab._paused)
        self.assertEqual(self.tab._curves['iq_a'].getData()[1][-1], 299)

    def test_selection_statistics_use_view_intersection(self):
        self.feed()
        self.tab.selection_check.setChecked(True)
        xs = self.tab._display_data[0]
        self.tab._regions[0].setRegion((xs[20], xs[80]))
        self.tab.plot.setXRange(xs[30], xs[100], padding=0)
        self.tab._refresh_analysis()
        row = self.tab._analysis_rows[0]
        self.assertEqual(row['count'], 51)
        self.assertAlmostEqual(row['mean'], 105)
        for region in self.tab._regions:
            np.testing.assert_allclose(region.getRegion(), (xs[20], xs[80]))
        self.tab._regions[0].setRegion((xs[-1] + 1, xs[-1] + 2))
        self.tab._refresh_analysis()
        self.assertEqual(self.tab._analysis_rows[0]['count'], 0)
        self.assertIsNone(self.tab._analysis_rows[0]['mean'])

    def test_manual_pan_freezes_and_y_drag_disables_autorange(self):
        self.feed()
        self.tab._on_manual_view([True, False])
        self.assertTrue(self.tab._paused)
        self.assertTrue(self.tab.auto_y.isChecked())
        self.tab._on_manual_view([False, True])
        self.assertFalse(self.tab.auto_y.isChecked())
        self.tab._reset_view()
        self.assertTrue(self.tab.auto_y.isChecked())

    def test_missing_channels_and_nonfinite_values_not_zero_filled(self):
        self.tab.on_telemetry_batch([sample(0), dict(sample(1), iq_a=np.inf), sample(2)])
        self.tab._redraw()
        self.tab._refresh_analysis()
        rows = {r['channel']: r for r in self.tab._analysis_rows}
        self.assertEqual(rows['iq_a']['count'], 2)
        self.assertEqual(rows['iq_a']['total'], 3)
        self.assertEqual(rows['speed']['count'], 0)
        self.assertIsNone(rows['speed']['rms'])

    def test_export_frozen_raw_and_interval_statistics(self):
        self.feed()
        self.tab.btn_pause.setChecked(True)
        self.tab.on_telemetry_batch([sample(i) for i in range(250, 500)])
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'wave.csv'
            with patch('scope_tab.QFileDialog.getSaveFileName', return_value=(str(path), '')):
                self.tab._export_csv()
            with path.open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 250)
            self.assertEqual(float(rows[-1]['iq_a']), 249)
            self.assertAlmostEqual(float(rows[-1]['time_s']), .249)
            path = Path(folder) / 'stats.csv'
            with patch('scope_tab.QFileDialog.getSaveFileName', return_value=(str(path), '')):
                self.tab._export_stats()
            with path.open(encoding='utf-8-sig') as stream:
                rows = list(csv.DictReader(stream))
            self.assertAlmostEqual(float(rows[0]['mean']), 149.5)
            self.assertEqual(rows[0]['count'], '200')

    def test_preset_sends_one_config_request_only_after_apply(self):
        sent = []
        self.tab.telem_config_requested.connect(lambda *args: sent.append(args))
        self.tab.start_btn.setChecked(True)
        self.tab.telem_config_result(*sent[-1], True)
        self.tab._apply_preset('三相电流')
        self.assertEqual(len(sent), 1)
        self.tab.apply_btn.click()
        self.assertEqual(len(sent), 2)
        self.assertEqual(sent[-1][1], (1 << 8) | (1 << 9) | (1 << 10))

    def test_live_export_snapshot_precedes_modal_dialog(self):
        self.feed()
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'live.csv'

            def choose_path(*args):
                self.tab.on_telemetry_batch([sample(i) for i in range(250, 900)])
                return str(path), ''

            with patch('scope_tab.QFileDialog.getSaveFileName', side_effect=choose_path):
                self.tab._export_csv()
            with path.open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(float(rows[0]['iq_a']), 0)
            self.assertEqual(float(rows[-1]['iq_a']), 249)


if __name__ == '__main__':
    unittest.main()
