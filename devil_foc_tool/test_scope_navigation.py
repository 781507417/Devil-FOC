"""Offline viewport navigation regressions; no ports or devices."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import unittest
import numpy as np
from PyQt5.QtWidgets import QApplication, QScrollBar
from scope_tab import ScopeTab

APP = QApplication.instance() or QApplication([])


class NavigationTests(unittest.TestCase):
    def setUp(self):
        self.tab = ScopeTab(2)
        for timer in (self.tab._redraw_timer, self.tab._fps_timer, self.tab._analysis_timer): timer.stop()
        self.sent = []
        self.tab.telem_config_requested.connect(lambda *args: self.sent.append(args))
        self.tab.buffer_spin.setValue(1000)
        self.tab.window_spin.setValue(100)

    def tearDown(self):
        self.assertEqual(self.sent, [])
        self.tab.close(); self.tab.deleteLater(); APP.processEvents()

    def feed(self, start, end):
        self.tab.on_telemetry_batch([dict(motor=0, mask=1, iq_a=float(i),
            rx_monotonic=100 + i*.01) for i in range(start, end)])
        self.tab._redraw()

    def test_scrollbar_proportions_visibility_and_direction(self):
        self.assertIsInstance(self.tab.slider, QScrollBar)
        self.assertTrue(self.tab.navigation_row.isHidden())
        self.feed(0, 50)
        self.assertTrue(self.tab.navigation_row.isHidden())
        self.feed(50, 1000)
        self.assertFalse(self.tab.navigation_row.isHidden())
        self.assertEqual(self.tab.slider.pageStep(), 100)
        self.assertEqual(self.tab.slider.value(), self.tab.slider.maximum())
        self.tab.slider.setValue(0)
        self.assertTrue(self.tab._paused)
        np.testing.assert_array_equal(self.tab._display_indices, np.arange(100))
        self.tab.slider.setValue(self.tab.slider.maximum())
        self.assertTrue(self.tab._paused)
        self.assertIn('冻结', self.tab.offset_label.text())
        self.feed(1000, 1100)
        self.assertEqual(self.tab._display_indices[-1], 999)
        self.tab.btn_pause.setChecked(False)
        self.assertEqual(self.tab._display_indices[-1], 1099)

    def zoom(self):
        self.feed(0, 1000)
        self.tab.btn_pause.setChecked(True)
        self.tab.auto_y.setChecked(False)
        self.tab.plot.setYRange(925, 965, padding=0)
        self.tab.plot.setXRange(9.3, 9.6, padding=0)
        self.tab.plot.getViewBox().sigRangeChangedManually.emit([True, True])
        self.tab._redraw()

    def test_zoom_changes_thumb_and_scroll_reads_other_cached_rows(self):
        self.zoom()
        self.assertLess(self.tab.slider.pageStep() / (self.tab.slider.maximum()+self.tab.slider.pageStep()), .04)
        y = self.tab.plot.viewRange()[1]
        self.tab.slider.setValue(0)
        lo, hi = self.tab.plot.viewRange()[0]
        self.assertAlmostEqual(lo, 0, places=5)
        self.assertAlmostEqual(hi-lo, .3, places=5)
        np.testing.assert_allclose(self.tab.plot.viewRange()[1], y)
        self.assertEqual(self.tab.export_snapshot('window')['values']['iq_a'][0], 0)
        self.assertLessEqual(self.tab._display_indices[-1], 31)
        self.tab.slider.setValue(self.tab.slider.maximum())
        self.assertAlmostEqual(self.tab.plot.viewRange()[0][1], 9.99, places=5)

    def test_full_view_hides_bar_and_seconds_window_has_proportional_thumb(self):
        self.feed(0, 1000)
        self.tab.window_mode_combo.setCurrentIndex(1)
        self.tab.seconds_spin.setValue(2)
        self.assertFalse(self.tab.navigation_row.isHidden())
        self.assertAlmostEqual(self.tab.slider.pageStep() / (self.tab.slider.maximum()+self.tab.slider.pageStep()), 2/9.99, delta=.02)
        self.tab.slider.setValue(0)
        self.assertAlmostEqual(self.tab.plot.viewRange()[0][0], 0, places=5)
        self.tab.plot.setXRange(-1, 11, padding=0)
        self.tab.plot.getViewBox().sigRangeChangedManually.emit([True, False])
        self.tab._redraw()
        self.assertTrue(self.tab.navigation_row.isHidden())

    def test_resize_clear_axis_and_reset_have_valid_navigation(self):
        self.zoom()
        self.tab.slider.setValue(0)
        self.tab._reset_view()
        self.assertIsNone(self.tab._manual_x)
        self.assertEqual(self.tab.slider.pageStep(), 100)
        self.tab.motor_combo.setCurrentIndex(1)
        self.assertTrue(self.tab.navigation_row.isHidden())
        self.tab.motor_combo.setCurrentIndex(0)
        self.tab._clear()
        self.assertTrue(self.tab.navigation_row.isHidden())
        self.assertEqual(self.tab.slider.value(), 0)

    def test_drag_press_pins_snapshot_and_page_action_moves_one_window(self):
        self.feed(0, 1000)
        self.tab.slider.sliderPressed.emit()
        self.feed(1000, 1100)
        self.assertEqual(self.tab.slider.maximum(), 900)
        self.tab.slider.triggerAction(QScrollBar.SliderPageStepSub)
        np.testing.assert_array_equal(self.tab._display_indices, np.arange(800, 900))

    def test_panning_clamps_to_history_without_changing_zoom_width(self):
        self.zoom()
        self.tab.plot.setXRange(-2, -1.7, padding=0)
        self.tab.plot.getViewBox().sigRangeChangedManually.emit([True, False])
        np.testing.assert_allclose(self.tab.plot.viewRange()[0], (0, .3), atol=1e-10)
        self.assertEqual(self.tab.export_snapshot('window')['values']['iq_a'][0], 0)

    def test_identical_timestamps_scroll_by_raw_rows(self):
        self.tab.on_telemetry_batch([dict(motor=0, mask=1, iq_a=float(i),rx_monotonic=100)
                                     for i in range(201)])
        self.tab._redraw()
        self.tab.slider.setValue(0)
        np.testing.assert_array_equal(self.tab.export_snapshot('window')['values']['iq_a'], np.arange(100))
        self.tab.slider.setValue(self.tab.slider.maximum())
        np.testing.assert_array_equal(self.tab.export_snapshot('window')['values']['iq_a'], np.arange(101, 201))

    def test_press_between_receive_and_render_does_not_change_thumb_or_frame(self):
        self.feed(0, 800)
        before = (self.tab.slider.maximum(), self.tab.slider.value(), self.tab.slider.pageStep())
        indices = self.tab._display_indices.copy()
        self.tab.on_telemetry_batch([dict(motor=0, mask=1, iq_a=float(i), rx_monotonic=100+i*.01)
                                     for i in range(800, 820)])
        self.tab.slider.sliderPressed.emit()
        self.assertEqual((self.tab.slider.maximum(), self.tab.slider.value(), self.tab.slider.pageStep()), before)
        np.testing.assert_array_equal(self.tab._display_indices, indices)
        self.tab.btn_pause.setChecked(False)
        self.assertEqual(self.tab._display_indices[-1], 819)

    def test_seconds_mode_duplicate_timestamps_full_window_hides_scrollbar(self):
        self.tab.on_telemetry_batch([dict(motor=0, mask=1, iq_a=float(i), rx_monotonic=100)
                                     for i in range(500)])
        self.tab.window_mode_combo.setCurrentIndex(1)
        self.assertEqual(len(self.tab._display_indices), 500)
        self.assertTrue(self.tab.navigation_row.isHidden())

    def test_zoom_between_samples_preserves_line_without_inventing_raw_samples(self):
        self.tab.on_telemetry_batch([dict(motor=0, mask=1, iq_a=float(i), rx_monotonic=100+i)
                                     for i in range(2)])
        self.tab._redraw()
        self.tab.btn_pause.setChecked(True)
        self.tab.plot.setXRange(.4, .6, padding=0)
        self.tab.plot.getViewBox().sigRangeChangedManually.emit([True, False])
        x, y = self.tab._curves['iq_a'].getData()
        np.testing.assert_allclose(x, (0, 1))
        np.testing.assert_allclose(y, (0, 1))
        self.assertEqual(len(self.tab._display_indices), 0)
        self.assertEqual(len(self.tab.export_snapshot('window')['time_s']), 0)

    def test_point_zoom_with_equal_timestamps_keeps_exact_window_rows(self):
        self.tab.on_telemetry_batch([dict(motor=0, mask=1, iq_a=float(i), rx_monotonic=100)
                                     for i in range(201)])
        self.tab._redraw()
        self.tab.btn_pause.setChecked(True)
        self.tab.plot.setXRange(-.0001, .0001, padding=0)
        self.tab.plot.getViewBox().sigRangeChangedManually.emit([True, False])
        np.testing.assert_array_equal(self.tab.export_snapshot('window')['values']['iq_a'], np.arange(101,201))
        self.assertEqual(self.tab.slider.pageStep(), 100)

    def test_freeze_uses_latest_retained_data_when_displayed_frame_fully_evicted(self):
        self.feed(0,800)
        self.tab.on_telemetry_batch([dict(motor=0, mask=1, iq_a=float(i), rx_monotonic=100+i*.01)
                                     for i in range(800,1800)])
        self.tab.btn_pause.setChecked(True)
        np.testing.assert_array_equal(self.tab.export_snapshot('all')['values']['iq_a'], np.arange(800,1800))
        np.testing.assert_array_equal(self.tab._display_indices, np.arange(1700,1800))


if __name__ == '__main__': unittest.main()
