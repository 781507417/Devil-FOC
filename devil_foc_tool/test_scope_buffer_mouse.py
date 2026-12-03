"""Buffer resizing and real ViewBox event paths, synthetic samples only."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import unittest
import numpy as np
from pyqtgraph import Point
from PyQt5.QtCore import Qt, QPointF
from PyQt5.QtWidgets import QApplication
from PyQt5.QtTest import QTest
from unittest.mock import patch
from scope_tab import ScopeTab

APP = QApplication.instance() or QApplication([])


class Drag:
    def __init__(self, button, start, end, finish=False):
        self._button, self.start, self.end, self.finish = button, Point(start), Point(end), finish
        self.accepted = False
    def button(self): return self._button
    def pos(self): return self.end
    def lastPos(self): return self.start
    def buttonDownPos(self, *_): return self.start
    def isStart(self): return not self.finish
    def isFinish(self): return self.finish
    def accept(self): self.accepted = True


class BufferMouseTests(unittest.TestCase):
    def setUp(self):
        self.tab = ScopeTab(2)
        for t in (self.tab._redraw_timer, self.tab._fps_timer, self.tab._analysis_timer): t.stop()
        self.sent = []
        self.tab.telem_config_requested.connect(lambda *a: self.sent.append(a))

    def tearDown(self):
        self.assertEqual(self.sent, [], 'view operations must not alter acquisition')
        self.tab.close()
        self.tab.deleteLater()
        APP.processEvents()

    def feed(self, start, end, motor=0):
        self.tab.on_telemetry_batch([dict(motor=motor, mask=1, rx_monotonic=100+i*.01,
            iq_a=np.nan if i % 13 == 0 else float(i)) for i in range(start, end)])
        self.tab._redraw()

    def check_rows(self, start, end):
        snap = self.tab.export_snapshot('all')
        np.testing.assert_allclose(snap['rx_monotonic'], 100+np.arange(start, end)*.01)
        expected = np.arange(start, end, dtype=float)
        expected[expected % 13 == 0] = np.nan
        np.testing.assert_allclose(snap['values']['iq_a'], expected, equal_nan=True)

    def test_capacity_and_display_are_independent(self):
        self.assertTrue(hasattr(self.tab, 'buffer_spin'), 'missing buffer capacity control')
        self.tab.buffer_spin.setValue(500)
        self.tab.window_spin.setValue(100)
        self.feed(0, 700)
        self.assertEqual(self.tab._cap, 500)
        self.assertEqual(len(self.tab._display_indices), 100)
        self.assertEqual(self.tab.slider.maximum(), 400)
        self.check_rows(200, 700)

    def test_resize_after_wrap_retains_only_real_rows_for_both_axes(self):
        self.assertTrue(hasattr(self.tab, 'buffer_spin'), 'missing buffer capacity control')
        self.tab.buffer_spin.setValue(300)
        for m in (0, 1): self.feed(0, 950, m)
        self.tab.buffer_spin.setValue(200)
        self.tab.buffer_spin.setValue(600)
        for m in (0, 1):
            self.tab.motor_combo.setCurrentIndex(m)
            self.check_rows(750, 950)
            self.feed(950, 1100, m)
            self.check_rows(750, 1100)
            self.feed(1100, 1750, m)
            self.check_rows(1150, 1750)

    def test_frozen_history_survives_resize_and_live_data_continues(self):
        self.assertTrue(hasattr(self.tab, 'buffer_spin'), 'missing buffer capacity control')
        self.tab.buffer_spin.setValue(500)
        self.feed(0, 700)
        self.tab.btn_pause.setChecked(True)
        self.tab.buffer_spin.setValue(200)
        self.tab.buffer_spin.setValue(900)
        self.feed(700, 800)
        self.check_rows(200, 700)
        self.tab.window_spin.setValue(100)
        self.tab.slider.setValue(0)  # Normal scrollbar: earliest history is the left edge.
        np.testing.assert_array_equal(self.tab._display_indices, np.arange(200, 300))
        self.tab._go_latest()
        self.check_rows(500, 800)
        self.tab._clear()
        self.feed(0, 10)
        self.check_rows(0, 10)

    def test_left_rectangle_freezes_before_zoom_and_right_restores(self):
        self.tab.resize(1200, 800)
        self.tab.show()
        self.feed(0, 400)
        APP.processEvents()
        view = self.tab.plot.getViewBox()
        before = np.array(view.viewRange())
        rect = view.boundingRect()
        start = QPointF(rect.width()*.25, rect.height()*.25)
        end = QPointF(rect.width()*.65, rect.height()*.65)
        view.mouseDragEvent(Drag(Qt.LeftButton, start, end))
        self.assertTrue(self.tab._paused, 'freeze must occur at gesture start')
        self.feed(400, 500)
        view.mouseDragEvent(Drag(Qt.LeftButton, start, end, True))
        zoom = np.array(view.viewRange())
        self.assertTrue(np.all(np.diff(zoom, axis=1) < np.diff(before, axis=1)*.7))
        self.tab._redraw()
        np.testing.assert_allclose(view.viewRange(), zoom)
        click = Drag(Qt.RightButton, start, end)
        view.mouseClickEvent(click)
        APP.processEvents()
        self.assertTrue(click.accepted)
        self.assertTrue(self.tab._paused)
        self.assertTrue(self.tab.auto_y.isChecked())
        restored = view.viewRange()[0]
        self.assertLessEqual(restored[0], 0)
        self.assertGreaterEqual(restored[1], 3.99)
        self.assertLess(restored[1], 4.2)

    def test_right_click_through_measurement_region_restores_linked_plots(self):
        self.tab.resize(1200, 800)
        self.tab.show()
        self.feed(0, 400)
        APP.processEvents()
        self.tab.selection_check.setChecked(True)
        self.tab._regions[1].setRegion((1.0, 2.0))
        self.tab.plot.setXRange(1.0, 2.0, padding=0)
        APP.processEvents()
        plot = self.tab._plots[1]
        view = plot.getViewBox()
        center = view.mapViewToScene(QPointF(1.5, np.mean(view.viewRange()[1])))
        pos = self.tab.graphics.mapFromScene(center)
        QTest.mouseClick(self.tab.graphics.viewport(), Qt.RightButton, pos=pos)
        APP.processEvents()
        for plot in self.tab._plots:
            self.assertLess(plot.viewRange()[0][0], .01)
            self.assertGreater(plot.viewRange()[0][1], 3.99)
        self.assertTrue(self.tab._paused)
        self.assertTrue(self.tab.selection_check.isChecked())
        np.testing.assert_allclose(self.tab._regions[1].getRegion(), (1.0, 2.0))

    def test_failed_allocation_leaves_original_ring_and_controls_intact(self):
        self.feed(0, 40)
        with patch('scope_tab.np.full', side_effect=MemoryError):
            self.tab.buffer_spin.setValue(500)
        self.assertEqual(self.tab._cap, 20000)
        self.assertEqual(self.tab.buffer_spin.value(), 20000)
        self.check_rows(0, 40)

    def test_seconds_export_and_small_capacity_boundaries(self):
        self.tab.buffer_spin.setValue(2)
        self.feed(0, 20)
        self.tab.buffer_spin.setValue(30)
        self.tab.window_mode_combo.setCurrentIndex(1)
        self.tab.seconds_spin.setValue(10)
        self.check_rows(18, 20)
        self.assertEqual(len(self.tab._display_indices), 2)
        self.assertEqual(len(self.tab.export_snapshot('window')['time_s']), 2)

    def test_middle_pan_and_wheel_freeze_before_range_changes(self):
        self.tab.resize(1200, 800)
        self.tab.show()
        self.feed(0, 400)
        APP.processEvents()
        view = self.tab.plot.getViewBox()
        before = np.array(view.viewRange())
        view.mouseDragEvent(Drag(Qt.MiddleButton, QPointF(40, 40), QPointF(90, 65)))
        pan = np.array(view.viewRange())
        self.assertTrue(self.tab._paused)
        np.testing.assert_allclose(np.diff(pan, axis=1), np.diff(before, axis=1))
        self.assertFalse(np.allclose(pan, before))
        self.tab._go_latest()
        class Wheel:
            def delta(self): return 120
            def pos(self): return QPointF(60, 60)
            def accept(self): pass
        before = np.array(view.viewRange())
        view.wheelEvent(Wheel())
        self.assertTrue(self.tab._paused)
        self.assertTrue(np.all(np.diff(view.viewRange(), axis=1) < np.diff(before, axis=1)))


if __name__ == '__main__': unittest.main()
