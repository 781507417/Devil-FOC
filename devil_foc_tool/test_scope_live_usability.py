"""Prevent silent empty/frozen views during live acquisition setup."""
import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import unittest
from PyQt5.QtWidgets import QApplication
from scope_tab import ScopeTab

APP=QApplication.instance() or QApplication([])

class LiveScopeTests(unittest.TestCase):
    def setUp(self):
        self.tab=ScopeTab(1)
        for timer in (self.tab._redraw_timer,self.tab._fps_timer,self.tab._analysis_timer): timer.stop()
    def tearDown(self):
        self.tab.close();self.tab.deleteLater();APP.processEvents()
    def feed(self,value=1):
        self.tab.on_telemetry(dict(motor=0,mask=1,iq_a=value,rx_monotonic=100+value))
        self.tab._redraw()
    def test_empty_mouse_navigation_does_not_freeze_future_samples(self):
        self.tab._on_manual_view([True,True])
        self.tab._on_view_navigated([True,True])
        self.feed()
        self.assertFalse(self.tab._paused)
        self.assertTrue(self.tab.auto_y.isChecked())
        self.assertEqual(len(self.tab._display_indices),1)
    def test_manual_freeze_without_samples_does_not_make_empty_snapshot(self):
        self.tab.btn_pause.setChecked(True)
        self.feed()
        self.assertFalse(self.tab._paused)
        self.assertFalse(self.tab.btn_pause.isChecked())
        self.assertEqual(len(self.tab._display_indices),1)
    def test_new_connection_starts_fresh_cache_and_live_view(self):
        self.tab.set_connected(True)
        self.feed()
        self.tab.btn_pause.setChecked(True)
        self.tab.set_connected(False)
        self.assertEqual(len(self.tab.export_snapshot('all')['time_s']),1)
        self.tab.set_connected(True)
        self.feed(2)
        self.assertFalse(self.tab._paused)
        self.assertEqual(self.tab._count[0],1)
        self.assertEqual(self.tab.export_snapshot('all')['values']['iq_a'].tolist(),[2])
    def test_start_and_apply_show_requested_channels_and_resume_view(self):
        self.feed()
        self.tab.btn_pause.setChecked(True)
        self.tab._apply_preset('三相电流')
        self.tab.start_btn.setChecked(True)
        self.assertFalse(self.tab._paused)
        self.assertEqual({key for key, box in self.tab.visibility_boxes.items() if box.isChecked()},
                         {'ia_a','ib_a','ic_a'})
        self.tab.telem_config_result(*self.tab._pending_config,True)
        self.tab._apply_preset('速度环')
        self.tab._apply_config()
        self.assertEqual({key for key, box in self.tab.visibility_boxes.items() if box.isChecked()},
                         {'speed','iq_a','iq_target'})

if __name__=='__main__':unittest.main()
