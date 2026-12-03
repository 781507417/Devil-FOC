"""Recording ownership through the real window/tracker, no device operations."""
import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import csv
import struct
import tempfile
import time
import unittest
from unittest.mock import patch,PropertyMock
from PyQt5.QtWidgets import QApplication
from main import MainWindow
import protocol

APP=QApplication.instance() or QApplication([])


class RecordingIntegration(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.w=MainWindow(refresh_ports=False)
        self.w.poll_timer.stop();self.w.health_timer.stop();self.w.view_timer.stop()
        self.w.link._generation=7
        self.connected=patch.object(type(self.w.link),'is_open',new_callable=PropertyMock,return_value=True)
        self.connected.start()
        self.w.commands.begin_session(7);self.w._ready=True
        self.w._set_operational(True)
        self.sent=[]
        self.w.commands.send=lambda cmd,payload,**kw:self.sent.append((cmd,payload)) or kw['seq']

    def tearDown(self):
        if hasattr(self.w,'recording'):self.w.recording.stop(2)
        self.connected.stop()
        with patch('main.QMessageBox.warning'):self.w.close()
        APP.processEvents();self.temp.cleanup()

    def ack(self):
        seq,item=next((s,i) for s,i in self.w.commands.pending.items() if i['cmd']==5)
        now=time.perf_counter();self.w.commands.on_transmitted(7,seq,5,now)
        self.assertTrue(self.w.commands.on_frame(7,seq,0x83,bytes((seq,0)),now))

    def frame(self,axis=0):
        return protocol.build_frame(protocol.RSP_TELEMETRY,struct.pack('<BHBBHIf',axis,1,3,0,0,1,2.5))

    def start(self):
        path=os.path.join(self.temp.name,'record.csv')
        self.assertTrue(self.w.recording.start(path,{0:(1,20)}))
        return path

    def test_recording_without_scope_waits_ack_then_records_raw_once(self):
        path=self.start()
        self.w.link._dispatch(self.frame())
        self.assertEqual(self.w.capture_tab.recorder.snapshot()['accepted'],0)
        self.ack();self.w.link._dispatch(self.frame()*3)
        self.assertEqual(self.w.recording.snapshot()['accepted'],3)
        self.w.recording.stop(2)
        with open(path,encoding='utf-8',newline='') as f:rows=list(csv.DictReader(f))
        self.assertEqual(len(rows),3);self.assertTrue(all(float(x['iq_a'])==2.5 for x in rows))
        self.assertTrue(all(cmd==5 for cmd,_ in self.sent))

    def test_scope_stop_and_freeze_do_not_remove_recording_demand(self):
        self.w._send_telem_config(0,2,10);self.ack()
        self.start();self.ack()
        self.assertEqual(self.w.subscriptions.desired(0),(3,10))
        self.w._send_telem_config(0,0,1);self.ack()
        self.assertEqual(self.w.subscriptions.desired(0),(1,20))
        count=len(self.sent)
        self.w.scope_tab.btn_pause.setChecked(True)
        self.w.scope_tab.motor_combo.setCurrentIndex(1)
        self.w.link._dispatch(self.frame()*2)
        self.assertEqual(self.w.recording.snapshot()['accepted'],2)
        self.assertEqual(len(self.sent),count)

    def test_stop_before_start_ack_does_not_reactivate_recording(self):
        self.start();self.w.recording.stop(2)
        self.ack()  # delayed start ACK causes only the queued cancellation
        self.w.link._dispatch(self.frame())
        self.assertEqual(self.w.recording.snapshot()['accepted'],0)
        self.assertEqual(self.w.subscriptions.desired(0),(0,1))
        self.ack();self.assertFalse(self.w.recording.snapshot()['accepting'])

    def test_buffer_display_and_mouse_restore_leave_recorded_file_complete(self):
        path=self.start();self.ack()
        scope=self.w.scope_tab
        sent_before=list(self.sent)
        self.w.link._dispatch(self.frame()*3)
        scope.buffer_spin.setValue(2)
        scope.window_spin.setValue(2)
        scope._on_manual_view([True,True])
        scope.plot.getViewBox().restore_requested.emit()
        scope.buffer_spin.setValue(500)
        scope._go_latest()
        self.w.link._dispatch(self.frame()*4)
        self.assertEqual(self.sent,sent_before)
        self.assertEqual(self.w.subscriptions.desired(0),(1,20))
        self.assertEqual(self.w.recording.snapshot()['accepted'],7)
        self.w.recording.stop(2)
        with open(path,encoding='utf-8',newline='') as f:rows=list(csv.DictReader(f))
        self.assertEqual(len(rows),7)
        self.assertTrue(all(float(row['iq_a'])==2.5 for row in rows))

    def test_raw_sink_filters_axis_generation_and_keeps_config_fixed(self):
        self.start();self.ack()
        self.w.link._dispatch(self.frame(1))
        self.w.recording.enqueue(dict(motor=0,mask=1,iq_a=9.,generation=6,rx_monotonic=time.perf_counter()))
        self.w.scope_tab.divider_spin.setValue(40)
        self.w.link._dispatch(self.frame())
        self.assertEqual(self.w.recording.snapshot()['accepted'],1)
        self.assertEqual(self.w.subscriptions.desired(0),(1,20))

    def test_disconnection_stops_session_and_reconnect_never_resumes(self):
        self.start();self.ack()
        self.w.link._dispatch(self.frame())
        self.w._ready=False;self.w._set_operational(False)
        self.w.link._generation=8;self.w._ready=True;self.w._set_operational(True)
        self.w.link._dispatch(self.frame())
        self.assertFalse(self.w.recording.snapshot()['accepting'])
        self.assertEqual(self.w.recording.snapshot()['accepted'],1)


if __name__=='__main__':unittest.main()
