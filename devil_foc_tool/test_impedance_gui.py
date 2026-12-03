"""Offscreen interaction tests; no port enumeration or serial worker."""
import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import time
import struct
import unittest
from PyQt5.QtWidgets import QApplication
from main import MainWindow
import protocol as p
APP=QApplication.instance() or QApplication([])

class ImpedanceGuiTests(unittest.TestCase):
    def setUp(self):
        self.window=MainWindow(refresh_ports=False)
        self.assertTrue(hasattr(self.window,'impedance'),'mixed target client not integrated')
        self.client=self.window.impedance
        self.tracker=self.window.commands
        self.tracker.begin_session(1)
        self.window._ready=True
        self.sent=[]
        self.tracker.send=lambda cmd,payload,**kw: self.sent.append((cmd,payload)) or kw['seq']
        self.window.jobs.caps=dict(boot=7,contract=1,feature_bits=1023,config_mask=1,tune_mask=1,init_reason=0)
        self.window.jobs.config=dict(boot=7,ram_revision=2,busy=0,flags=0,
            saved_revision=0,generation=0,boot_load_result=0,last_save_result=0)
        self.window.jobs.online=True
        self.window.jobs._emit()
        now=time.perf_counter()
        self.window.sensorless.statuses[0]=dict(boot=7,revision=2,source=0,flags=0,
            observer=0,phase=0,reason=0,run_id=0)
        self.window.sensorless.status_times[0]=now
        state=dict.fromkeys(p.STATUS_FLOAT_KEYS,0.)
        state.update(motor=0,state=3,mode=2,faults=0,calibrated=True,aligned=True,
                     _valid=True,_received_at=now,command_count=1,last_command_ok=True,saturation_count=0,angle_mech=1.25)
        self.window._states[0]=state
        self.window.control_tab.update_status(state)
        self.window.control_tab.set_operational(True)
        self.window._apply_job_lock()
        for pid,value in ((0x0105,2.),(0x0107,100.),(0x0108,.12)):
            self.client.on_parameter(0,pid,value)
        self.panel=self.window.control_tab.panels[0].impedance

    def tearDown(self):
        self.window.close()
        APP.processEvents()

    def test_edit_and_copy_only_change_draft_then_one_atomic_set(self):
        self.panel.fields['velocity_rad_s'].setValue(2.)
        self.panel.fields['velocity_limit_rad_s'].setValue(10.)
        self.panel.fields['stiffness_nm_rad'].setValue(.4)
        self.panel.fields['torque_limit_nm'].setValue(.2)
        self.panel.copy_btn.click()
        self.assertEqual(self.panel.fields['position_rad'].value(),1.25)
        self.assertEqual(self.sent,[])
        self.assertTrue(self.panel.apply_btn.isEnabled(),self.panel.hint.text())
        self.panel.apply_btn.click()
        self.assertEqual([cmd for cmd,payload in self.sent],[0x1a])
        self.assertEqual(len(self.sent[0][1]),41)
        self.assertFalse(self.window.control_tab.panels[0].btn_send.isEnabled())
        self.assertTrue(self.window.jobs.external_busy)
        self.assertTrue(self.window.sensorless._job_busy)
        self.assertIn('等待',self.panel.receipt.text())
        self.assertEqual(self.window.tabs.count(),10)

    def test_speed_cap_and_ff_are_independent_and_stale_feedback_blocks(self):
        self.panel.fields['velocity_rad_s'].setValue(2.)
        self.panel.fields['velocity_limit_rad_s'].setValue(1.)
        self.assertFalse(self.panel.apply_btn.isEnabled())
        self.assertIn('速度',self.panel.hint.text())
        self.panel.fields['velocity_limit_rad_s'].setValue(10.)
        self.assertEqual(self.panel.fields['velocity_rad_s'].value(),2.)
        self.window.sensorless.status_times[0]-=2.
        self.window._apply_job_lock()
        self.assertFalse(self.panel.apply_btn.isEnabled())
        self.assertEqual(self.sent,[])

    def test_nm_start_is_separate_and_requires_matching_applied_draft(self):
        self.assertTrue(hasattr(self.panel,'start_btn'))
        self.window._states[0].update(state=0)
        self.window._apply_job_lock()
        self.assertFalse(self.panel.start_btn.isEnabled())
        self.panel.apply()
        pending=self.client.pending
        seq=next(seq for seq,item in self.tracker.pending.items() if item['cmd']==0x1a)
        now=time.perf_counter()
        self.tracker.on_transmitted(1,seq,0x1a,now)
        packet=struct.pack('<IIIBBBB',7,2,pending['request_id'],0,4,0,13)+self.panel.target().normalized().pack()+struct.pack('<4f',0.,0.,0.,0.)
        self.assertTrue(self.tracker.on_frame(1,seq,0x8f,packet,now))
        self.window._states[0].update(mode=4,_received_at=time.perf_counter())
        self.window._apply_job_lock()
        self.assertTrue(self.panel.start_btn.isEnabled(),self.panel.start_btn.toolTip())
        self.panel.fields['position_rad'].setValue(.2)
        self.assertFalse(self.panel.start_btn.isEnabled())

    def test_mode4_feedback_through_tracker_allows_second_apply(self):
        for request_id in (9,10):
            # Real tracker -> strict decoder -> sensorless client -> MainWindow
            # context. The second pass observes mode 4 after a successful SET.
            self.window.sensorless.read_status(0)
            seq,item=next((seq,item) for seq,item in self.tracker.pending.items() if item['cmd']==0x13)
            now=time.perf_counter()
            self.tracker.on_transmitted(1,seq,0x13,now)
            packet=struct.pack('<III12BII13f',7,2,0,0,0,0,0,128,0,4,7,3,0,0,0,0,0,*([0.]*13))
            self.assertTrue(self.tracker.on_frame(1,seq,0x8c,packet,now))
            self.assertEqual(self.window.sensorless.statuses[0]['mode'],4)
            self.assertTrue(self.client.apply(0,self.panel.target(),request_id=request_id))
            seq,item=next((seq,item) for seq,item in self.tracker.pending.items() if item['cmd']==0x1a)
            now=time.perf_counter()
            self.tracker.on_transmitted(1,seq,0x1a,now)
            response=struct.pack('<IIIBBBB',7,2,request_id,0,4,3,15)+self.panel.target().normalized().pack()+struct.pack('<4f',0.,0.,0.,0.)
            self.assertTrue(self.tracker.on_frame(1,seq,0x8f,response,now))
            self.assertFalse(self.client.busy)
        self.assertEqual([cmd for cmd,_ in self.sent],[0x13,0x1a,0x13,0x1a])

if __name__=='__main__': unittest.main()
