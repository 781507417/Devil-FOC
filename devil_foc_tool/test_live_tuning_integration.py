"""Embedded tuning/plot/command integration without hardware access."""
import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import time
import struct
import unittest
from unittest.mock import patch, PropertyMock
from PyQt5.QtWidgets import QApplication, QDockWidget
from main import MainWindow
import protocol as p
import theme

APP=QApplication.instance() or QApplication([])
theme.apply(APP)

class TuningIntegration(unittest.TestCase):
    def setUp(self):
        self.window=MainWindow(refresh_ports=False)
        self.window.poll_timer.stop();self.window.health_timer.stop();self.window.view_timer.stop()
    def tearDown(self):
        self.window.close();self.window.deleteLater();APP.processEvents()
    def state(self,motor=0):
        return dict(motor=motor,state=0,mode=0,faults=0,calibrated=True,aligned=True,
            _received_at=time.perf_counter(),_valid=True,iq_a=0.,speed=0.,torque=0.,angle_mech=0.)
    def test_entering_wave_page_shows_embedded_controls_without_commands(self):
        with patch.object(self.window.commands,'submit') as submit:
            self.window.show()
            self.window.tabs.setCurrentWidget(self.window.scope_tab)
            APP.processEvents()
            self.assertTrue(self.window.live_tuning.isVisible())
            self.assertTrue(self.window.scope_tab.isAncestorOf(self.window.live_tuning))
            self.assertTrue(self.window.scope_tab.graphics.isVisible())
            self.assertFalse(self.window.findChildren(QDockWidget))
            self.assertTrue(self.window.scope_tab.channel_sidebar.isHidden())
            self.assertTrue(self.window.scope_tab._render_active)
            self.assertFalse(submit.called)

    def test_controls_return_with_drafts_and_sidebar_choice_after_page_switch(self):
        with patch.object(self.window.commands,'submit') as submit:
            self.window.show()
            self.window.tabs.setCurrentWidget(self.window.scope_tab)
            self.window.live_tuning.gain_edits[0].setText('0.45')
            self.window.scope_tab.sidebar_toggle.setChecked(True)
            self.window.tabs.setCurrentWidget(self.window.param_tab)
            APP.processEvents()
            self.assertFalse(self.window.live_tuning.isVisible())
            self.window.tabs.setCurrentWidget(self.window.scope_tab)
            APP.processEvents()
            self.assertTrue(self.window.live_tuning.isVisible())
            self.assertEqual(self.window.live_tuning.gain_edits[0].text(),'0.45')
            self.assertTrue(self.window.scope_tab.channel_sidebar.isVisible())
            self.window.show_live_tuning()
            self.assertTrue(self.window.scope_tab.channel_sidebar.isVisible())
            self.assertFalse(submit.called)

    def test_compact_page_keeps_wave_and_scrollable_controls_accessible(self):
        self.window.show()
        self.window.tabs.setCurrentWidget(self.window.scope_tab)
        APP.processEvents()
        panel=self.window.live_tuning
        for width,height in ((1100,780),(1100,580),(1320,820)):
            self.window.resize(width,height)
            for mode in (0,2,3,100,101,102):
                with self.subTest(width=width,height=height,mode=mode):
                    panel.mode_combo.setCurrentIndex(panel.mode_combo.findData(mode))
                    APP.processEvents()
                    self.assertEqual(self.window.width(),width)
                    self.assertTrue(panel.isVisible())
                    self.assertGreater(self.window.scope_tab.graphics.width(),300)
                    self.assertEqual(panel.scroll.horizontalScrollBar().maximum(),0)
                    panel.scroll.ensureWidgetVisible(panel.btn_apply_gains)
                    APP.processEvents()
                    button=panel.btn_apply_gains
                    self.assertTrue(panel.scroll.viewport().rect().contains(
                        button.mapTo(panel.scroll.viewport(),button.rect().center())))
    def test_waveform_helper_configures_channels_only(self):
        self.window._ready=True
        with patch.object(type(self.window.link),'is_open',new_callable=PropertyMock,return_value=True):
            self.window.commands.begin_session(1)
            self.window._set_operational(True)
            self.window._states={0:self.state(0),1:self.state(1)}
            sent=[]
            self.window.commands.send=lambda cmd,payload,**kw:sent.append(cmd) or kw['seq']
            self.window._show_tuning_waveform(0,2)
            self.assertTrue(self.window.scope_tab.start_btn.isChecked())
            self.assertEqual(set(self.window.scope_tab._display_data[1]),{'speed','iq_a','iq_target'})
            self.assertTrue(sent)
            self.assertTrue(all(cmd==p.CMD_TELEM_CONFIG for cmd in sent))
    def test_central_guard_blocks_impedance_busy_writes(self):
        self.window._ready=True
        self.window.impedance.pending={'test':True}
        with patch.object(type(self.window.link),'is_open',new_callable=PropertyMock,return_value=True):
            self.assertFalse(self.window._write_guard())
    def test_parameter_write_cannot_bypass_stopped_state_requirement(self):
        self.window._ready=True
        state=self.state();state['state']=3
        self.window._states={0:state,1:self.state(1)}
        with patch.object(type(self.window.link),'is_open',new_callable=PropertyMock,return_value=True),patch.object(self.window.commands,'submit') as submit:
            self.assertIsNone(self.window._send_parameter(p.CMD_PARAM_SET,p.payload_param_set(0,0x0109,1)))
            self.assertFalse(submit.called)
    def test_pending_runtime_gain_keeps_impedance_locked_after_state_refresh(self):
        self.window.runtime_gains.pending={'test':True}
        try:
            self.window._feedback_lock(True)
            self.window._apply_job_lock()
            self.assertTrue(self.window.impedance.locked)
            self.assertFalse(self.window._write_guard())
        finally:
            self.window.runtime_gains.pending=None

    def test_current_haptics_binds_and_cross_locks_all_write_paths(self):
        self.assertTrue(hasattr(self.window,'current_impedance'))
        self.assertIs(self.window.live_tuning.haptics.client,self.window.current_impedance)
        self.window.current_impedance.pending={'test':True}
        try:
            self.window._feedback_lock(True)
            self.window._apply_job_lock()
            self.assertTrue(self.window.impedance.locked)
            self.assertTrue(self.window.runtime_gains.locked)
            self.assertTrue(self.window.jobs.external_busy)
            self.assertFalse(self.window._write_guard())
        finally:
            self.window.current_impedance.pending=None

    def test_current_wave_uses_current_units_and_stop_clears_start_proof(self):
        self.assertTrue(hasattr(self.window.live_tuning,'haptics'))
        with patch.object(self.window.commands,'submit') as submit,patch.object(type(self.window.link),'is_open',new_callable=PropertyMock,return_value=True):
            self.window._show_tuning_waveform(0,100)
            channels=set(self.window.scope_tab._display_data[1])
            self.assertTrue({'angle_mech','pos_target','pos_error','speed','iq_a','iq_target'} <= channels)
            self.window.live_tuning.haptics._proofs[0]={'test':True}
            self.window._send_action(0,p.ACTION_STOP)
            self.assertFalse(self.window.live_tuning.haptics._proofs)
            self.assertTrue(submit.called)

    def test_integrated_haptic_apply_retains_intent_until_exact_receipt(self):
        from test_current_impedance import snapshot
        from test_live_tuning_panel import state
        w=self.window;w._ready=True;w._info={'fw':'1.9.0'}
        w.commands.begin_session(1);w.commands.strict_seq=True
        sent=[];w.commands.send=lambda cmd,payload,**kw:sent.append((kw['seq'],cmd,bytes(payload))) or kw['seq']
        w.jobs.caps=dict(boot=7,feature_bits=8191,config_mask=1,tune_mask=1,contract=1,init_reason=0)
        w.jobs.config=dict(boot=7,ram_revision=2,busy=0,flags=0,saved_revision=0,generation=0,boot_load_result=0,last_save_result=0)
        w.sensorless.statuses[0]=dict(boot=7,revision=2,source=0,flags=0,observer=0,phase=0,reason=0,run_id=0)
        w.sensorless.status_times[0]=time.perf_counter()
        w._states[0]=state(mode=0);w.control_tab.update_status(w._states[0])
        with patch.object(type(w.link),'is_open',new_callable=PropertyMock,return_value=True):
            w._set_operational(True);w._update_extended_context()
            for pid,value in ((0x0105,2.),(0x0107,100.)):
                w.current_impedance.on_parameter(0,pid,value)
            w.live_tuning.mode_combo.setCurrentIndex(w.live_tuning.mode_combo.findData(100))
            old_seq=w.commands.submit(p.CMD_GET_STATUS,p.payload_get_status(0),quiet=True)
            w.live_tuning.haptics.capture_position()
            self.assertIsNone(w.live_tuning.haptics._capture_pending['seq'])
            w.commands.on_transmitted(1,old_seq,p.CMD_GET_STATUS,time.perf_counter())
            self.assertTrue(w.commands.on_frame(1,old_seq,p.RSP_STATUS,p.encode('STATUS',dict(state(mode=0),flags=7)),time.perf_counter()))
            self.assertNotIn((0,'hold'),w.live_tuning.haptics._anchors)
            seq,cmd,_=sent[-1]
            self.assertNotEqual(seq,old_seq)
            self.assertEqual(cmd,p.CMD_GET_STATUS)
            self.assertIsNotNone(w.live_tuning.target_error())
            w.commands.on_transmitted(1,seq,cmd,time.perf_counter())
            self.assertTrue(w.commands.on_frame(1,seq,p.RSP_STATUS,p.encode('STATUS',dict(state(mode=0),flags=7)),time.perf_counter()))
            self.assertTrue(w.live_tuning.btn_send.isEnabled(),w.live_tuning.target_hint.text())
            w.live_tuning.btn_send.click()
            item=w.current_impedance.pending
            self.assertIsNotNone(w.live_tuning.haptics._pending)
            seq,cmd,_=sent[-1];w.commands.on_transmitted(1,seq,cmd,time.perf_counter())
            self.assertTrue(w.commands.on_frame(1,seq,0x92,snapshot(request=item['request_id'],state=0,flags=13,
                target=struct.unpack('<7f',item['target'].pack())),time.perf_counter()))
            w._states[0]=state(mode=5);w._apply_job_lock()
            self.assertIsNone(w.live_tuning._start_error())
            self.assertEqual([cmd for _,cmd,_ in sent],[p.CMD_GET_STATUS,p.CMD_GET_STATUS,0x1f])

    def test_configuration_writes_invalidate_scalar_start_proof(self):
        from test_live_tuning_panel import state
        w=self.window;pnl=w.control_tab.panels[0]
        pnl.set_operational(True);pnl.update_status(state(mode=3))
        pnl.mode_combo.setCurrentIndex(3);pnl.value_spin.setValue(1.)
        pnl.note_target(3,1.,'queued');pnl.note_target(3,1.,'ack')
        pnl.update_status(state(mode=3,command_count=5))
        self.assertIsNone(pnl.start_error())
        w.commands.begin_session(1);w.commands.send=lambda cmd,payload,**kw:kw['seq']
        w.commands.submit(p.CMD_PARAM_SET,p.payload_param_set(0,0x0101,.6))
        self.assertIsNotNone(pnl.start_error())

    def test_console_text_invalidates_target_proof_before_send(self):
        from test_live_tuning_panel import state
        w=self.window;pnl=w.control_tab.panels[0]
        pnl.set_operational(True);pnl.update_status(state(mode=3))
        pnl.mode_combo.setCurrentIndex(3);pnl.value_spin.setValue(1.)
        pnl.note_target(3,1.,'queued');pnl.note_target(3,1.,'ack')
        pnl.update_status(state(mode=3,command_count=5))
        self.assertIsNone(pnl.start_error())
        with patch.object(type(w.link),'is_open',new_callable=PropertyMock,return_value=True),patch.object(w.link,'send_text',return_value=True) as send:
            w._send_text('m0 pos 0')
            send.assert_called_once()
        self.assertIsNotNone(pnl.start_error())

    def test_boot_change_clears_scalar_start_proof(self):
        from test_live_tuning_panel import state
        w=self.window;pnl=w.control_tab.panels[0]
        w.jobs.caps=dict(boot=7,feature_bits=8191,config_mask=1,tune_mask=1,contract=1,init_reason=0)
        w._update_extended_context()
        pnl.set_operational(True);pnl.update_status(state(mode=0))
        pnl.note_target(0,0.,'queued');pnl.note_target(0,0.,'ack')
        pnl.update_status(state(mode=0,command_count=5))
        self.assertIsNone(pnl.start_error())
        w.jobs.caps=dict(w.jobs.caps,boot=8);w._update_extended_context()
        self.assertIsNotNone(pnl.start_error())

if __name__=='__main__':unittest.main()
