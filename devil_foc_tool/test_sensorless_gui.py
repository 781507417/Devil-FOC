"""Offline GUI integration with no port enumeration or open."""
import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import importlib.util
import unittest
import protocol as p
from PyQt5.QtWidgets import QApplication
APP=QApplication.instance() or QApplication([])
class SensorlessGuiTests(unittest.TestCase):
    def test_ninth_tab_and_capability_aware_start_stop(self):
        self.assertIsNotNone(importlib.util.find_spec('sensorless_tab'),'sensorless page missing')
        from main import MainWindow
        w=MainWindow(refresh_ports=False)
        try:
            self.assertEqual(w.tabs.count(),10)
            self.assertEqual(w.tabs.tabText(7),'整定与 Flash')
            self.assertEqual(w.tabs.tabText(8),'无感')
            tab=w.sensorless_tab
            self.assertFalse(tab.btn_start.isEnabled())
            self.assertFalse(tab.btn_apply.isEnabled())
            self.assertFalse(tab.btn_stop.isEnabled())
            w.commands.begin_session(1)
            c=w.sensorless
            w.jobs.caps=dict(boot=7,contract=1,feature_bits=511,tune_mask=1,config_mask=1,max_candidates=13,presets=1,schema=2,init_reason=0,reserved=0)
            w.jobs.config=dict(boot=7,schema=2,flags=1,boot_load_result=0,ram_revision=2,saved_revision=0,generation=0,last_save_result=0,busy=0,reserved=0)
            c.set_context(w.jobs.caps,w.jobs.config)
            c.statuses[0]=dict(boot=7,revision=2,run_id=3,source=2,observer=1,phase=6,reason=0,flags=191,source_mask=7,observer_mask=3,locked_ms=300,angle_error=.02,speed_error=.1)
            c._emit()
            self.assertTrue(tab.btn_stop.isEnabled())
            self.assertTrue(tab.btn_start.isEnabled())
            self.assertIn('闭环',tab.status_label.text())
            self.assertIn('0.02',tab.compare_label.text())
            c.statuses[0]['flags']=255;c._emit()
            self.assertFalse(tab.btn_start.isEnabled())
            self.assertFalse(w.jobs._ready_write(p.CAP_FLASH))
            c.caps['feature_bits']=0;c._emit()
            self.assertFalse(tab.btn_start.isEnabled())
            self.assertTrue(tab.btn_stop.isEnabled())
        finally:w.close();APP.processEvents()

    def test_scope_new_channels_nan_gaps_and_presets(self):
        from scope_tab import ScopeTab
        from scope_view import PRESETS
        self.assertIn('无感角度对比',PRESETS)
        self.assertIn('无感启动交接',PRESETS)
        tab=ScopeTab()
        try:
            self.assertEqual(len(tab.channel_boxes),28)
            self.assertIn('angle_elec',PRESETS['无感角度对比'])
            self.assertIn('observer_angle',PRESETS['无感角度对比'])
            self.assertIn('sensorless_control_angle',PRESETS['无感启动交接'])
            self.assertIn('sensorless_handover_error',PRESETS['无感启动交接'])
            import math
            from scope_analysis import waveform_stats
            for index,value in enumerate((1.0,float('nan'),3.0)):
                tab.on_telemetry(dict(motor=0,mask=1<<18,observer_angle=value,rx_monotonic=10.+index))
            values=tab._slice(0,'observer_angle',0,3)
            self.assertTrue(math.isnan(values[1]))
            self.assertEqual(waveform_stats([0,1,2],values)['count'],2)
        finally:tab.close()

    def test_startup_monitor_gates_model_helper_and_scope_jump(self):
        from main import MainWindow
        from sensorless_codec import FeedbackConfig
        w=MainWindow(refresh_ports=False)
        try:
            tab=w.sensorless_tab
            self.assertTrue(tab.btn_scope_handover.isEnabled())
            self.assertTrue(tab.gates_table.item(0,0).text()=='最低反电势')
            # Default unmeasured model warns until real values are staged.
            self.assertIn('模型未测量',tab.model_warning.text())
            values=(0.5,0.001,0.01,10.0,1.0,500.0,20.0,100.0,0.707,0.5,0.5,2.0,
                1.0,200.0,150.0,80.0,0.1,0.2,5.0,0.02,0.2,0.25,0.2,0.3,1.2,0.35,0.3,10.0,30.0,0.2)
            w.commands.begin_session(1)
            c=w.sensorless
            w.jobs.caps=dict(boot=7,contract=1,feature_bits=511,tune_mask=1,config_mask=1,max_candidates=13,presets=1,schema=2,init_reason=0,reserved=0)
            w.jobs.config=dict(boot=7,schema=2,flags=1,boot_load_result=0,ram_revision=2,saved_revision=0,generation=0,last_save_result=0,busy=0,reserved=0)
            c.set_context(w.jobs.caps,w.jobs.config)
            c.configs[0]=FeedbackConfig(2,1,values)
            c.statuses[0]=dict(boot=7,revision=2,run_id=3,source=2,observer=1,phase=6,reason=0,flags=99,
                source_mask=7,observer_mask=3,elapsed_ms=2100,locked_ms=300,
                observer_angle=1.0,observer_speed=150.0,observer_emf=1.4,observer_flux=0.0102,
                observer_phase_error=0.03,observer_residual=0.02,observer_v_alpha=-1.0,
                observer_v_beta=1.0,reference_angle=0.98,reference_speed=149.0,
                angle_error=0.02,speed_error=1.0,relative_angle=0.2)
            c._emit()
            self.assertIn('【闭环】',tab.phase_label.text())
            self.assertIn('电角 1.0000',tab.monitor_label.text())
            self.assertEqual(tab.gates_table.item(0,3).text(),'通过')
            self.assertEqual(tab.gates_table.item(2,3).text(),'通过')
            self.assertEqual(tab.hint_label.text(),'')
            # Failing gates and a failure reason render actionable output.
            c.statuses[0].update(phase=7,reason=5,observer_phase_error=0.4,observer_speed=10.0,observer_emf=0.1)
            c._emit()
            self.assertEqual(tab.gates_table.item(1,3).text(),'超限')
            self.assertIn('排查',tab.hint_label.text())
            self.assertIn('失锁',tab.hint_label.text())
            # Flux conversion fills the candidate, never the device.
            tab.kt_input.setValue(0.105);tab.pairs_input.setValue(7)
            tab.calc_flux_from_kt()
            self.assertAlmostEqual(float(tab.table.item(2,1).text()),0.01,places=6)
            self.assertIn('候选',tab.notice.text())
            # Scope jump applies the handover preset and switches tabs.
            w._ready=False
            w._open_sensorless_scope('无感启动交接',0)
            self.assertIs(w.tabs.currentWidget(),w.scope_tab)
            self.assertTrue(w.scope_tab.channel_boxes['sensorless_control_angle'].isChecked())
            self.assertTrue(w.scope_tab.channel_boxes['sensorless_handover_error'].isChecked())
        finally:w.close();APP.processEvents()
    def test_candidate_json_roundtrip_and_diagnostic_report(self):
        from main import MainWindow
        from sensorless_codec import FeedbackConfig
        import tempfile,json
        from pathlib import Path
        w=MainWindow(refresh_ports=False)
        try:
            self.assertTrue(hasattr(w.sensorless_tab,'save_candidate'),'candidate JSON integration missing')
            with tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/'feedback.json'
                w.sensorless_tab.save_candidate(path)
                self.assertEqual(FeedbackConfig.from_dict(json.loads(path.read_text(encoding='utf-8'))),FeedbackConfig())
                w.sensorless_tab.load_candidate(path)
                w._update_health()
                self.assertIn('sensorless',w.comm_tab.latest)
        finally:w.close();APP.processEvents()

    def test_idle_sensorless_source_disables_ordinary_start_without_busy_transition(self):
        from main import MainWindow
        w=MainWindow(refresh_ports=False)
        try:
            w._ready=True
            from test_live_tuning_panel import state
            panel=w.control_tab.panels[0]
            panel.set_operational(True)
            panel.update_status(state(mode=0))
            panel.note_target(0,0.,'queued');panel.note_target(0,0.,'ack')
            w._states[0]=state(mode=0,command_count=5)
            panel.update_status(w._states[0])
            w._apply_job_lock()
            self.assertTrue(w.control_tab.panels[0].btn_start.isEnabled())
            w.sensorless.statuses[0]=dict(source=2,observer=0,phase=0,reason=0,flags=128,boot=7,revision=2,run_id=0)
            w.sensorless._emit()
            self.assertFalse(w.control_tab.panels[0].btn_start.isEnabled())
        finally:w.close();APP.processEvents()

if __name__=='__main__':unittest.main()
