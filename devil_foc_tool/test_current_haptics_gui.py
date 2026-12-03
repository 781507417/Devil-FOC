"""Current hold/damping and explicit START workflow, entirely offscreen."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
os.environ.setdefault('QT_QPA_FONTDIR', 'C:/Windows/Fonts')
import importlib.util
import struct
import time
import unittest
from PyQt5.QtWidgets import QApplication
from command_tracker import CommandTracker
from current_impedance_client import CurrentImpedanceClient
from test_current_impedance import snapshot
from test_live_tuning_panel import state
APP = QApplication.instance() or QApplication([])


class HapticsPanelTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('current_haptics_panel'))
        from current_haptics_panel import CurrentHapticsPanel
        self.sent = []
        def send(cmd, payload, **kwargs):
            self.sent.append((kwargs['seq'], cmd, bytes(payload))); return kwargs['seq']
        self.tracker = CommandTracker(send); self.tracker.timer.stop()
        self.tracker.begin_session(1); self.tracker.strict_seq = True
        self.client = CurrentImpedanceClient(self.tracker); self.client.timer.stop()
        self.client.set_context(dict(boot=7, feature_bits=4096, config_mask=3, init_reason=0),
                                dict(boot=7, ram_revision=2, busy=0), '1.9.0')
        for axis in (0, 1):
            self.client.set_axis_context(axis, state(axis, angle_mech=1.25 + axis),
                dict(boot=7, revision=2, source=0), time.perf_counter())
            self.client.on_parameter(axis, 0x0105, 2.)
            self.client.on_parameter(axis, 0x0107, 100.)
        self.panel = CurrentHapticsPanel()
        self.panel.bind(self.client)

    def tearDown(self):
        if hasattr(self, 'client'):
            self.client.disconnected(); self.tracker.end_session()
            self.panel.close(); self.panel.deleteLater()
            self.client.deleteLater(); self.tracker.deleteLater(); APP.processEvents()

    def confirm(self):
        pending = self.client.pending
        seq, cmd, _ = self.sent[-1]
        self.tracker.on_transmitted(1, seq, cmd, time.perf_counter())
        target = struct.unpack('<7f', pending['target'].pack())
        packet = snapshot(request=pending['request_id'], motor=pending['motor'],
                          state=0, flags=13, target=target)
        self.assertTrue(self.tracker.on_frame(1, seq, 0x92, packet, time.perf_counter()))
        previous=self.client.axis_context[pending['motor']]
        self.client.set_axis_context(pending['motor'],dict(previous[0],mode=5,_received_at=time.perf_counter()),previous[1],previous[2])
        self.panel.refresh()

    def capture(self):
        self.panel.capture_position()
        self.panel.capture_queued(100)
        old=self.client.axis_context[self.panel.motor]
        fresh=dict(old[0],_received_at=time.perf_counter())
        self.client.set_axis_context(self.panel.motor,fresh,old[1],old[2])
        self.panel.accept_capture_status(fresh,100,self.tracker.generation,self.client.caps['boot'])

    def test_capture_is_explicit_and_anchor_survives_gain_edits(self):
        self.assertIsNotNone(self.panel.error())
        self.capture()
        self.assertEqual(self.panel.target().position_rad, 1.25)
        self.panel.fields['stiffness_a_rad'].setValue(.8)
        self.panel.fields['damping_a_s_rad'].setValue(.07)
        self.client.set_axis_context(0, state(angle_mech=2.), dict(boot=7, revision=2, source=0), time.perf_counter())
        self.panel.refresh()
        self.assertEqual(self.panel.target().position_rad, 1.25)
        self.assertEqual(self.sent, [])

    def test_damping_knob_has_no_restoring_or_feedforward_current(self):
        self.panel.set_mode('damping')
        self.panel.damping_dial.setValue(250)
        target = self.panel.target()
        self.assertEqual((target.stiffness_a_rad, target.velocity_rad_s, target.current_ff_a), (0., 0., 0.))
        self.assertAlmostEqual(target.damping_a_s_rad, .25)
        self.assertEqual(self.sent, [])
        self.assertIsNone(self.panel.error())

    def test_axis_and_mode_drafts_remain_independent_without_sends(self):
        self.capture(); self.panel.fields['stiffness_a_rad'].setValue(.8)
        self.panel.set_mode('damping'); self.panel.fields['damping_a_s_rad'].setValue(.3)
        self.panel.set_motor(1); self.panel.set_mode('hold'); self.capture()
        self.assertEqual(self.panel.target().position_rad, 2.25)
        self.panel.set_motor(0); self.panel.set_mode('hold')
        self.assertEqual(self.panel.target().position_rad, 1.25)
        self.assertEqual(self.panel.target().stiffness_a_rad, .8)
        self.panel.set_mode('damping')
        self.assertEqual(self.panel.target().damping_a_s_rad, .3)
        self.assertEqual(self.sent, [])

    def test_stale_capture_and_disconnect_never_reuse_old_anchor(self):
        self.client.set_axis_context(0, state(_received_at=time.perf_counter()-2),
            dict(boot=7, revision=2, source=0), time.perf_counter())
        self.panel.capture_position()
        self.assertIsNotNone(self.panel.error())
        self.client.set_axis_context(0, state(), dict(boot=7, revision=2, source=0), time.perf_counter())
        self.capture()
        self.panel.reset_session()
        self.assertIsNotNone(self.panel.error())

    def test_apply_confirmation_does_not_clear_newer_draft(self):
        self.capture(); self.panel.apply()
        self.assertEqual([cmd for _, cmd, _ in self.sent], [0x1f])
        self.assertIsNotNone(self.panel.start_error())
        self.panel.fields['stiffness_a_rad'].setValue(.9)
        self.confirm()
        self.assertIsNotNone(self.panel.start_error())
        self.panel.apply(); self.confirm()
        self.assertIsNone(self.panel.start_error())
        self.panel.fields['current_limit_a'].setValue(.15)
        self.assertIsNotNone(self.panel.start_error())

    def test_compliant_position_is_explicit_current_target(self):
        self.panel.set_mode('position')
        self.panel.fields['position_rad'].setValue(2.)
        self.assertEqual(self.panel.target().position_rad, 2.)
        self.assertEqual(self.panel.target().current_ff_a, 0.)
        self.assertEqual(self.sent, [])

    def test_later_device_target_or_revision_invalidates_start_proof(self):
        self.capture(); self.panel.apply(); self.confirm()
        self.assertIsNone(self.panel.start_error())
        self.client.snapshots[0]['last_request'] += 1
        self.assertIsNotNone(self.panel.start_error())

    def test_device_reboot_invalidates_captured_anchor_without_disconnect(self):
        self.capture()
        self.assertIsNone(self.panel.error())
        self.client.set_context(dict(boot=8,feature_bits=4096,config_mask=3,init_reason=0),
                                dict(boot=8,ram_revision=0,busy=0),'1.9.0')
        self.assertNotIn((0,'hold'),self.panel._anchors)

    def test_capture_requires_new_exact_status_and_cancels_on_selection(self):
        old=self.client.axis_context[0][0]
        self.panel.capture_position();self.panel.capture_queued(100)
        self.panel.accept_capture_status(old,100,1,7)
        self.assertNotIn((0,'hold'),self.panel._anchors)
        fresh=state(angle_mech=2.)
        self.panel.accept_capture_status(fresh,99,1,7)
        self.assertNotIn((0,'hold'),self.panel._anchors)
        self.panel.accept_capture_status(dict(fresh,_received_at=time.perf_counter()-.3),100,1,7)
        self.assertNotIn((0,'hold'),self.panel._anchors)
        self.panel.accept_capture_status(fresh,100,1,7)
        self.assertEqual(self.panel.target().position_rad,2.)
        self.panel.capture_position();self.panel.capture_queued(101)
        self.panel.set_mode('damping');self.panel.set_mode('hold')
        self.panel.accept_capture_status(state(angle_mech=3.),101,1,7)
        self.assertNotIn((0,'hold'),self.panel._anchors)
        self.assertEqual(self.sent,[])

    def test_capture_from_old_boot_or_axis_cannot_restore_anchor(self):
        self.panel.capture_position();self.panel.capture_queued(100)
        self.panel.accept_capture_status(state(angle_mech=2.),100,1,8)
        self.assertNotIn((0,'hold'),self.panel._anchors)
        self.panel.set_motor(1)
        self.panel.accept_capture_status(state(angle_mech=2.),100,1,7)
        self.assertNotIn((0,'hold'),self.panel._anchors)
        self.assertNotIn((1,'hold'),self.panel._anchors)

    def test_recapture_blocks_start_while_new_angle_is_pending(self):
        self.capture();self.panel.apply();self.confirm()
        self.assertIsNone(self.panel.start_error())
        self.panel.capture_position()
        self.assertIsNotNone(self.panel.start_error())


class StartIntentTests(unittest.TestCase):
    def test_scalar_start_waits_for_apply_ack_and_executed_mode(self):
        from control_tab import MotorPanel
        panel = MotorPanel(0)
        panel.set_operational(True); panel.update_status(state())
        sent = []; panel.action_requested.connect(lambda *a: sent.append(a))
        panel.mode_combo.setCurrentIndex(2); panel.value_spin.setValue(8.)
        self.assertTrue(callable(getattr(panel, 'start_error', None)), 'START lacks draft confirmation guard')
        self.assertIsNotNone(panel.start_error())
        panel.note_target(2, 8., 'queued'); panel.note_target(2, 8., 'ack')
        self.assertIsNotNone(panel.start_error())
        panel.update_status(state(mode=2, command_count=5))
        self.assertIsNone(panel.start_error())
        panel.value_spin.setValue(9.)
        self.assertIsNotNone(panel.start_error())
        panel.close()

    def test_dock_has_separate_current_presets_and_keeps_axis_drafts(self):
        from live_tuning_panel import LiveTuningPanel
        panel = LiveTuningPanel(2)
        panel.set_operational(True); panel.set_context(states={0:state(),1:state(1)})
        sent = []; panel.target_requested.connect(lambda *args: sent.append(args))
        for mode in (100,101,102):
            self.assertGreaterEqual(panel.mode_combo.findData(mode),0)
        panel.mode_combo.setCurrentIndex(panel.mode_combo.findData(100))
        panel.haptics.fields['stiffness_a_rad'].setValue(3.)
        panel.set_motor(1); panel.mode_combo.setCurrentIndex(panel.mode_combo.findData(101))
        panel.haptics.fields['damping_a_s_rad'].setValue(.2)
        panel.set_motor(0)
        self.assertEqual(panel.mode_combo.currentData(),100)
        self.assertEqual(panel.haptics.target().stiffness_a_rad,3.)
        self.assertEqual(sent,[])
        self.assertFalse(panel.btn_start.isEnabled())
        panel.close()


if __name__ == '__main__': unittest.main()
