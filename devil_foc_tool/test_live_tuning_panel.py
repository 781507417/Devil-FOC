"""Offline contracts for explicit tuning controls; no transport/device access."""
import importlib
import importlib.util
import os
import struct
import time
import unittest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
os.environ.setdefault('QT_QPA_FONTDIR', 'C:/Windows/Fonts')
from PyQt5.QtWidgets import QApplication
from PyQt5.QtCore import QObject, pyqtSignal
import protocol as p
from param_transactions import ParamTransactions

APP = QApplication.instance() or QApplication([])


def state(motor=0, **changes):
    result = dict.fromkeys(p.STATUS_FLOAT_KEYS, 0.0)
    result.update(motor=motor, state=0, mode=2, faults=0, calibrated=True,
                  aligned=True, last_command_ok=True, command_count=4,
                  saturation_count=0, iq_a=.3, speed=4., torque=.15,
                  angle_mech=1.25, vbus=24., _valid=True,
                  _received_at=time.perf_counter())
    result.update(changes)
    return result


class RuntimeClientDouble(QObject):
    """Versioned protocol boundary; never simulates a transport or hardware."""
    changed = pyqtSignal()
    busy_changed = pyqtSignal(bool)
    applied = pyqtSignal(object)

    def __init__(self):
        super().__init__()
        self.statuses, self.status_times = {}, {}
        self.pending = self.receipt = None
        self.notice = ''
        self.reads, self.writes = [], []

    @property
    def busy(self):
        return self.pending is not None

    def supports(self, motor):
        return motor in (0, 1)

    def error(self, motor, loop, algorithm, values):
        return None if (motor, loop) in self.statuses else 'Read first'

    def read(self, motor, loop):
        self.reads.append((motor, loop))
        return True

    def apply(self, motor, loop, algorithm, values, request_id=None):
        if self.busy:
            return False
        self.pending = dict(boot=7, generation=3, request_id=len(self.writes) + 1,
                            motor=motor, loop=loop, algorithm=algorithm,
                            values=tuple(values))
        self.writes.append(dict(self.pending))
        self.busy_changed.emit(True)
        self.changed.emit()
        return True

    def publish(self, motor=0, loop=0, algorithm=0, values=(.1, .2, 0.), applied=False):
        status = dict(boot=7, generation=3, request_id=0, expected_revision=8,
                      applied_revision=9, current_revision=9, applied_sample_count=42,
                      motor=motor, loop=loop, current_algo=algorithm, request_state=0,
                      reason=0, flags=1, requested_algo=algorithm,
                      requested_values=tuple(values), current_values=tuple(values))
        if applied:
            status.update(request_id=self.pending['request_id'], request_state=2)
        self.statuses[motor, loop] = status
        self.status_times[motor, loop] = time.perf_counter()
        self.receipt = status
        if applied:
            self.pending = None
            self.applied.emit(status)
            self.busy_changed.emit(False)
        self.changed.emit()


class LiveTuningPanelTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('live_tuning_panel'),
                             'The waveform-adjacent tuning panel is missing')
        cls = importlib.import_module('live_tuning_panel').LiveTuningPanel
        self.panel = cls(2)
        self.sent = []

        def send(cmd, payload):
            seq = len(self.sent) + 1
            self.sent.append((seq, cmd, payload))
            return seq

        self.tx = ParamTransactions(send)
        self.tx.strict_seq = True
        self.panel.bind_transactions(self.tx)
        self.panel.set_operational(True)
        self.states = {0: state(), 1: state(1)}
        self.panel.set_context(states=self.states)
        self.panel.on_parameter(0, 0x0116, 0.)
        self.panel.on_parameter(0, 0x0101, .1)
        self.panel.on_parameter(0, 0x0102, .2)
        self.panel.on_parameter(0, 0x0113, .0)

    def tearDown(self):
        if hasattr(self, 'tx'):
            self.tx.cancel()
            self.panel.close()
            self.panel.deleteLater()
            APP.processEvents()

    def test_edits_axis_mode_and_loop_changes_never_transmit(self):
        targets, actions, waves = [], [], []
        self.panel.target_requested.connect(lambda *args: targets.append(args))
        self.panel.action_requested.connect(lambda *args: actions.append(args))
        self.panel.waveform_requested.connect(lambda *args: waves.append(args))
        self.panel.value_spin.setValue(.5)
        self.panel.gain_edits[0].setText('.4')
        self.panel.mode_combo.setCurrentIndex(2)
        self.panel.value_spin.setValue(8.)
        self.panel.loop_combo.setCurrentIndex(1)
        self.panel.set_motor(1)
        self.panel.set_motor(0)
        self.panel.loop_combo.setCurrentIndex(0)
        self.assertEqual(self.panel.gain_edits[0].text(), '.4')
        self.assertEqual(self.sent, [])
        self.assertEqual(targets + actions + waves, [])
        self.assertEqual(self.panel.value_spin.value(), 8.)

    def test_explicit_target_and_wave_signal_use_selected_axis_mode(self):
        targets, waves = [], []
        self.panel.target_requested.connect(lambda *args: targets.append(args))
        self.panel.waveform_requested.connect(lambda *args: waves.append(args))
        self.panel.set_motor(1)
        self.panel.mode_combo.setCurrentIndex(2)
        self.panel.value_spin.setValue(6.)
        self.panel.btn_send.click()
        self.panel.btn_waveform.click()
        self.assertEqual(targets, [(1, 2, 6.)])
        self.assertEqual(waves, [(1, 2)])
        self.assertEqual(self.sent, [])

    def test_read_values_stay_separate_from_edited_gain(self):
        self.panel.gain_edits[0].setText('.5')
        self.tx.read(0, 0x0101)
        self.tx.on_value(1, 0, 0x0101, .25)
        self.assertEqual(self.panel.gain_edits[0].text(), '.5')
        self.assertEqual(self.panel.gain_actual[0].text(), '0.25')

    def test_ack_alone_never_confirms_gain_and_new_edit_survives_readback(self):
        self.panel.gain_edits[0].setText('.5')
        self.panel.btn_apply_gains.click()
        self.assertEqual(self.sent[0][1], p.CMD_PARAM_SET)
        self.assertEqual(struct.unpack('<BHf', self.sent[0][2]), (0, 0x0101, .5))
        self.tx.on_ack(1, True, 0)
        self.assertEqual(self.panel.gain_actual[0].text(), '0.1')
        self.panel.gain_edits[0].setText('.6')
        self.tx.on_value(2, 0, 0x0101, .5)
        self.assertEqual(self.panel.gain_actual[0].text(), '0.5')
        self.assertEqual(self.panel.gain_edits[0].text(), '.6')
        self.panel.btn_apply_gains.click()
        self.assertAlmostEqual(struct.unpack('<BHf', self.sent[-1][2])[2], .6)
        self.tx.on_ack(3, True, 0)
        self.tx.on_value(4, 0, 0x0101, .6)
        self.assertFalse(self.panel.btn_apply_gains.isEnabled())

    def test_selected_axis_change_does_not_cancel_shared_transaction(self):
        self.panel.gain_edits[0].setText('.5')
        self.panel.btn_apply_gains.click()
        self.panel.set_motor(1)
        self.assertTrue(self.tx.busy)
        self.tx.on_ack(1, True, 0)
        self.tx.on_value(2, 0, 0x0101, .5)
        self.assertEqual(self.panel.algorithm_label.text(), '未读取')
        self.panel.set_motor(0)
        self.assertEqual(self.panel.gain_actual[0].text(), '0.5')
        self.assertFalse(self.panel.btn_apply_gains.isEnabled())

    def test_failure_keeps_draft_and_disconnect_invalidates_device_values(self):
        self.panel.gain_edits[0].setText('.5')
        self.panel.btn_apply_gains.click()
        self.tx.on_ack(1, False, p.CODE_BUSY)
        self.assertEqual(self.panel.gain_edits[0].text(), '.5')
        self.assertEqual(self.panel.gain_actual[0].text(), '0.1')
        self.panel.set_operational(False)
        self.assertFalse(self.panel.btn_apply_gains.isEnabled())
        self.assertEqual(self.panel.algorithm_label.text(), '未读取')
        self.panel.set_operational(True)
        self.panel.set_context(states={0: state(), 1: state(1)})
        self.panel.on_parameter(0, 0x0116, 0.)
        self.assertEqual(self.panel.gain_edits[0].text(), '.5')
        self.assertEqual(self.panel.gain_actual[0].text(), '—')
        self.assertEqual(len(self.sent), 1)

    def test_gain_write_requires_fresh_stopped_fault_free_all_axes(self):
        self.panel.gain_edits[0].setText('.5')
        for changed in (dict(state=3), dict(faults=1), dict(_valid=False),
                        dict(_received_at=time.perf_counter() - 5)):
            with self.subTest(changed=changed):
                self.panel.set_context(states={0: state(), 1: state(1, **changed)})
                self.assertFalse(self.panel.btn_apply_gains.isEnabled())
                self.panel.apply_gains()
                self.assertEqual(self.sent, [])
        self.panel.set_context(states={0: state(), 1: state(1)}, locked=True)
        self.assertFalse(self.panel.btn_apply_gains.isEnabled())
        self.panel.set_context(locked=False)
        self.assertTrue(self.panel.btn_apply_gains.isEnabled())

    def test_torque_requires_confirmed_kt_and_uses_conservative_limit(self):
        self.panel.mode_combo.setCurrentIndex(1)
        self.assertFalse(self.panel.btn_send.isEnabled())
        self.panel.on_parameter(0, 0x0105, 2.)
        self.panel.on_parameter(0, 0x0108, .1198)
        self.assertLessEqual(self.panel.value_spin.maximum(), .2396)
        self.panel.value_spin.setValue(self.panel.value_spin.maximum())
        self.assertTrue(self.panel.btn_send.isEnabled())
        self.panel.on_parameter(0, 0x0108, 0.)
        self.assertFalse(self.panel.btn_send.isEnabled())

    def test_stale_and_sensorless_context_disable_target_but_keep_stop(self):
        actions = []
        self.panel.action_requested.connect(lambda *args: actions.append(args))
        self.panel.set_context(states={0: state(state=3, mode=2), 1: state(1)},
                               source=2, sensorless_active=True)
        self.panel.mode_combo.setCurrentIndex(0)
        self.assertFalse(self.panel.btn_send.isEnabled())
        self.panel.mode_combo.setCurrentIndex(2)
        self.assertTrue(self.panel.btn_send.isEnabled())
        self.panel.mark_stale(time.perf_counter() + 5)
        self.assertFalse(self.panel.btn_send.isEnabled())
        self.assertFalse(self.panel.btn_start.isEnabled())
        self.assertTrue(self.panel.btn_stop.isEnabled())
        self.panel.btn_stop.click()
        self.assertEqual(actions, [(0, p.ACTION_STOP)])

    def test_active_sensorless_target_exception_still_locks_gain_writes(self):
        targets = []
        self.panel.target_requested.connect(lambda *args: targets.append(args))
        self.panel.set_context(states={0: state(state=3, mode=2), 1: state(1)},
                               locked=True, target_allowed=True,
                               source=2, sensorless_active=True)
        self.panel.mode_combo.setCurrentIndex(2)
        self.panel.value_spin.setValue(6.)
        self.panel.btn_send.click()
        self.assertEqual(targets, [(0, 2, 6.)])
        self.panel.gain_edits[0].setText('.5')
        self.assertFalse(self.panel.btn_apply_gains.isEnabled())
        self.panel.set_target_context(False, source=2, active=True)
        self.panel.btn_send.click()
        self.assertEqual(targets, [(0, 2, 6.)])

    def test_start_is_explicit_and_never_applies_unsent_target_draft(self):
        actions, targets = [], []
        self.panel.action_requested.connect(lambda *args: actions.append(args))
        self.panel.target_requested.connect(lambda *args: targets.append(args))
        self.panel.value_spin.setValue(.7)
        self.panel.btn_start.click()
        self.assertEqual(actions, [])
        self.panel.note_target(0, 0, .7, 'queued')
        self.panel.note_target(0, 0, .7, 'ack')
        self.panel.update_status(state(mode=0, command_count=5))
        self.panel.btn_start.click()
        self.assertEqual(actions, [(0, p.ACTION_START)])
        self.assertEqual(targets, [])
        self.panel.update_status(state(aligned=False))
        self.panel.btn_start.click()
        self.assertEqual(actions, [(0, p.ACTION_START)])

    def test_old_session_confirmation_cannot_clear_resubmitted_draft(self):
        self.panel.gain_edits[0].setText('.5')
        self.panel.btn_apply_gains.click()
        old_token = self.tx.active['token']
        self.panel.set_operational(False)
        self.tx.cancel()
        self.panel.set_operational(True)
        self.panel.set_context(states={0: state(), 1: state(1)})
        self.panel.on_parameter(0, 0x0116, 0.)
        self.panel.btn_apply_gains.click()
        self.tx.write_confirmed.emit(0, 0x0101, .5, old_token)
        self.tx.on_ack(2, False, p.CODE_BUSY)
        self.assertEqual(self.panel.gain_edits[0].text(), '.5')
        self.assertTrue(self.panel.btn_apply_gains.isEnabled())

    def test_algorithm_specific_rows_include_smc_proportional_gain(self):
        self.panel.on_parameter(0, 0x0116, 2.)
        self.panel.on_parameter(0, 0x0122, 3.)
        self.panel.on_parameter(0, 0x0125, .1)
        self.panel.gain_edits[0].setText('.4')
        self.panel.btn_apply_gains.click()
        self.assertEqual(struct.unpack('<BHf', self.sent[0][2])[:2], (0, 0x0101))
        self.tx.cancel()
        self.panel.on_parameter(0, 0x0116, 1.)
        self.panel.on_parameter(0, 0x0119, 10.)
        self.panel.gain_edits[0].setText('11')
        self.panel.btn_apply_gains.click()
        self.assertEqual(struct.unpack('<BHf', self.sent[-1][2]), (0, 0x0119, 11.))

    def test_invalid_gain_batch_never_partially_sends(self):
        self.panel.gain_edits[0].setText('.5')
        self.panel.gain_edits[1].setText('nan')
        self.panel.apply_gains()
        self.assertEqual(self.sent, [])
        self.panel.gain_edits[1].setText('1001')
        self.panel.apply_gains()
        self.assertEqual(self.sent, [])

    def test_read_is_explicit_and_gets_loop_algorithm_and_coefficients(self):
        self.panel.loop_combo.setCurrentIndex(1)
        self.assertEqual(self.sent, [])
        self.panel.btn_read_gains.click()
        requested = []
        while self.tx.active:
            seq, cmd, payload = self.sent[-1]
            self.assertEqual(cmd, p.CMD_PARAM_GET)
            motor, pid = struct.unpack('<BH', payload)
            requested.append((motor, pid))
            self.tx.on_value(seq, motor, pid, 0. if pid == 0x0117 else 1.)
        self.assertEqual(set(requested), {(0, pid) for pid in
            (0x0117, 0x0103, 0x0104, 0x0114, 0x011A, 0x011D, 0x0120, 0x0123, 0x0126)})
        self.assertIn('回读完成', self.panel.transaction_status.text())

    def runtime(self):
        client = RuntimeClientDouble()
        self.assertTrue(callable(getattr(self.panel, 'bind_runtime', None)),
                        'Runtime gain protocol binding is missing')
        self.panel.bind_runtime(client)
        self.panel.set_context(runtime_supported=True)
        client.publish()
        return client

    def test_runtime_read_uses_versioned_get_without_legacy_parameter_reads(self):
        client = self.runtime()
        self.assertEqual(client.reads, [])
        self.panel.btn_read_gains.click()
        self.assertEqual(client.reads, [(0, 0)])
        self.assertEqual(self.sent, [])
        client.publish()
        self.assertIn('回读完成', self.panel.transaction_status.text())

    def test_runtime_write_sends_complete_tuple_and_preserves_newer_draft(self):
        client = self.runtime()
        self.panel.set_context(states={0: state(state=3, mode=2), 1: state(1)})
        self.panel.gain_edits[0].setText('.5')
        self.panel.btn_apply_gains.click()
        self.assertEqual(client.writes[-1]['values'], (.5, .2, 0.))
        self.assertEqual(self.sent, [])
        self.assertFalse(self.panel.btn_send.isEnabled())
        self.assertTrue(self.panel.btn_stop.isEnabled())
        self.panel.gain_edits[0].setText('.6')
        client.publish(values=(.5, .2, 0.), applied=True)
        self.assertEqual(self.panel.gain_actual[0].text(), '0.5')
        self.assertEqual(self.panel.gain_edits[0].text(), '.6')
        self.assertTrue(self.panel.btn_apply_gains.isEnabled())
        self.panel.btn_apply_gains.click()
        client.publish(values=(.6, .2, 0.), applied=True)
        self.assertFalse(self.panel.btn_apply_gains.isEnabled())

    def test_runtime_wrong_request_receipt_never_clears_draft(self):
        client = self.runtime()
        self.panel.gain_edits[0].setText('.5')
        self.panel.btn_apply_gains.click()
        stale = dict(client.receipt, request_id=999, current_values=(.5, .2, 0.))
        client.applied.emit(stale)
        client.pending = None
        client.changed.emit()
        self.assertEqual(self.panel.gain_edits[0].text(), '.5')
        self.assertTrue(self.panel.btn_apply_gains.isEnabled())

    def test_runtime_only_active_loop_and_encoder_source_can_apply(self):
        client = self.runtime()
        client.publish(loop=1, values=(.1, .2, 0.))
        self.panel.loop_combo.setCurrentIndex(1)
        self.panel.gain_edits[0].setText('.5')
        self.panel.set_context(states={0: state(state=3, mode=0), 1: state(1)})
        self.assertFalse(self.panel.btn_apply_gains.isEnabled())
        self.panel.set_context(states={0: state(state=3, mode=2), 1: state(1)})
        self.assertTrue(self.panel.btn_apply_gains.isEnabled())
        self.panel.set_context(source=2)
        self.assertFalse(self.panel.btn_apply_gains.isEnabled())
        self.panel.set_context(source=0, states={0: state(state=3, mode=4), 1: state(1)})
        self.assertFalse(self.panel.btn_apply_gains.isEnabled())
        self.panel.loop_combo.setCurrentIndex(0)
        self.panel.gain_edits[0].setText('.5')
        self.assertTrue(self.panel.btn_apply_gains.isEnabled())
        self.assertEqual(client.writes, [])

    def test_runtime_other_axis_running_does_not_block_selected_running_axis(self):
        client = self.runtime()
        self.panel.set_context(states={0: state(state=3, mode=2), 1: state(1, state=3)})
        self.panel.gain_edits[0].setText('.5')
        self.panel.btn_apply_gains.click()
        self.assertEqual(client.writes[-1]['motor'], 0)
        self.assertEqual(self.sent, [])

    def test_stopped_sensorless_axis_can_read_and_apply_runtime_gain_group(self):
        client = self.runtime()
        self.panel.set_context(states={0: state(state=0), 1: state(1)}, source=2)
        self.panel.btn_read_gains.click()
        self.assertEqual(client.reads, [(0, 0)])
        client.publish()
        self.panel.gain_edits[0].setText('.5')
        self.assertTrue(self.panel.btn_apply_gains.isEnabled())
        self.panel.btn_apply_gains.click()
        self.assertEqual(client.writes[-1]['values'], (.5, .2, 0.))
        client.publish(values=(.5, .2, 0.), applied=True)
        self.panel.set_context(states={0: state(state=3, mode=0), 1: state(1)})
        self.panel.gain_edits[0].setText('.6')
        self.assertFalse(self.panel.btn_apply_gains.isEnabled())
        self.panel.apply_gains()
        self.assertEqual(len(client.writes), 1)
        self.assertEqual(self.sent, [])

    def test_real_runtime_client_queued_then_applied_clears_matching_panel_draft(self):
        from command_tracker import CommandTracker
        from runtime_gains import RuntimeGainsClient
        from test_runtime_gains import status as packet
        frames = []

        def send(cmd, payload, **kwargs):
            frames.append((kwargs['seq'], cmd, bytes(payload)))
            return kwargs['seq']

        tracker = CommandTracker(send)
        tracker.timer.stop()
        tracker.begin_session(5)
        tracker.strict_seq = True
        client = RuntimeGainsClient(tracker)
        client.timer.stop()
        client.set_context(dict(boot=7, contract=1, feature_bits=2048, config_mask=3),
                           dict(boot=7, ram_revision=2, busy=0), '1.8.0')
        self.panel.bind_runtime(client)
        self.panel.set_context(states={0: state(state=3, mode=2), 1: state(1)}, runtime_supported=True)

        def receive(payload):
            seq, cmd, _ = frames[-1]
            now = time.perf_counter()
            tracker.on_transmitted(5, seq, cmd, now)
            self.assertTrue(tracker.on_frame(5, seq, 0x91, payload, now))

        try:
            self.panel.btn_read_gains.click()
            self.assertEqual(frames[-1][1], 0x1e)
            receive(packet())
            self.panel.gain_edits[0].setText('3')
            self.panel.btn_apply_gains.click()
            self.assertEqual(frames[-1][1], 0x1d)
            request = client.pending['request_id']
            receive(packet(request=request, expected=2, state=1, requested=(3., 2., .1)))
            self.assertEqual(self.panel.gain_actual[0].text(), '1')
            self.assertEqual(self.panel.gain_edits[0].text(), '3')
            self.assertFalse(self.panel.btn_apply_gains.isEnabled())
            self.assertEqual(frames[-1][1], 0x1e)
            receive(packet(request=request, expected=2, applied=3, revision=3,
                           sample=42, state=2, flags=5,
                           requested=(3., 2., .1), current=(3., 2., .1)))
            self.assertEqual(self.panel.gain_actual[0].text(), '3')
            self.assertFalse(self.panel.btn_apply_gains.isEnabled())
            self.assertIn('已应用', self.panel.transaction_status.text())
            self.assertEqual(sum(cmd == 0x1d for _, cmd, _ in frames), 1)
            self.assertEqual(self.sent, [])
        finally:
            client.disconnected()
            tracker.end_session()
            client.deleteLater()
            tracker.deleteLater()


if __name__ == '__main__':
    unittest.main()
