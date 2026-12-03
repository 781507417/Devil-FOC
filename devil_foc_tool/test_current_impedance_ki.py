"""Ki protocol and host regressions using matched fake frames and memory ports."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

import struct
import time
import unittest
from unittest.mock import PropertyMock, patch

from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication

import protocol as p
from current_impedance_codec import CAP_CURRENT_IMPEDANCE
from devil_cli import Device
from main import MainWindow
from test_current_impedance import snapshot
from test_live_tuning_panel import state
from test_loopback import FirmwareEmulator, make_pair

APP = QApplication.instance() or QApplication([])
KI = p.MOTOR_PARAM_CURRENT_IMPEDANCE_KI
CAPS = dict(boot=7, contract=1, feature_bits=CAP_CURRENT_IMPEDANCE | 32,
            config_mask=3, tune_mask=0, max_candidates=0, presets=0,
            schema=3, init_reason=0, reserved=0)
CONFIG = dict(boot=7, schema=3, flags=1, boot_load_result=0, ram_revision=2,
              saved_revision=0, generation=0, last_save_result=0, busy=0, reserved=0)


class KiProtocolTests(unittest.TestCase):
    def test_metadata_versions_and_finite_range(self):
        self.assertEqual(p.FW_VERSION, (1, 10, 1))
        self.assertEqual(p.PROTOCOL_VERSION, 1)
        self.assertEqual((KI, p.PARAMS[KI]['unit']), (0x0132, 'A/(rad*s)'))
        self.assertEqual(len(p.PARAMS), 50)
        self.assertEqual(sum(item['group'] in ('电流环', '速度环', '位置环')
                             for item in p.PARAMS.values()), 27)
        self.assertEqual(p.param_parse_input(KI, '0'), 0)
        self.assertEqual(p.param_parse_input(KI, '1000'), 1000)
        for value in ('nan', 'inf', '-inf', '-0.00001', '1000.00001'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                p.param_parse_input(KI, value)
        for version in ('1.8.9', '1.9.0', '1.9.1', '1.10.0', None, 'unknown'):
            self.assertFalse(p.param_supported(KI, version))
        for version in ('1.9.2', '1.9.255', '1.10.1', '1.11.0', '2.0.0'):
            self.assertTrue(p.param_supported(KI, version))


class KiGuiTests(unittest.TestCase):
    def setUp(self):
        self.w = MainWindow(refresh_ports=False)
        self.link_open = patch.object(type(self.w.link), 'is_open', new_callable=PropertyMock,
                                      return_value=True)
        self.link_open.start()
        self.addCleanup(self.link_open.stop)
        self.addCleanup(self.dispose)
        for owner in (self.w.commands, self.w.jobs, self.w.sensorless,
                      self.w.impedance, self.w.current_impedance, self.w.runtime_gains):
            owner.timer.stop()
        for timer in (self.w.poll_timer, self.w.view_timer, self.w.health_timer):
            timer.stop()
        self.sent = []
        self.w.commands.send = self.send
        self.w.commands.begin_session(1)
        self.w.commands.strict_seq = self.w.param_transactions.strict_seq = True
        self.w.jobs.caps = dict(CAPS)
        self.w.jobs.config = dict(CONFIG)
        self.w._ready = True
        self.w._set_operational(True)
        self.set_firmware('1.10.1')
        self.w.live_tuning.mode_combo.setCurrentIndex(self.w.live_tuning.mode_combo.findData(102))
        self.panel = self.w.live_tuning.haptics
        self.set_inputs()

    def dispose(self):
        self.w.close()
        self.w.deleteLater()
        APP.processEvents()

    def set_firmware(self, version):
        self.w._info = dict(proto=1, motors=2, fw=version)
        self.w.param_tab.set_firmware(self.w._info)
        self.w._update_extended_context()

    def set_inputs(self, mode=0):
        revision = self.w.jobs.config['ram_revision']
        for motor in range(2):
            self.w._states[motor] = state(motor, mode=mode)
            self.w.sensorless.statuses[motor] = dict(boot=7, revision=revision, source=0, flags=0,
                observer=0, phase=0, reason=0, run_id=0)
            self.w.sensorless.status_times[motor] = time.perf_counter()
            self.w.current_impedance.on_parameter(motor, 0x0105, 2.)
            self.w.current_impedance.on_parameter(motor, 0x0107, 100.)
        self.w._diagnostics[0] = dict(board_fault=0, ident_state=0, _received_at=time.perf_counter())
        self.w._apply_job_lock()

    def send(self, cmd, payload, **kwargs):
        self.sent.append((kwargs['seq'], cmd, bytes(payload)))
        return kwargs['seq']

    def reply(self, cmd, response, payload, seq=None):
        if seq is None:
            seq, _, _ = next(item for item in reversed(self.sent)
                             if item[1] == cmd and item[0] in self.w.commands.pending)
        now = time.perf_counter()
        self.w.commands.on_transmitted(self.w.commands.generation, seq, cmd, now)
        self.assertTrue(self.w.commands.on_frame(self.w.commands.generation, seq, response,
                                                 payload, now))

    def edit(self, text):
        self.panel.ki_edit.selectAll()
        QTest.keyClicks(self.panel.ki_edit, text)

    def param_reply(self, value, seq=None):
        self.reply(p.CMD_PARAM_GET, p.RSP_PARAM_VALUE,
                   struct.pack('<BHf', 0, KI, value), seq)

    def ack(self):
        seq = self.sent[-1][0]
        self.reply(p.CMD_PARAM_SET, p.RSP_ACK, bytes((seq, 0)), seq)

    def apply_to_readback(self, value='0.1', before=0.):
        self.edit(value)
        self.assertTrue(self.panel.ki_apply_btn.isEnabled(), self.panel.ki_hint.text())
        self.panel.ki_apply_btn.click()
        self.assertEqual(self.sent[-1][1:], (p.CMD_PARAM_GET, struct.pack('<BH', 0, KI)))
        self.param_reply(before)
        self.assertEqual(self.sent[-1][1:], (p.CMD_PARAM_SET, struct.pack('<BHf', 0, KI, float(value))))
        self.ack()
        self.assertIn(0, self.panel._ki_drafts)
        self.assertEqual(self.sent[-1][1], p.CMD_PARAM_GET)

    def target_packet(self, item):
        return snapshot(revision=item['revision'], request=item['request_id'],
                        motor=item['motor'], state=0, flags=13,
                        target=struct.unpack('<7f', item['target'].pack()))

    def test_old_firmware_never_accesses_ki_but_mode5_target_works(self):
        row = self.w.param_tab._row_pids.index(KI)
        for version in ('1.9.0', '1.9.1', '1.10.0'):
            self.set_firmware(version)
            self.assertTrue(self.panel.ki_row.isHidden())
            self.assertTrue(self.w.param_tab.table.isRowHidden(row))
            self.assertIsNone(self.w._send_parameter(p.CMD_PARAM_GET, p.payload_param_get(0, KI)))
            self.assertIsNone(self.w._send_parameter(p.CMD_PARAM_SET, p.payload_param_set(0, KI, 1)))
            self.assertTrue(self.w.current_impedance.supports(0))
        self.assertEqual(self.sent, [])
        self.assertTrue(self.panel.apply())
        item = self.w.current_impedance.pending
        self.reply(0x1F, 0x92, self.target_packet(item))
        self.assertEqual([cmd for _, cmd, _ in self.sent], [0x1F])
        self.assertIn(0, self.panel._proofs)
        for version in ('1.9.2', '1.10.1'):
            self.set_firmware(version)
            self.assertFalse(self.panel.ki_row.isHidden())
            self.assertFalse(self.w.param_tab.table.isRowHidden(row))

    def test_running_axis_keeps_separate_drafts_and_guards_every_axis(self):
        self.w._states[1]['state'] = 3
        self.w._apply_job_lock()
        self.edit('0.15')
        self.assertTrue(self.panel.ki_edit.isEnabled())
        self.assertFalse(self.panel.ki_apply_btn.isEnabled())
        self.panel.set_motor(1)
        self.edit('0.25')
        self.panel.set_motor(0)
        self.assertEqual(self.panel.ki_edit.text(), '0.15')
        self.panel.set_motor(1)
        self.assertEqual(self.panel.ki_edit.text(), '0.25')
        self.panel.set_motor(0)
        self.assertFalse(self.sent)
        for invalid in (dict(state=3), dict(faults=1), dict(_valid=False),
                        dict(output_enabled=True), dict(_received_at=time.perf_counter() - 2.)):
            with self.subTest(invalid=invalid):
                self.set_inputs()
                self.w._states[1].update(invalid)
                self.assertIsNotNone(self.w._ki_write_error(0))
        self.set_inputs()
        self.w.sensorless.statuses[1]['flags'] = 32
        self.assertIsNotNone(self.w._ki_write_error(0))
        self.set_inputs()
        self.w._diagnostics[0]['board_fault'] = 1
        self.assertIsNotNone(self.w._ki_write_error(0))
        self.set_inputs()
        self.w._diagnostics[0]['ident_state'] = 1
        self.assertIsNotNone(self.w._ki_write_error(0))
        self.set_inputs()
        self.assertIsNone(self.w._ki_write_error(0))

    def test_exact_readback_revision_and_fresh_target_get_gate_explicit_start(self):
        self.assertTrue(self.panel.apply())
        self.reply(0x1F, 0x92, self.target_packet(self.w.current_impedance.pending))
        self.set_inputs(mode=5)
        self.assertIsNone(self.panel.start_error())
        self.apply_to_readback()
        self.assertTrue(self.w.jobs.busy)
        self.assertTrue(self.w.runtime_gains.locked)
        self.assertTrue(self.w.sensorless._job_busy)
        self.assertTrue(self.w.current_impedance.locked)
        self.param_reply(.1)
        self.assertIn(0, self.panel._ki_drafts)
        self.assertEqual(self.sent[-1][1], p.CMD_CONFIG_STATUS)
        self.reply(p.CMD_CONFIG_STATUS, p.RSP_CONFIG, p.encode('CONFIG', dict(CONFIG, ram_revision=3)))
        self.assertNotIn(0, self.panel._ki_drafts)
        self.assertIsNotNone(self.panel.start_error())
        self.assertFalse(self.w.jobs.busy)
        self.reply(p.CMD_GET_STATUS, p.RSP_STATUS, p.encode('STATUS', dict(state(mode=5), flags=7)))
        feedback = struct.pack('<III12BII13f', 7, 3, 0, 0, 0, 0, 0, 128, 5, 0,
                               7, 3, 0, 0, 0, 0, 0, *([0.] * 13))
        self.reply(p.CMD_FEEDBACK_STATUS, p.RSP_FEEDBACK_STATE, feedback)
        for pid, value in ((0x0105, 2.), (0x0107, 100.)):
            self.reply(p.CMD_PARAM_GET, p.RSP_PARAM_VALUE, struct.pack('<BHf', 0, pid, value))
        with patch.object(self.w.link, 'send_text') as send:
            self.w._send_text('m0 start')
            send.assert_not_called()
        self.assertTrue(self.panel.apply())
        item = self.w.current_impedance.pending
        self.assertEqual(len(self.sent[-1][2]), 41)
        self.assertEqual(item['revision'], 3)
        packet = self.target_packet(item)
        self.reply(0x1F, 0x92, packet)
        self.assertEqual(self.sent[-1][1:], (0x20, struct.pack('<IB', 7, 0)))
        self.assertIsNotNone(self.panel.start_error())
        self.assertEqual(len(packet), 60)
        target = struct.unpack('<7f', item['target'].pack())
        self.reply(0x20, 0x92, snapshot(revision=3, request=item['request_id'],
                                       state=0, flags=13, target=(1., *target[1:])))
        self.assertIsNotNone(self.panel.start_error())
        self.assertTrue(self.w.current_impedance.read_status(0))
        self.reply(0x20, 0x92, packet)
        self.assertIsNone(self.w.live_tuning._start_error())
        self.assertEqual(sum(cmd == 0x1F for _, cmd, _ in self.sent), 2)
        self.assertFalse(any(cmd == p.CMD_MOTOR_ACTION for _, cmd, _ in self.sent))
        self.w.live_tuning.btn_start.click()
        self.assertEqual(self.sent[-1][1:], (p.CMD_MOTOR_ACTION, bytes((0, p.ACTION_START))))

    def test_one_float32_step_of_error_or_wrong_revision_keeps_draft(self):
        self.apply_to_readback()
        bits = struct.unpack('<I', struct.pack('<f', .1))[0]
        self.param_reply(struct.unpack('<f', struct.pack('<I', bits + 1))[0])
        self.assertFalse(self.w.param_transactions.busy)
        self.assertEqual(self.panel.ki_edit.text(), '0.1')
        self.assertNotIn(p.CMD_CONFIG_STATUS, [cmd for _, cmd, _ in self.sent])
        self.w.jobs.config = dict(CONFIG)
        self.w._update_extended_context()
        self.apply_to_readback()
        self.param_reply(.1)
        self.reply(p.CMD_CONFIG_STATUS, p.RSP_CONFIG, p.encode('CONFIG', dict(CONFIG, ram_revision=4)))
        self.assertFalse(self.w.param_transactions.busy)
        self.assertIn(0, self.panel._ki_drafts)

    def test_noop_and_newer_draft_require_matching_confirmation_token(self):
        self.apply_to_readback(before=.1)
        self.edit('0.2')
        self.param_reply(.1)
        self.reply(p.CMD_CONFIG_STATUS, p.RSP_CONFIG, p.encode('CONFIG', CONFIG))
        self.assertIsNone(self.w.param_transactions.ki_write)
        self.assertEqual(self.panel.ki_edit.text(), '0.2')
        self.assertAlmostEqual(self.panel._ki_values[0], .1)

    def test_stop_during_readback_discards_late_response_and_never_replays(self):
        self.apply_to_readback()
        seq = self.sent[-1][0]
        self.w._send_action(1, p.ACTION_STOP)
        self.param_reply(.1, seq)
        self.assertEqual(self.sent[-1][1:], (p.CMD_MOTOR_ACTION, bytes((1, p.ACTION_STOP))))
        self.assertFalse(self.w.param_transactions.busy)
        self.assertEqual(self.panel.ki_edit.text(), '0.1')
        self.assertEqual(sum(cmd == p.CMD_PARAM_SET for _, cmd, _ in self.sent), 1)

    def test_boot_change_after_ack_rejects_late_value_without_confirmation(self):
        self.apply_to_readback()
        seq = self.sent[-1][0]
        self.w.jobs.caps = dict(CAPS, boot=8)
        self.w.jobs.config = dict(CONFIG, boot=8, ram_revision=0)
        self.w._update_extended_context()
        self.param_reply(.1, seq)
        self.assertFalse(self.w.param_transactions.busy)
        self.assertEqual(self.panel.ki_edit.text(), '0.1')
        self.assertNotIn(0, self.panel._ki_values)
        self.assertEqual(sum(cmd == p.CMD_PARAM_SET for _, cmd, _ in self.sent), 1)

    def test_timeout_reconnect_and_job_lock_keep_draft_without_replay(self):
        self.apply_to_readback()
        self.w.param_transactions._timeout()
        self.assertIn(0, self.panel._ki_drafts)
        self.assertEqual(sum(cmd == p.CMD_PARAM_SET for _, cmd, _ in self.sent), 1)
        self.w.commands.end_session()
        self.w._set_operational(False)
        self.w.commands.begin_session(2)
        self.w.commands.strict_seq = True
        self.w._set_operational(True)
        self.w.jobs.config = dict(CONFIG)
        self.w._update_extended_context()
        self.set_inputs()
        self.assertEqual(self.panel.ki_edit.text(), '0.1')
        self.panel.ki_apply_btn.click()
        self.w.jobs.config = dict(CONFIG, busy=1)
        self.w._update_extended_context()
        self.assertFalse(self.w.param_transactions.busy)
        self.param_reply(0.)
        self.assertIn(0, self.panel._ki_drafts)
        self.assertEqual(sum(cmd == p.CMD_PARAM_SET for _, cmd, _ in self.sent), 1)


class KiEmulator(FirmwareEmulator):
    def __init__(self, port, version):
        super().__init__(port)
        self.FW_VERSION = version
        self.revision = 2
        self.other_axis_state = 0

    def _status_payload(self, motor):
        stopped = 0 if motor == 0 else self.other_axis_state
        return bytes((motor, stopped)) + super()._status_payload(motor)[2:]

    def _diag_payload(self, motor):
        return bytes((motor,)) + bytes(4) + super()._diag_payload(motor)[5:]

    def _handle(self, seq, cmd, payload):
        if cmd == p.CMD_GET_CAPS:
            self._send(p.RSP_CAPS, p.encode('CAPS', CAPS))
        elif cmd == p.CMD_CONFIG_STATUS:
            self._send(p.RSP_CONFIG, p.encode('CONFIG', dict(CONFIG, ram_revision=self.revision)))
        elif cmd in (p.CMD_PARAM_SET, p.CMD_PARAM_GET) and payload[1:3] == struct.pack('<H', KI):
            motor = payload[0]
            if cmd == p.CMD_PARAM_SET:
                value = struct.unpack('<f', payload[3:])[0]
                if not p.ki_readback_matches(value, self.parameters.get((motor, KI), 0.)):
                    self.revision += 1
                self.parameters[motor, KI] = value
                self._ack(seq)
            else:
                self._send(p.RSP_PARAM_VALUE, struct.pack('<BHf', motor, KI,
                                                          self.parameters.get((motor, KI), 0.)))
        else:
            super()._handle(seq, cmd, payload)


class KiCliTests(unittest.TestCase):
    def device(self, version):
        host, peer = make_pair()
        fw = KiEmulator(peer, version)
        fw.start()
        self.addCleanup(host.close)
        self.addCleanup(fw.join, 1)
        self.addCleanup(fw.stop)
        return Device(host), fw

    def test_old_versions_never_receive_ki_get_or_set(self):
        for version in ((1, 9, 0), (1, 9, 1), (1, 10, 0)):
            dev, fw = self.device(version)
            with self.assertRaises(RuntimeError):
                dev.param_get(0, KI)
            with self.assertRaises(RuntimeError):
                dev.param_set(0, KI, .1)
            self.assertEqual([cmd for cmd, _ in fw.received], [p.CMD_PING])

    def test_checks_both_axes_and_confirms_ack_value_and_revision(self):
        dev, fw = self.device((1, 10, 1))
        fw.other_axis_state = 3
        with self.assertRaises(RuntimeError):
            dev.param_set(0, KI, .1)
        self.assertNotIn(p.CMD_PARAM_SET, [cmd for cmd, _ in fw.received])
        fw.other_axis_state = 0
        self.assertTrue(dev.param_set(0, KI, .1))
        self.assertEqual(fw.revision, 3)
        self.assertEqual([cmd for cmd, _ in fw.received][-3:],
                         [p.CMD_PARAM_SET, p.CMD_PARAM_GET, p.CMD_CONFIG_STATUS])
        self.assertNotIn(p.CMD_MOTOR_ACTION, [cmd for cmd, _ in fw.received])


if __name__ == '__main__':
    unittest.main()
