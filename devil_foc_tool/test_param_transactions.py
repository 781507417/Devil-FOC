"""No serial ports: Qt fake-link tests for parameter safety and CLI correlation."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import struct
import unittest
from PyQt5.QtWidgets import QApplication
from PyQt5.QtTest import QTest
import protocol
from param_transactions import ParamTransactions
from param_tab import ParamTab, COL_VALUE
from devil_cli import Device

app = QApplication.instance() or QApplication([])


class TransactionsTest(unittest.TestCase):
    def setUp(self):
        self.sent = []
        def send(cmd, payload):
            seq = (len(self.sent) + 1) & 255
            self.sent.append((seq, cmd, payload))
            return seq
        self.tx = ParamTransactions(send, timeout_ms=30)
        self.tx.strict_seq = True
        self.errors = []
        self.tx.failed.connect(lambda *a: self.errors.append(a))

    def tearDown(self):
        self.tx.cancel()

    def test_bulk_single_flight_and_matching(self):
        for pid in protocol.PARAMS:
            self.tx.read(0, pid)
        self.assertEqual(len(self.sent), 1)
        for pid in protocol.PARAMS:
            seq = self.sent[-1][0]
            size = len(self.sent)
            self.tx.on_value(seq + 1, 0, pid, 1)
            self.tx.on_value(seq, 1, pid, 1)
            self.tx.on_value(seq, 0, pid + 100, 1)
            self.assertEqual(len(self.sent), size)
            self.tx.on_value(seq, 0, pid, 1)
        self.assertEqual(len(self.sent), len(protocol.PARAMS))
        self.assertFalse(self.tx.busy)

    def test_write_requires_ack_and_matching_readback(self):
        confirmed = []
        self.tx.write_confirmed.connect(lambda *a: confirmed.append(a))
        self.tx.write(0, 0x0101, 0.25, 'edit1')
        self.tx.on_value(1, 0, 0x0101, .25)
        self.assertFalse(confirmed)
        self.tx.on_ack(99, True, 0)
        self.assertEqual(len(self.sent), 1)
        self.tx.on_ack(1, True, 0)
        self.assertEqual(self.sent[-1][1], protocol.CMD_PARAM_GET)
        self.tx.on_value(2, 0, 0x0101, .25)
        self.assertEqual(confirmed, [(0, 0x0101, .25, 'edit1')])

    def test_timeout_never_retries_write_cancels_batch(self):
        self.tx.write(0, 0x0101, 1)
        self.tx.write(0, 0x0102, 2)
        QTest.qWait(60)
        self.assertEqual(len(self.sent), 1)
        self.assertEqual(len(self.errors), 2)
        self.assertFalse(self.tx.busy)
        self.tx.on_ack(1, True, 0)
        self.assertEqual(len(self.sent), 1)

    def test_nak_and_readback_mismatch(self):
        self.tx.write(0, 0x0101, 1)
        self.tx.on_ack(1, False, protocol.CODE_READONLY)
        self.assertFalse(self.tx.busy)
        self.tx.write(0, 0x0101, 1)
        self.tx.on_ack(2, True, 0)
        self.tx.on_value(3, 0, 0x0101, 2)
        self.assertEqual(len(self.errors), 2)
        self.assertFalse(self.tx.busy)

    def test_legacy_zero_sequence_and_bounds(self):
        self.tx.strict_seq = False
        self.tx.read(1, 0x0101)
        self.tx.on_value(0, 1, 0x0101, 1)
        self.assertFalse(self.tx.busy)
        for i in range(100):
            self.tx.write(0, 0x0101, i)
        self.assertEqual(len(self.tx.queue), 95)
        self.assertEqual(len(self.sent), 2)
        self.assertEqual(len(self.errors), 4)

    def test_gui_edit_survives_reads_failures_and_newer_edit(self):
        tab = ParamTab(2)
        tab.bind_transactions(self.tx)
        row = tab._row_pids.index(0x0101)
        item = tab.table.item(row, COL_VALUE)
        item.setText('0.5')
        tab.on_param_value(0, 0x0101, .1)
        self.assertEqual(item.text(), '0.5')
        tab._write_modified()
        self.assertIn(0x0101, tab._pending_writes)
        item.setText('0.6')
        self.tx.on_ack(1, True, 0)
        self.tx.on_value(2, 0, 0x0101, .5)
        self.assertEqual(item.text(), '0.6')
        self.assertIn(0x0101, tab._pending_writes)
        tab._write_modified()
        self.tx.on_ack(3, False, protocol.CODE_VALUE)
        self.assertEqual(item.text(), '0.6')
        tab._write_modified()
        self.tx.on_ack(4, True, 0)
        self.tx.on_value(5, 0, 0x0101, .6)
        self.assertNotIn(0x0101, tab._pending_writes)
        tab.close()

    def test_motor_switch_cancels_and_resets_display(self):
        tab = ParamTab(2)
        tab.bind_transactions(self.tx)
        tab._read_all()
        tab.motor_combo.setCurrentIndex(1)
        self.assertEqual(self.tx.active['motor'], 1)
        self.tx.on_value(1, 0, self.tx.active['pid'], 999)
        self.assertEqual(tab.table.item(0, COL_VALUE).text(), '-')
        tab.close()


class CliTest(unittest.TestCase):
    def test_response_matches_seq_motor_pid_not_ack(self):
        dev = Device(None)
        dev.strict_seq = True
        request = protocol.payload_param_get(1, 0x0101)
        dev.rx = [(4, protocol.RSP_PARAM_VALUE, struct.pack('<BHf', 1, 0x0101, 9)),
                  (5, protocol.RSP_PARAM_VALUE, struct.pack('<BHf', 0, 0x0101, 8)),
                  (5, protocol.RSP_PARAM_VALUE, struct.pack('<BHf', 1, 0x0102, 7)),
                  (5, protocol.RSP_ACK, bytes([5, 0]))]
        self.assertIsNone(dev._match_response(5, (protocol.RSP_PARAM_VALUE,), protocol.CMD_PARAM_GET, request))
        dev.rx.append((5, protocol.RSP_PARAM_VALUE, struct.pack('<BHf', 1, 0x0101, .5)))
        response = dev._match_response(5, (protocol.RSP_PARAM_VALUE,), protocol.CMD_PARAM_GET, request)
        self.assertEqual(protocol.parse_param_value(response[1]), (1, 0x0101, .5))

    def test_cli_simulated_handshake_and_write_readback(self):
        from test_loopback import make_pair, FirmwareEmulator
        host, peer = make_pair()
        emulator = FirmwareEmulator(peer)
        emulator.start()
        try:
            dev = Device(host)
            self.assertTrue(dev.param_set(1, 0x0101, .375))
            self.assertTrue(dev.strict_seq)
            self.assertAlmostEqual(dev.param_get(1, 0x0101), .375)
            self.assertIs(dev.telem_config(1, 1, 10), True)
            self.assertTrue(all(t['motor'] == 1 for t in dev.collect_telemetry(.08, 1)))
        finally:
            emulator.stop()
            emulator.join(1)
            host.close()
            peer.close()

    def test_identify_ui_gates_and_requires_explicit_yes(self):
        from diag_tab import DiagTab
        from unittest.mock import patch
        from PyQt5.QtWidgets import QMessageBox
        tab = DiagTab(2)
        sent = []
        tab.action_requested.connect(lambda *a: sent.append(a))
        tab.set_operational(True)
        tab.set_firmware('1.2.0')
        self.assertFalse(tab.btn_identify.isEnabled())
        tab.set_firmware('1.3.0')
        self.assertTrue(tab.btn_identify.isEnabled())
        tab.motor_combo.setCurrentIndex(1)
        self.assertFalse(tab.btn_identify.isEnabled())
        tab.motor_combo.setCurrentIndex(0)
        with patch.object(QMessageBox, 'warning', return_value=QMessageBox.No):
            tab._identify()
        self.assertFalse(sent)
        with patch.object(QMessageBox, 'warning', return_value=QMessageBox.Yes):
            tab._identify()
        self.assertEqual(sent, [(0, protocol.ACTION_IDENTIFY)])
        tab.set_operational(False)
        self.assertFalse(tab.btn_identify.isEnabled())
        self.assertFalse(tab.auto_check.isChecked())
        tab.close()

    def test_current_scale_bounds(self):
        self.assertAlmostEqual(protocol.param_parse_input(0x0128, '0.080586'), .080586)
        for bad in ('0', '1e-7', '1.01', 'nan', 'inf'):
            with self.assertRaises(ValueError):
                protocol.param_parse_input(0x0128, bad)


if __name__ == '__main__':
    unittest.main()
