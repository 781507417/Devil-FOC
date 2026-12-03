"""Read-only integration review regressions; no transport opens or motor output.

These specify safety/integrity behaviour for the parent integration to enforce.
"""
import json
import os
import struct
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
os.environ.setdefault('QT_QPA_FONTDIR', 'C:\\Windows\\Fonts')
from PyQt5.QtWidgets import QApplication, QMessageBox
import protocol
from command_tracker import CommandTracker
from comm_tab import CommTab
from main import MainWindow

APP = QApplication.instance() or QApplication([])


class IntegrationReviewTests(unittest.TestCase):
    def test_late_transmitted_before_queue_time_ignored(self):
        now = [100.0]
        tracker = CommandTracker(lambda cmd, payload, **kwargs: kwargs['seq'], clock=lambda: now[0])
        tracker.timer.stop()
        tracker.begin_session(7)
        seq = tracker.submit(protocol.CMD_SET_TARGET, protocol.payload_set_target(0, 0, .3))
        tracker.on_transmitted(7, seq, protocol.CMD_SET_TARGET, 99.0)
        self.assertIsNone(tracker.pending[seq]['sent_at'], 'old event must not timestamp a newer same-seq request')
        tracker.end_session()

    def test_wrong_command_cancellation_ignored(self):
        tracker = CommandTracker(lambda cmd, payload, **kwargs: kwargs['seq'])
        tracker.timer.stop()
        tracker.begin_session(3)
        seq = tracker.submit(protocol.CMD_PARAM_GET, protocol.payload_param_get(0, 0x0101))
        tracker.on_cancelled(3, seq, protocol.CMD_SET_TARGET)
        self.assertIn(seq, tracker.pending, 'unrelated cancelled command must not cancel this request')
        tracker.end_session()

    def test_report_serialization_failure_does_not_truncate_existing(self):
        tab = CommTab()
        tab.timer.stop()
        tab.latest = {'unsupported_test_object': object()}
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'existing.json'
            original = '{"previous": "valid report"}'
            path.write_text(original, encoding='utf-8')
            try:
                tab.export_report(path)
            except (TypeError, ValueError, OSError):
                self.assertEqual(path.read_text(encoding='utf-8'), original,
                                 'failed serialization must leave prior report intact')
            else:
                # Sanitizing invalid values with explicit markers is also acceptable,
                # but the result must be complete strict JSON, never bare NaN.
                text = path.read_text(encoding='utf-8')
                self.assertNotIn(': NaN', text)
                json.loads(text)
        tab.close()

    def test_report_keeps_nonfinite_evidence_as_json_strings(self):
        tab = CommTab()
        tab.timer.stop()
        tab.latest = {'values': [float('nan'), float('inf'), -float('inf')]}
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'report.json'
            tab.export_report(path)
            self.assertEqual(json.loads(path.read_text(encoding='utf-8'))['values'], ['nan', 'inf', '-inf'])
        tab.close()

    def test_report_replace_error_preserves_old_file(self):
        tab = CommTab()
        tab.timer.stop()
        tab.latest = {'new': 'report'}
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'report.json'
            path.write_text('{"original":true}', encoding='utf-8')
            with patch('comm_tab.os.replace', side_effect=OSError('simulated replace failure')):
                with self.assertRaises(OSError):
                    tab.export_report(path)
            self.assertEqual(path.read_text(encoding='utf-8'), '{"original":true}')
            self.assertEqual([p.name for p in Path(folder).iterdir()], ['report.json'])
        tab.close()

    def test_hidden_poll_does_not_rebuild_unchanged_table(self):
        tab = CommTab()
        tab.timer.stop()
        tab.on_command(dict(generation=1, seq=1, queued_at=1.0, label='user', phase='queued', quiet=False))
        tab._refresh()
        with patch.object(tab.table, 'setItem', wraps=tab.table.setItem) as setter:
            tab.on_command(dict(generation=1, seq=2, queued_at=2.0, label='poll', phase='queued', quiet=True))
            tab._refresh()
            self.assertEqual(setter.call_count, 0)
        tab.close()

    def test_invalid_info_axis_count_rejected_before_allocation(self):
        window = MainWindow(refresh_ports=False)
        with patch.object(window.scope_tab, 'apply_motor_count') as allocate:
            window._on_response(dict(response_cmd=protocol.RSP_INFO,
                                     response_payload=bytes((1, 255, 1, 3, 0)),
                                     received_at=time.perf_counter(), seq=1))
            self.assertFalse(window._ready)
            allocate.assert_not_called()
        window.close()

    def test_nonfinite_status_cannot_authorize_start(self):
        window = MainWindow(refresh_ports=False)
        panel = window.control_tab.panels[0]
        sent = []
        panel.action_requested.connect(lambda *args: sent.append(args))
        values = [0.0] * 18
        values[protocol.STATUS_FLOAT_KEYS.index('vbus')] = float('nan')
        payload = struct.pack('<BBBIBI', 0, 0, 0, 0, 7, 1) + struct.pack('<18fI', *values, 0)
        with patch.object(QMessageBox, 'warning', return_value=QMessageBox.Ok), \
             patch.object(QMessageBox, 'question', return_value=QMessageBox.No):
            window._on_response(dict(response_cmd=protocol.RSP_STATUS,
                                     response_payload=payload, received_at=time.perf_counter(), seq=1))
            panel._start_clicked()
        window.close()
        self.assertEqual(sent, [], 'NaN status must not qualify as a fresh healthy START authorization')


if __name__ == '__main__':
    unittest.main()
