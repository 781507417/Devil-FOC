"""Offline bounded-buffer/slow-disk tests. No serial ports or motor actions."""
import csv
import io
import os
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
os.environ.setdefault('QT_QPA_FONTDIR', 'C:\\Windows\\Fonts')
import numpy as np
from PyQt5.QtWidgets import QApplication
import protocol
from capture import CaptureRecorder, FIELDS
from capture_tab import CaptureTab
from console_tab import ConsoleTab, MAX_LINES, MAX_PENDING
import scope_tab
from scope_tab import ScopeTab

APP = QApplication.instance() or QApplication([])


def sample(seq, motor=0):
    return dict(motor=motor, mask=1, iq_a=float(seq), rx_monotonic=100.0 + seq * .001,
                sample_seq=seq)


class GatedFile(io.StringIO):
    def __init__(self, gate, fail=False):
        super().__init__()
        self.gate = gate
        self.fail = fail
        self.entered = threading.Event()

    def write(self, text):
        self.entered.set()
        if not self.gate.wait(3):
            raise OSError('test disk gate timeout')
        if self.fail:
            raise OSError('simulated disk full')
        return super().write(text)


class RecorderTests(unittest.TestCase):
    def test_exclusive_csv_all_channels_and_fixed_time(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'data.csv'
            rec = CaptureRecorder(queue_capacity=64)
            self.assertTrue(rec.start(path))
            for i in range(20):
                self.assertTrue(rec.enqueue(sample(i, i % 2)))
            self.assertTrue(rec.stop(2))
            with path.open(newline='', encoding='utf-8') as f:
                reader = csv.DictReader(f)
                self.assertEqual(tuple(reader.fieldnames), FIELDS)
                rows = list(reader)
            self.assertEqual(len(rows), 20)
            self.assertEqual(rows[3]['motor'], '1')
            self.assertEqual(rows[3]['sample_seq'], '3')
            self.assertAlmostEqual(float(rows[3]['time_s']), .003)
            self.assertEqual(rows[3]['speed'], '')
            original = path.read_bytes()
            self.assertFalse(rec.start(path))
            self.assertIn('FileExistsError', rec.snapshot()['error'])
            self.assertEqual(path.read_bytes(), original)

    def test_slow_disk_enqueue_bounded_and_stop_timeout(self):
        gate = threading.Event()
        stream = GatedFile(gate)
        rec = CaptureRecorder(queue_capacity=4, opener=lambda *a, **k: stream)
        try:
            self.assertTrue(rec.start('unused'))
            self.assertTrue(stream.entered.wait(1))
            t0 = time.perf_counter()
            accepted = sum(rec.enqueue(sample(i)) for i in range(1000))
            duration = time.perf_counter() - t0
            self.assertEqual(accepted, 4)
            self.assertEqual(rec.snapshot()['dropped'], 996)
            self.assertLess(duration, 1.0)  # broad simulated regression bound, not performance guarantee
            self.assertFalse(rec.stop(.001))
            self.assertEqual(rec.snapshot()['state'], 'stopping')
            self.assertFalse(rec.start('other'))
        finally:
            gate.set()
            self.assertTrue(rec.stop(2))
        self.assertEqual(rec.snapshot()['written'], 4)

    def test_disk_error_visible_and_accepted_loss_counted(self):
        gate = threading.Event()
        stream = GatedFile(gate, fail=True)
        rec = CaptureRecorder(queue_capacity=8, opener=lambda *a, **k: stream)
        rec.start('unused')
        self.assertTrue(stream.entered.wait(1))
        for i in range(5):
            rec.enqueue(sample(i))
        gate.set()
        self.assertTrue(rec.stop(2))
        state = rec.snapshot()
        self.assertEqual(state['state'], 'error')
        self.assertIn('disk full', state['error'])
        self.assertEqual(state['dropped'], 5)
        self.assertFalse(rec.enqueue(sample(6)))

    def test_slow_open_does_not_block_enqueue_or_duplicate_start(self):
        gate = threading.Event()
        entered = threading.Event()
        def slow_open(*args, **kwargs):
            entered.set()
            gate.wait(2)
            return io.StringIO()
        rec = CaptureRecorder(opener=slow_open)
        worker = threading.Thread(target=rec.start, args=('unused',))
        worker.start()
        self.assertTrue(entered.wait(1))
        try:
            before = time.perf_counter()
            self.assertFalse(rec.enqueue(sample(1)))
            self.assertLess(time.perf_counter() - before, .5)
            self.assertFalse(rec.start('other'))
            self.assertFalse(rec.stop(.001))
        finally:
            gate.set()
            worker.join(2)
        self.assertFalse(worker.is_alive())
        self.assertTrue(rec.stop(1))

    def test_invalid_timestamp_and_restart(self):
        with tempfile.TemporaryDirectory() as folder:
            rec = CaptureRecorder()
            self.assertTrue(rec.start(Path(folder) / 'one.csv'))
            invalid = sample(1)
            invalid['rx_monotonic'] = float('nan')
            self.assertFalse(rec.enqueue(invalid))
            self.assertEqual(rec.snapshot()['invalid'], 1)
            self.assertTrue(rec.stop(2))
            self.assertTrue(rec.start(Path(folder) / 'two.csv'))
            self.assertTrue(rec.enqueue(sample(2)))
            self.assertTrue(rec.stop(2))
            self.assertEqual(rec.snapshot()['written'], 1)
            self.assertEqual(rec.snapshot()['dropped'], 0)


class ScopeTests(unittest.TestCase):
    def setUp(self):
        self.cap_patch = patch.object(scope_tab, 'MAX_POINTS', 256)
        self.cap_patch.start()
        self.tab = ScopeTab(2)
        self.tab._redraw_timer.stop()
        self.tab.window_spin.setValue(200)
        self.tab._window = 200

    def tearDown(self):
        self.tab.close()
        self.tab.deleteLater()
        self.cap_patch.stop()

    def test_wrap_clamps_history_and_data_slice(self):
        self.tab.on_telemetry_batch([sample(i) for i in range(800)])
        self.tab._offset = 700
        self.tab._redraw()
        self.assertEqual(self.tab.slider.maximum(), 56)
        self.assertEqual(self.tab._offset, 56)
        self.assertEqual(self.tab._slice(0, 'iq_a', 0, 800).tolist(), list(map(float, range(544, 800))))
        xs, ys = self.tab._curves['iq_a'].getData()
        self.assertEqual(len(ys), 200)
        self.assertEqual(ys[0], 544)
        self.assertEqual(ys[-1], 743)

    def test_divider_does_not_retime_history_and_no_redundant_redraw(self):
        self.tab.on_telemetry_batch([sample(i) for i in range(10)])
        self.tab._redraw()
        xs, _ys = self.tab._curves['iq_a'].getData()
        old = xs.copy()
        with patch.object(self.tab._curves['iq_a'], 'setData', wraps=self.tab._curves['iq_a'].setData) as draw:
            self.tab._redraw()
            self.assertEqual(draw.call_count, 0)
        self.tab.divider_spin.setValue(20)
        self.tab._view_revision += 1
        self.tab._redraw()
        np.testing.assert_array_equal(self.tab._curves['iq_a'].getData()[0], old)

    def test_switch_axis_requires_old_stop_ack_first(self):
        sent = []
        self.tab.telem_config_requested.connect(lambda *args: sent.append(args))
        self.tab.start_btn.setChecked(True)
        first = sent[-1]
        self.assertIsNone(self.tab._active_config)
        self.tab.telem_config_result(*first, True)
        self.tab.motor_combo.setCurrentIndex(1)
        self.assertEqual(sent[-1], (0, 0, 1))
        self.assertEqual(len(sent), 2)
        self.tab.telem_config_result(0, 0, 1, True)
        self.assertEqual(sent[-1][0], 1)
        self.assertNotEqual(sent[-1][1], 0)
        self.tab.telem_config_result(*sent[-1], False, 'timeout')
        self.assertIn('未确认', self.tab.stream_label.text())
        self.assertEqual(len(sent), 3)
        self.assertTrue(self.tab.start_btn.isChecked())
        self.tab.start_btn.setChecked(False)
        self.assertEqual(sent[-1], (1, 0, 1))
        self.tab.telem_config_result(1, 0, 1, True)
        self.assertIsNone(self.tab._uncertain_motor)

    def test_zero_mask_does_not_repeat_config(self):
        sent = []
        self.tab.telem_config_requested.connect(lambda *args: sent.append(args))
        for box in self.tab.channel_boxes.values():
            box.setChecked(False)
        self.tab.start_btn.setChecked(True)
        self.assertEqual(sent, [])
        self.assertFalse(self.tab.start_btn.isChecked())

    def test_axis_rate_counts_separate(self):
        self.tab.on_telemetry_batch([sample(i, 0) for i in range(12)] + [sample(i, 1) for i in range(7)])
        self.assertEqual(self.tab._rate_counts, {0: 12, 1: 7})
        with patch('scope_tab.time.perf_counter', return_value=self.tab._last_rate_time + 1):
            self.tab._update_rate()
        self.assertEqual(self.tab._rates, {0: 12, 1: 7})


class ConsoleCaptureUiTests(unittest.TestCase):
    def test_console_plain_bounded_batch_pause_filter(self):
        tab = ConsoleTab()
        tab._timer.stop()
        tab.append_text('<img src="invalid"> & <b>literal</b>')
        self.assertEqual(tab.log.toPlainText(), '')
        tab.flush_pending()
        self.assertIn('<b>literal</b>', tab.log.toPlainText())
        tab.pause_check.setChecked(True)
        frozen = tab.log.toPlainText()
        for i in range(10000):
            tab.append_text('row-%d' % i)
        self.assertEqual(len(tab._pending), MAX_PENDING)
        for _ in range(10):
            tab.flush_pending()
        self.assertEqual(tab.log.toPlainText(), frozen)
        self.assertGreater(tab._dropped, 0)
        tab.pause_check.setChecked(False)
        tab.filter_edit.setText('9999')
        self.assertIn('row-9999', tab.log.toPlainText())
        self.assertNotIn('row-9998', tab.log.toPlainText())
        self.assertLessEqual(tab.log.blockCount(), MAX_LINES)
        changes = []
        tab.raw_enabled_changed.connect(changes.append)
        tab.hex_check.setChecked(True)
        self.assertEqual(changes, [True])
        tab.clear()
        self.assertEqual(tab.log.toPlainText(), '')
        self.assertEqual(len(tab._pending), 0)
        tab.close()

    def test_capture_preview_bounded_not_duplicate_recording(self):
        recorder = CaptureRecorder()
        tab = CaptureTab(recorder=recorder)
        tab._timer.stop()
        with tempfile.TemporaryDirectory() as folder:
            recorder.start(Path(folder) / 'record.csv')
            for i in range(10):
                recorder.enqueue(sample(i))
            tab.on_telemetry_batch([sample(i) for i in range(5000)])
            self.assertEqual(len(tab._preview), 1)
            self.assertEqual(tab._preview_skipped, 4999)
            tab._refresh()
            self.assertLessEqual(tab.preview.blockCount(), 500)
            self.assertTrue(tab.close_recording(2))
            self.assertEqual(recorder.snapshot()['written'], 10)
        tab.close()


if __name__ == '__main__':
    unittest.main()
