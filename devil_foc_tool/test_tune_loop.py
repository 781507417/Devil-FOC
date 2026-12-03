"""Offline regression: no serial port is opened, no hardware commands sent."""
import contextlib
import io
import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import protocol
import tune_loop as tune


class FakeDevice:
    def __init__(self, fail=None):
        self.fail = fail
        self.calls = []
        self.count = 0
        self.state = 0

    def status(self, motor):
        return dict(command_count=self.count, last_command_ok=True,
                    state=self.state, faults=0, calibrated=True, aligned=True,
                    vbus=24.0, motor=motor)

    def action(self, motor, action):
        self.calls.append(('action', motor, action))
        if self.fail == 'start' and action == protocol.ACTION_START:
            raise OSError('link unplugged')
        self.count += 1
        self.state = 3 if action == protocol.ACTION_START else 0
        return True

    def target(self, motor, mode, value):
        self.calls.append(('target', motor, mode, value))
        self.count += 1
        return self.fail != 'target'

    def telem_config(self, motor, mask, divider):
        self.calls.append(('telem', motor, mask))
        return True

    def collect_telemetry(self, seconds, motor):
        return [] if self.fail == 'baseline' else [{'motor': motor, 'iq_a': 0.0}]

    def _drain_telemetry(self, out):
        pass


class TuneTests(unittest.TestCase):
    def test_never_settles(self):
        result = tune.step_metrics([0, 1, 2], [0, 0.5, 0.8], 1, 0)
        self.assertIsNone(result['settle'])
        self.assertEqual(result['overshoot'], 0)

    def test_already_in_band(self):
        result = tune.step_metrics([0, 1, 2], [1, 1, 1], 1, 0)
        self.assertEqual(result['settle'], 0)

    def test_last_excursion_and_negative_step(self):
        result = tune.step_metrics([0, 1, 2, 3, 4], [0, -1.2, -1, -1, -1], -1, 0)
        self.assertEqual(result['settle'], 2)
        self.assertAlmostEqual(result['overshoot'], 20)

    def test_single_final_sample_not_settled(self):
        self.assertIsNone(tune.step_metrics([0, 1, 2], [0, .2, 1], 1, 0)['settle'])

    def test_reject_invalid_samples(self):
        for times, values in [([0, 0], [0, 1]), ([0, 1], [0, math.nan]), ([0], [0, 1])]:
            with self.assertRaises(ValueError):
                tune.step_metrics(times, values, 1, 0)

    def test_offline_csv_never_opens_serial(self):
        with tempfile.TemporaryDirectory() as folder:
            csv = Path(folder) / 'trace.csv'
            out = Path(folder) / 'result.json'
            csv.write_text('time_s,iq_a\n0,0\n1,1\n2,1\n3,1\n', encoding='utf-8')
            with patch.object(tune, 'open_serial', side_effect=AssertionError('serial forbidden')):
                self.assertEqual(tune.main(['--analyze', str(csv), '--target', '1', '--json-out', str(out)]), 0)
            self.assertTrue(out.is_file())

    def test_failure_paths_always_attempt_stop_and_disable_stream(self):
        for failure in ('target', 'start', 'baseline'):
            device = FakeDevice(failure)
            with self.assertRaises((RuntimeError, OSError)):
                tune.run_current_step(device, 0, .3)
            self.assertEqual(device.calls[-2:], [('action', 0, protocol.ACTION_STOP), ('telem', 0, 0)])
            if failure in ('target', 'baseline'):
                self.assertNotIn(('action', 0, protocol.ACTION_START), device.calls)

    def test_nonfinite_baseline_never_starts(self):
        device = FakeDevice()
        with patch.object(device, 'collect_telemetry', return_value=[{'motor': 0, 'iq_a': math.nan}]):
            with self.assertRaisesRegex(RuntimeError, '基线'):
                tune.run_current_step(device, 0, .3)
        self.assertNotIn(('action', 0, protocol.ACTION_START), device.calls)
        self.assertEqual(device.calls[-2:], [('action', 0, protocol.ACTION_STOP), ('telem', 0, 0)])

    def test_keyboard_interrupt_cleans_up(self):
        device = FakeDevice()
        with patch.object(tune, '_collect', side_effect=KeyboardInterrupt):
            with self.assertRaises(KeyboardInterrupt):
                tune.run_current_step(device, 0, .3)
        self.assertEqual(device.calls[-2:], [('action', 0, protocol.ACTION_STOP), ('telem', 0, 0)])

    def test_success_cleans_up(self):
        device = FakeDevice()
        samples = [(0, {'iq_a': 0}), (.1, {'iq_a': .3}), (.2, {'iq_a': .3})]
        with patch.object(tune, '_collect', return_value=samples):
            self.assertIsNotNone(tune.run_current_step(device, 0, .3))
        self.assertEqual(device.state, 0)

    def test_command_rejected_after_ack(self):
        device = FakeDevice()
        with patch.object(device, 'status', return_value=dict(faults=0, state=0,
                          command_count=2, last_command_ok=False)):
            with self.assertRaisesRegex(RuntimeError, 'ISR'):
                tune.wait_command(device, 0, 1)

    def test_readonly_default_sends_no_actions(self):
        device = FakeDevice()
        device.info = lambda: {'motors': 1}
        device.diag = lambda motor: {'board_fault': 0, 'ident_state': 0}
        device.param_get = lambda motor, pid: .1
        transport = type('Transport', (), {'close': lambda self: None})()
        with patch.object(tune, 'open_serial', return_value=transport), patch.object(tune, 'Device', return_value=device):
            self.assertEqual(tune.main(['-p', 'FAKE']), 0)
        self.assertEqual(device.calls, [])


if __name__ == '__main__':
    unittest.main()
