"""Offline CLI response, diagnostic interpretation and recorded-CSV checks."""
import json
import math
import os
import tempfile
import unittest
from unittest.mock import patch
import protocol as p
from devil_cli import Device
from diagnostics import explain_diag
from comm_tab import json_safe
from tune_loop import analyze_csv, step_metrics


class ImmediateTransport:
    def __init__(self, short=False):
        self.buffer = b''
        self.calls = 0
        self.short = short

    def write(self, data):
        self.calls += 1
        if self.short:
            return 1
        seq = data[2]
        self.buffer += b'boot ready\r\n' + p.build_frame(p.RSP_INFO, bytes([1, 1, 65, 66, 67]), seq)
        return len(data)

    @property
    def in_waiting(self):
        return len(self.buffer)

    def read(self, count):
        out, self.buffer = self.buffer[:count], self.buffer[count:]
        return out


class HostDiagnosticsTests(unittest.TestCase):
    def test_cli_immediate_response_needs_no_fixed_wait(self):
        device = Device(ImmediateTransport())
        with patch('devil_cli.time.sleep', side_effect=AssertionError('unexpected fixed delay')):
            info = device.info()
        self.assertEqual(info['fw'], '65.66.67')
        self.assertIn('boot ready', device.text)
        self.assertNotIn('ABC', device.text)

    def test_cli_short_write_is_not_retried(self):
        transport = ImmediateTransport(short=True)
        with self.assertRaisesRegex(RuntimeError, '部分写入'):
            Device(transport).info()
        self.assertEqual(transport.calls, 1)

    def test_driver_device_id_is_not_fault_and_voltage_bit_is(self):
        normal = dict(driver_status1=0, driver_status2=1, offset_b=2048, offset_c=2048)
        self.assertIn('未显示已知异常', explain_diag(normal)[0])
        normal['driver_status2'] = 0x81
        self.assertIn('GVDD过压', ' '.join(explain_diag(normal)))

    def test_user_abort_not_reported_as_hardware_failure(self):
        findings = explain_diag(dict(ident_state=3, ident_reason=5, offset_b=math.nan))
        self.assertIn('用户停止', ' '.join(findings))
        self.assertIn('有限数值', ' '.join(findings))

    def test_json_report_keeps_invalid_numeric_evidence(self):
        value = json.loads(json.dumps(json_safe({'feedback': math.nan, 'raw': b'\xaa\x55'}), allow_nan=False))
        self.assertEqual(value['feedback'], 'nan')
        self.assertEqual(value['raw'], 'aa55')

    def test_recorded_csv_filters_axis_blank_channel_and_preserves_duplicate_times(self):
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, 'capture.csv')
            with open(path, 'w', encoding='utf-8') as stream:
                stream.write('time_s,rx_monotonic,motor,iq_a\n0,10,0,0\n0,10,1,99\n'
                             '0,10,0,0.2\n0.5,10.5,0,\n1,11,0,1\n2,12,0,1\n')
            result = analyze_csv(path, 'iq_a', 1, 0, motor=0)
        self.assertEqual(result['motor'], 0)
        self.assertEqual(result['duplicate_timestamps'], 1)
        self.assertEqual(result['skipped_unselected_channel'], 1)
        self.assertEqual(result['time_source'], 'host_receive')
        self.assertEqual(result['overshoot'], 0)
        self.assertEqual(result['n'], 4)

    def test_same_receive_batch_does_not_prove_settling_duration(self):
        result = step_metrics([0, 1, 1], [0, 1, 1], 1, 0)
        self.assertIsNone(result['settle'])
        with self.assertRaises(ValueError):
            step_metrics([1, 0], [0, 1], 1, 0)


if __name__ == '__main__':
    unittest.main()
