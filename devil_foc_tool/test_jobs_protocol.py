"""Offline wire fixtures, independently derived from the frozen LE contract."""
import struct
import unittest
import protocol as p


class JobProtocolTests(unittest.TestCase):
    def test_start_and_atomic_algorithms_golden_payloads(self):
        self.assertTrue(hasattr(p, 'CMD_AUTOTUNE_START'), 'new job protocol missing')
        self.assertEqual(p.encode('AUTOTUNE_START', (0x12345678, 0, 0x01020304, 0, 1, 9)),
                         bytes.fromhex('785634120004030201000109000000'))
        self.assertEqual(p.encode('APPLY_ALGORITHMS', (0x12345678, 0, 2, 1, 0, 9)),
                         bytes.fromhex('785634120002010009000000'))

    def test_pages_are_exact_length_and_signed_direction(self):
        self.assertTrue(hasattr(p, 'parse_job_result'), 'result decoder missing')
        summary = bytes.fromhex('7856341204030201000d07ff01070101') + struct.pack('<7fI', .1, .2, 7, .01, .02, .03, .04, 123)
        self.assertEqual(len(summary), 48)
        self.assertEqual(p.parse_job_result(summary)['old_dir'], -1)
        for bad in (summary[:-1], summary + b'\0', summary[:8] + b'\x0e' + summary[9:]):
            with self.assertRaises(ValueError):
                p.parse_job_result(bad)

    def test_legacy_layouts_remain_unchanged(self):
        self.assertEqual(len(p.encode('INFO', (1, 1, 1, 4, 0))), 5)
        self.assertEqual(len(p.encode('STATUS', [0] * 25)), 88)
        self.assertEqual(len(p.encode('DIAG', [0] * 16)), 47)

    def test_invalid_job_state_and_page_identity_do_not_match(self):
        request = bytes.fromhex('070000000900000001')
        candidate = p.encode('JOB_RESULT', (7, 9, 0, 13, 7, -1, 1, 7, 1, 1, .1, .2, 7, .01, .02, .03, .04, 123))
        self.assertFalse(p.job_reply_matches(p.CMD_GET_JOB_RESULT, request, p.RSP_JOB_RESULT, candidate))
        bad = p.encode('JOB', (7, 9, 1, 0, 9, 5, 0, 2, 13, 30, 100, 2, 0))
        self.assertFalse(p.job_reply_matches(p.CMD_GET_JOB, request[:8], p.RSP_JOB, bad))

    def test_failed_before_identification_keeps_unavailable_new_values(self):
        payload = p.encode('JOB_RESULT', (7, 9, 0, 13, 7, -1, 1, 0, 0, 0, .1, 0, 0, 0, 0, 0, 0, 0))
        self.assertEqual(p.parse_job_result(payload)['new_valid'], 0)

    def test_parameter_input_uses_current_firmware_bounds(self):
        self.assertEqual(p.param_parse_input(0x0109, '100'), 100)
        self.assertEqual(p.param_parse_input(0x012F, '65535'), 65535)
        self.assertGreater(p.param_parse_input(0x0110, '0.000000001'), 0)
        for pid, text in ((0x0109, '101'), (0x012F, '65536'), (0x010E, '0.01'), (0x0110, '0')):
            with self.subTest(pid=pid), self.assertRaises(ValueError):
                p.param_parse_input(pid, text)


if __name__ == '__main__':
    unittest.main()
