"""CLI runs through the real binary request path on memory endpoints."""
import contextlib
import io
import struct
import unittest
import protocol as p
from devil_cli import Device, cmd_ident
from test_loopback import make_pair, FirmwareEmulator


class JobEmulator(FirmwareEmulator):
    FW_VERSION = (1, 4, 0)
    def __init__(self, transport):
        super().__init__(transport)
        self.job_id = 0
        self.drop_start = False

    def _job(self, state=3):
        return p.encode('JOB', (7, self.job_id, 1, 0, state, 7, 0, 12, 13, 100, 1000, 3, 9))

    def _handle(self, seq, cmd, payload):
        if cmd == p.CMD_GET_CAPS:
            self._send(p.RSP_CAPS, p.encode('CAPS', (7, 1, 31, 1, 1, 13, 1, 1, 0, 0)))
        elif cmd in (p.CMD_CONFIG_STATUS, p.CMD_APPLY_ALGORITHMS):
            self._send(p.RSP_CONFIG, p.encode('CONFIG', (7, 1, 1, 0, 2, 0, 0, 0, 0, 0)))
        elif cmd == p.CMD_AUTOTUNE_START:
            self.job_id = int.from_bytes(payload[5:9], 'little')
            if not self.drop_start:
                self._send(p.RSP_JOB, self._job())
        elif cmd in (p.CMD_GET_JOB, p.CMD_CANCEL_JOB):
            self._send(p.RSP_JOB, self._job(5 if cmd == p.CMD_CANCEL_JOB else 3))
        else:
            super()._handle(seq, cmd, payload)


class JobsCliTests(unittest.TestCase):
    def setUp(self):
        host, device = make_pair()
        self.emulator = JobEmulator(device)
        self.emulator.start()
        self.dev = Device(host)

    def tearDown(self):
        self.emulator.running = False
        self.emulator.join(1)
        self.dev.port.close()

    def test_autotune_lost_acceptance_queries_same_job_once(self):
        self.assertTrue(hasattr(self.dev, 'autotune'), 'CLI autotune missing')
        self.emulator.drop_start = True
        report = self.dev.autotune(0, False, request_id=9, timeout=2)
        self.assertEqual(report['outcome'], 'succeeded')
        self.assertEqual(sum(cmd == p.CMD_AUTOTUNE_START for cmd, _ in self.emulator.received), 1)
        queries = [payload for cmd, payload in self.emulator.received if cmd == p.CMD_GET_JOB]
        self.assertEqual(queries[0], bytes.fromhex('0700000009000000'))

    def test_cli_filters_wrong_boot_and_page(self):
        self.dev.strict_seq = True
        request = struct.pack('<II', 7, 9)
        wrong = p.encode('JOB', (8, 9, 1, 0, 3, 7, 0, 12, 13, 100, 1000, 3, 9))
        self.dev.rx = [(1, p.RSP_JOB, wrong)]
        self.assertIsNone(self.dev._match_response(1, (p.RSP_JOB,), p.CMD_GET_JOB, request))

    def test_ident_uses_binary_action_and_diag_only(self):
        with contextlib.redirect_stdout(io.StringIO()):
            result = cmd_ident(self.dev, [])
        self.assertEqual(result, 0)
        self.assertIn((p.CMD_MOTOR_ACTION, bytes((0, p.ACTION_IDENTIFY))), self.emulator.received)
        self.assertEqual(self.emulator.text_lines, [])


if __name__ == '__main__':
    unittest.main()
