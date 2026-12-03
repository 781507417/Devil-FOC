"""Offline mixed-stream, fairness, buffering, lifecycle and write regressions.
All transports are in-memory objects. No physical serial port is opened.
"""
from collections import deque
import random
import struct
import threading
import time
import unittest
from PyQt5.QtCore import QCoreApplication, Qt

import protocol
from serial_link import SerialLink, text_of
from benchmark_link import MemoryEndpoint, telemetry_frame

APP = QCoreApplication.instance() or QCoreApplication([])


def frame(cmd=protocol.RSP_ACK, payload=b'\x01\x00', seq=1):
    return protocol.build_frame(cmd, payload, seq)


class DecoderTests(unittest.TestCase):
    def test_every_fragment_boundary_hides_binary_payload(self):
        wire = b'BEFORE\r\n' + frame(protocol.RSP_INFO, b'HELLO') + b'AFTER\n'
        for split in range(len(wire) + 1):
            decoder = protocol.MixedStreamDecoder()
            events = decoder.feed(wire[:split], 0) + decoder.feed(wire[split:], .01)
            self.assertEqual(''.join(v for k, v in events if k == 'text'), 'BEFORE\r\nAFTER\n')
            self.assertEqual([v for k, v in events if k == 'frame'], [(1, protocol.RSP_INFO, b'HELLO')])

    def test_bytewise_and_embedded_markers_newlines(self):
        wire = frame(0x90, b'ASCII\xaa\x55\nMORE')
        decoder = protocol.MixedStreamDecoder()
        events = []
        for byte in wire:
            events.extend(decoder.feed(bytes([byte]), 0))
        self.assertEqual(events, [('frame', (1, 0x90, b'ASCII\xaa\x55\nMORE'))])
        self.assertEqual(decoder.buffered_bytes, 0)

    def test_random_fragmentation_and_multiple_frames(self):
        wire = b'hi\n' + b''.join(frame(seq=i) + b'ok\n' for i in range(100))
        decoder = protocol.MixedStreamDecoder()
        rng = random.Random(734)
        events = []
        while wire:
            size = rng.randrange(1, 40)
            events.extend(decoder.feed(wire[:size], 0))
            wire = wire[size:]
        self.assertEqual(len([1 for k, v in events if k == 'frame']), 100)
        self.assertEqual(''.join(v for k, v in events if k == 'text'), 'hi\n' + 'ok\n' * 100)

    def test_bad_crc_drops_printable_payload_and_recovers(self):
        bad = bytearray(frame(protocol.RSP_INFO, b'HELLO'))
        bad[-1] ^= 1
        decoder = protocol.MixedStreamDecoder()
        events = decoder.feed(bytes(bad) + frame(seq=2) + b'OK\n', 0)
        self.assertEqual(decoder.crc_errors, 1)
        self.assertEqual(''.join(v for k, v in events if k == 'text'), 'OK\n')
        self.assertEqual([v[0] for k, v in events if k == 'frame'], [2])

    def test_bad_length_quarantines_and_resyncs(self):
        decoder = protocol.MixedStreamDecoder()
        events = decoder.feed(b'\xaa\x55\x00\x81\xffSECRET' + frame(seq=8), 0)
        self.assertEqual(decoder.length_errors, 1)
        self.assertFalse([v for k, v in events if k == 'text'])
        self.assertEqual([v[0] for k, v in events if k == 'frame'], [8])

    def test_partial_timeout_is_bounded_and_recovers(self):
        decoder = protocol.MixedStreamDecoder(partial_timeout=.1)
        self.assertEqual(decoder.feed(b'\xaa\x55\x00\x81\x70SECRET', 0), [])
        self.assertEqual(decoder.expire(.2), [])
        self.assertEqual(decoder.partial_timeouts, 1)
        events = decoder.feed(b'tail of corrupt binary' + frame(seq=9) + b'OK\n', .3)
        self.assertEqual(''.join(v for k, v in events if k == 'text'), 'OK\n')
        self.assertEqual([v[0] for k, v in events if k == 'frame'], [9])

    def test_timeout_can_recover_nested_good_frame(self):
        decoder = protocol.MixedStreamDecoder(partial_timeout=.1)
        decoder.feed(b'\xaa\x55\x01\x81\x70SECRET' + frame(seq=12), 0)
        self.assertEqual(decoder.expire(.2), [('frame', (12, protocol.RSP_ACK, b'\x01\x00'))])

    def test_large_noise_does_not_accumulate_retained_state(self):
        decoder = protocol.MixedStreamDecoder()
        decoder.feed(b'X' * 100000 + b'\xaa', 0)
        self.assertEqual(decoder.buffered_bytes, 1)
        decoder.expire(1)
        self.assertEqual(decoder.buffered_bytes, 0)

    def test_legacy_frame_parser_and_text_helper(self):
        self.assertEqual(protocol.FrameParser().feed(b'TEXT' + frame()), [(1, protocol.RSP_ACK, b'\x01\x00')])
        self.assertEqual(text_of(b'hi\n' + frame() + b'ok'), 'hi\nok')


class GateEndpoint(MemoryEndpoint):
    def __init__(self, partial=False):
        super().__init__()
        self.entered = threading.Event()
        self.release = threading.Event()
        self.partial = partial
        self.close_ident = None
        self.write_ident = None

    def write(self, data):
        self.write_ident = threading.get_ident()
        self.entered.set()
        if not self.release.wait(2):
            raise OSError('test gate timeout')
        if self.partial:
            return len(data) - 1
        return super().write(data)

    def close(self):
        self.close_ident = threading.get_ident()
        super().close()


class LinkTests(unittest.TestCase):
    def test_buffered_samples_sink_metadata_and_drop_counts(self):
        class TinyLink(SerialLink):
            TELEMETRY_CAPACITY = 3
        link = TinyLink(buffered_telemetry=True)
        legacy = []
        captured = []
        link.telemetry_received.connect(legacy.append, Qt.DirectConnection)
        link.set_telemetry_sink(captured.append)
        link._dispatch(b''.join(telemetry_frame(i) for i in range(5)))
        self.assertEqual(legacy, [])
        self.assertEqual(len(captured), 5)
        self.assertTrue(all('rx_monotonic' in s and 'generation' in s and 'sample_seq' in s for s in captured))
        self.assertEqual([s['sample_seq'] for s in captured], list(range(5)))
        self.assertEqual([s['tseq'] for s in link.drain_telemetry(2)], [2, 3])
        metrics = link.metrics_snapshot()
        self.assertEqual(metrics['telemetry_dropped'], 2)
        self.assertEqual(metrics['telemetry_depth'], 1)
        self.assertEqual(metrics['rx_frames'], 5)

    def test_sink_exception_does_not_kill_dispatch_or_mutate_ring(self):
        link = SerialLink(buffered_telemetry=True)
        def bad(sample):
            sample['iq_a'] = 999
            raise RuntimeError('bad recorder')
        link.set_telemetry_sink(bad)
        link._dispatch(telemetry_frame() * 3)
        self.assertEqual(link.metrics_snapshot()['sink_errors'], 3)
        self.assertEqual([s['iq_a'] for s in link.drain_telemetry()], [0.0] * 3)

    def test_default_signals_raw_optin_and_control_only(self):
        link = SerialLink()
        samples, raw, controls, tagged = [], [], [], []
        link.telemetry_received.connect(samples.append, Qt.DirectConnection)
        link.raw_received.connect(raw.append, Qt.DirectConnection)
        link.frame_received.connect(lambda *args: controls.append(args), Qt.DirectConnection)
        link.frame_received_session.connect(lambda *args: tagged.append(args), Qt.DirectConnection)
        link._dispatch(telemetry_frame() + frame())
        self.assertEqual(len(samples), 1)
        self.assertEqual(raw, [])
        self.assertEqual(len(controls), 1)
        self.assertEqual(tagged[0][0], 0)
        link.set_raw_enabled(True)
        link._dispatch(b'hello\n')
        self.assertEqual(raw, [b'hello\n'])

    def test_buffered_console_flood_has_no_per_chunk_signals(self):
        link = SerialLink(buffered_telemetry=True)
        events = []
        link.text_received.connect(lambda v: events.append(('text', v)), Qt.DirectConnection)
        link.raw_received.connect(lambda v: events.append(('raw', v)), Qt.DirectConnection)
        link.set_raw_enabled(True)
        chunk = b'x' * 1024
        for _ in range(200):
            link._dispatch(chunk)
        metrics = link.metrics_snapshot()
        self.assertEqual(events, [])
        self.assertLessEqual(metrics['console_depth'], link.CONSOLE_MAX_CHUNKS)
        self.assertEqual(metrics['console_buffer_bytes'], link.CONSOLE_MAX_BYTES)
        self.assertEqual(metrics['console_dropped_bytes'], 200 * 2048 - link.CONSOLE_MAX_BYTES)
        drained = link.drain_console(1)
        self.assertEqual(len(drained), 1)
        self.assertIn(drained[0][0], ('text', 'raw'))
        self.assertEqual(link.metrics_snapshot()['console_buffer_bytes'], link.CONSOLE_MAX_BYTES - 1024)

    def test_console_chunk_limit_raw_optin_and_fifo(self):
        link = SerialLink(buffered_telemetry=True)
        for _ in range(300):
            link._dispatch(b'x')
        metrics = link.metrics_snapshot()
        self.assertEqual(metrics['console_depth'], 256)
        self.assertEqual(metrics['console_buffer_bytes'], 256)
        self.assertEqual(metrics['console_dropped_bytes'], 44)
        self.assertEqual(link.drain_console(), [('text', 'x')] * 256)
        link.set_raw_enabled(True)
        link._dispatch(b'hello')
        self.assertEqual(link.drain_console(), [('raw', b'hello'), ('text', 'hello')])
        link.set_raw_enabled(False)
        link._dispatch(b'world')
        self.assertEqual(link.drain_console(), [('text', 'world')])

    def test_console_oversize_utf8_and_close_clear(self):
        link = SerialLink(buffered_telemetry=True)
        text = '测试' * 20000
        original_size = len(text.encode('utf-8'))
        link._console_event('text', text)
        metrics = link.metrics_snapshot()
        self.assertLessEqual(metrics['console_buffer_bytes'], link.CONSOLE_MAX_BYTES)
        self.assertEqual(metrics['console_buffer_bytes'] + metrics['console_dropped_bytes'], original_size)
        self.assertTrue(link.close())
        self.assertEqual(link.drain_console(), [])
        self.assertEqual(link.metrics_snapshot()['console_buffer_bytes'], 0)
        self.assertEqual(link.metrics_snapshot()['console_dropped_bytes'], original_size)

    def test_buffered_fragment_probe_reads_console_not_disabled_signal(self):
        link = SerialLink(buffered_telemetry=True)
        data = b'BEFORE\n' + frame(protocol.RSP_INFO, b'HELLO') + b'AFTER\n'
        for byte in data:
            link._dispatch(bytes([byte]))
        self.assertEqual(''.join(value for kind, value in link.drain_console() if kind == 'text'), 'BEFORE\nAFTER\n')

    def test_malformed_payload_not_delivered_to_control_manager(self):
        link = SerialLink()
        controls = []
        link.frame_received.connect(lambda *args: controls.append(args), Qt.DirectConnection)
        link._dispatch(frame(protocol.RSP_STATUS, b'bad') + frame(protocol.RSP_ACK, b''))
        self.assertEqual(controls, [])
        self.assertEqual(link.metrics_snapshot()['malformed_frames'], 2)

    def test_partial_write_disconnects_without_success_signal(self):
        endpoint = GateEndpoint(partial=True)
        endpoint.release.set()
        link = SerialLink(factory=lambda name: endpoint)
        sent = []
        link.frame_transmitted.connect(lambda *args: sent.append(args), Qt.DirectConnection)
        link.open('MEMORY')
        try:
            link.send_frame(protocol.CMD_PING)
            self.assertTrue(endpoint.entered.wait(1))
            self.assertTrue(link.wait(1000))
            self.assertEqual(sent, [])
            self.assertEqual(link.metrics_snapshot()['partial_writes'], 1)
            self.assertFalse(endpoint.is_open)
            self.assertEqual(endpoint.close_ident, endpoint.write_ident)
        finally:
            endpoint.release.set()
            link.close()

    def test_close_nonblocking_refuses_reopen_until_worker_exits(self):
        first, second = GateEndpoint(), MemoryEndpoint()
        opened = []
        def factory(name):
            opened.append(name)
            return first if len(opened) == 1 else second
        link = SerialLink(factory=factory)
        link.open('FIRST')
        try:
            link.send_frame(protocol.CMD_PING)
            self.assertTrue(first.entered.wait(1))
            t0 = time.perf_counter()
            self.assertFalse(link.close(timeout_ms=0))
            self.assertLess(time.perf_counter() - t0, .1)
            self.assertFalse(link.open('MUST-NOT-OPEN'))
            self.assertEqual(opened, ['FIRST'])
            self.assertTrue(first.is_open)
            first.release.set()
            self.assertTrue(link.wait(1000))
            self.assertTrue(link.open('SECOND'))
            self.assertEqual(link.generation, 2)
            self.assertTrue(second.is_open)
            link.send_frame(protocol.CMD_PING)
            self.assertTrue(second.written.wait(1))
            self.assertEqual(len(first.writes), 1)
        finally:
            first.release.set()
            link.close()

    def test_priority_stop_cancels_queued_start_and_target_atomically(self):
        endpoint = GateEndpoint()
        link = SerialLink(factory=lambda name: endpoint)
        cancelled, sent = [], []
        link.frame_cancelled.connect(lambda *args: cancelled.append(args), Qt.DirectConnection)
        link.frame_transmitted.connect(lambda *args: sent.append(args), Qt.DirectConnection)
        link.open('MEMORY')
        try:
            initial = link.send_frame(protocol.CMD_PING)
            self.assertTrue(endpoint.entered.wait(1))
            start = link.send_frame(protocol.CMD_MOTOR_ACTION, bytes([0, protocol.ACTION_START]))
            target = link.send_frame(protocol.CMD_SET_TARGET, protocol.payload_set_target(0, 0, .1))
            stop = link.send_frame(protocol.CMD_MOTOR_ACTION, bytes([0, protocol.ACTION_STOP]), priority=True, seq=99)
            self.assertEqual(stop, 99)
            self.assertEqual(cancelled, [(start, protocol.CMD_MOTOR_ACTION), (target, protocol.CMD_SET_TARGET)])
            done = threading.Event()
            link.frame_transmitted.connect(lambda seq, cmd, t: done.set() if seq == 99 else None, Qt.DirectConnection)
            endpoint.release.set()
            self.assertTrue(done.wait(1))
            self.assertEqual([s for s, c, t in sent], [initial, 99])
            self.assertEqual(link.metrics_snapshot()['tx_cancelled'], 2)
        finally:
            endpoint.release.set()
            link.close()

    def test_multi_axis_and_duplicate_stops_survive_priority_cancellation(self):
        endpoint = GateEndpoint()
        link = SerialLink(factory=lambda name: endpoint)
        cancelled = []
        link.frame_cancelled.connect(lambda *args: cancelled.append(args), Qt.DirectConnection)
        done = threading.Event()
        link.frame_transmitted.connect(lambda seq, cmd, t: done.set() if seq == 93 else None, Qt.DirectConnection)
        link.open('MEMORY')
        try:
            link.send_frame(protocol.CMD_PING, seq=90)
            self.assertTrue(endpoint.entered.wait(1))
            start0 = link.send_frame(protocol.CMD_MOTOR_ACTION, bytes([0, protocol.ACTION_START]))
            self.assertEqual(link.send_frame(protocol.CMD_MOTOR_ACTION, b'\x00\x00', priority=True, seq=91), 91)
            start1 = link.send_frame(protocol.CMD_MOTOR_ACTION, bytes([1, protocol.ACTION_START]))
            self.assertEqual(link.send_frame(protocol.CMD_MOTOR_ACTION, b'\x01\x00', priority=True, seq=92), 92)
            self.assertEqual(link.send_frame(protocol.CMD_MOTOR_ACTION, b'\x00\x00', priority=True, seq=93), 93)
            self.assertEqual(cancelled, [(start0, protocol.CMD_MOTOR_ACTION), (start1, protocol.CMD_MOTOR_ACTION)])
            endpoint.release.set()
            self.assertTrue(done.wait(1))
            decoded = protocol.FrameParser().feed(b''.join(data for data, stamp in endpoint.writes))
            self.assertEqual([seq for seq, cmd, data in decoded], [90, 91, 92, 93])
            self.assertEqual([data for seq, cmd, data in decoded[1:]], [b'\x00\x00', b'\x01\x00', b'\x00\x00'])
            self.assertEqual(link.metrics_snapshot()['tx_depth'], 0)
        finally:
            endpoint.release.set()
            link.close()

    def test_full_stop_queue_rejects_new_stop_without_evicting_existing(self):
        endpoint = GateEndpoint()
        link = SerialLink(factory=lambda name: endpoint)
        link.TX_QUEUE_DEPTH = 2
        cancelled = []
        link.frame_cancelled.connect(lambda *args: cancelled.append(args), Qt.DirectConnection)
        done = threading.Event()
        link.frame_transmitted.connect(lambda seq, cmd, t: done.set() if seq == 92 else None, Qt.DirectConnection)
        link.open('MEMORY')
        try:
            link.send_frame(protocol.CMD_PING, seq=90)
            self.assertTrue(endpoint.entered.wait(1))
            self.assertEqual(link.send_frame(protocol.CMD_MOTOR_ACTION, b'\x00\x00', priority=True, seq=91), 91)
            self.assertEqual(link.send_frame(protocol.CMD_MOTOR_ACTION, b'\x01\x00', priority=True, seq=92), 92)
            self.assertIsNone(link.send_frame(protocol.CMD_MOTOR_ACTION, b'\x00\x00', priority=True, seq=93))
            self.assertEqual(cancelled, [])
            endpoint.release.set()
            self.assertTrue(done.wait(1))
            self.assertEqual([data[2] for data, stamp in endpoint.writes], [90, 91, 92])
        finally:
            endpoint.release.set()
            link.close()

    def test_other_priority_traffic_does_not_overtake_stops(self):
        endpoint = GateEndpoint()
        link = SerialLink(factory=lambda name: endpoint)
        done = threading.Event()
        link.frame_transmitted.connect(lambda seq, cmd, t: done.set() if seq == 93 else None, Qt.DirectConnection)
        link.open('MEMORY')
        try:
            link.send_frame(protocol.CMD_PING, seq=90)
            self.assertTrue(endpoint.entered.wait(1))
            link.send_frame(protocol.CMD_MOTOR_ACTION, b'\x00\x00', priority=True, seq=91)
            link.send_frame(protocol.CMD_MOTOR_ACTION, b'\x01\x00', priority=True, seq=92)
            link.send_frame(protocol.CMD_PING, priority=True, seq=93)
            endpoint.release.set()
            self.assertTrue(done.wait(1))
            self.assertEqual([data[2] for data, stamp in endpoint.writes], [90, 91, 92, 93])
        finally:
            endpoint.release.set()
            link.close()

    def test_tx_budget_allows_rx_with_backlogged_tx(self):
        endpoint = GateEndpoint()
        link = SerialLink(factory=lambda name: endpoint)
        rx_seen, write_counts = threading.Event(), []
        def received(*args):
            write_counts.append(len(endpoint.writes))
            rx_seen.set()
        link.frame_received.connect(received, Qt.DirectConnection)
        link.open('MEMORY')
        try:
            link.send_frame(protocol.CMD_PING)
            self.assertTrue(endpoint.entered.wait(1))
            for _ in range(100):
                link.send_frame(protocol.CMD_PING)
            endpoint.inject(frame())
            endpoint.release.set()
            self.assertTrue(rx_seen.wait(1))
            self.assertLessEqual(write_counts[0], link.TX_BUDGET_FRAMES)
        finally:
            endpoint.release.set()
            link.close()

    def test_idle_tx_wakes_event_instead_of_waiting_poll_timeout(self):
        endpoint = MemoryEndpoint()
        link = SerialLink(factory=lambda name: endpoint)
        link.IDLE_WAIT_S = 1.0
        link.open('MEMORY')
        try:
            # Let worker enter its intentionally long wait; enqueue must wake it.
            time.sleep(.02)
            link.send_frame(protocol.CMD_PING)
            self.assertTrue(endpoint.written.wait(.3))
        finally:
            link.close()

    def test_queue_bounds_and_discard_pending(self):
        endpoint = GateEndpoint()
        link = SerialLink(factory=lambda name: endpoint)
        link.TX_QUEUE_DEPTH = 2
        link.open('MEMORY')
        try:
            link.send_frame(protocol.CMD_PING)
            self.assertTrue(endpoint.entered.wait(1))
            first = link.send_frame(protocol.CMD_PING)
            second = link.send_frame(protocol.CMD_PING)
            self.assertIsNone(link.send_frame(protocol.CMD_PING))
            self.assertEqual(link.discard_pending(), [(first, protocol.CMD_PING), (second, protocol.CMD_PING)])
            self.assertEqual(link.metrics_snapshot()['tx_depth'], 0)
            self.assertFalse(link.send_text('x' * (link.MAX_TX_BLOCK + 1)))
        finally:
            endpoint.release.set()
            link.close()

    def test_idle_worker_expires_partial_frame_without_new_input(self):
        endpoint = MemoryEndpoint()
        link = SerialLink(factory=lambda name: endpoint)
        link.open('MEMORY')
        try:
            link._parser.partial_timeout = .01
            endpoint.inject(b'\xaa\x55\x01\x81\x70partial')
            # This test deliberately waits for the idle deadline, not a read.
            time.sleep(.06)
            self.assertEqual(link.metrics_snapshot()['partial_frame_timeouts'], 1)
            seen = threading.Event()
            link.frame_received.connect(lambda *args: seen.set(), Qt.DirectConnection)
            endpoint.inject(frame())
            self.assertTrue(seen.wait(1))
        finally:
            link.close()

    def test_receive_read_size_is_bounded(self):
        class ReadSpy(MemoryEndpoint):
            def __init__(self):
                super().__init__()
                self.read_sizes = []
            def read(self, size):
                self.read_sizes.append(size)
                return super().read(size)
        endpoint = ReadSpy()
        link = SerialLink(factory=lambda name: endpoint, buffered_telemetry=True)
        done = threading.Event()
        telemetry_done = threading.Event()
        received = [0]
        def received_batch(samples):
            received[0] += len(samples)
            if received[0] == 300:
                telemetry_done.set()
        link.set_telemetry_batch_sink(received_batch)
        link.frame_received.connect(lambda *args: done.set(), Qt.DirectConnection)
        endpoint.inject(telemetry_frame() * 300 + frame())
        link.open('MEMORY')
        try:
            self.assertTrue(done.wait(1))
            # Replies deliberately bypass batch telemetry publication. Their
            # delivery does not prove the final batch is in the display ring.
            self.assertTrue(telemetry_done.wait(1))
            self.assertGreater(len(endpoint.read_sizes), 1)
            self.assertLessEqual(max(endpoint.read_sizes), link.RX_BUDGET_BYTES)
            self.assertEqual(len(link.drain_telemetry()), 300)
        finally:
            link.close()

    def test_explicit_sequence_validation(self):
        link = SerialLink()
        for seq in (-1, 256, 1.5):
            with self.assertRaises(ValueError):
                link.send_frame(protocol.CMD_PING, seq=seq)
        self.assertIsNone(link.send_frame(protocol.CMD_PING, seq=42))

    def test_none_returning_legacy_transport_compatibility(self):
        class LegacyEndpoint(MemoryEndpoint):
            def write(self, data):
                super().write(data)
        endpoint = LegacyEndpoint()
        link = SerialLink(factory=lambda name: endpoint)
        sent = threading.Event()
        link.frame_transmitted.connect(lambda *args: sent.set(), Qt.DirectConnection)
        link.open('MEMORY')
        try:
            link.send_frame(protocol.CMD_PING)
            self.assertTrue(sent.wait(1))
            self.assertEqual(link.metrics_snapshot()['unverified_writes'], 1)
        finally:
            link.close()


if __name__ == '__main__':
    unittest.main(verbosity=2)
