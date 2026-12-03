"""Deterministic offline correctness/stress evidence, never opens a device.

Run this same script with --root selecting baseline/current imports. The fake
CSV stream blocks on its first data row until explicitly released; a 10-second
watchdog and finally cleanup bound every failure path. Timings are host test
observations, not actual disk/USB throughput or GUI response latency.
"""
import argparse
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import struct
import sys
import threading
import time

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')


def digest(value):
    encoded = json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)
    return hashlib.sha256(encoded.encode('utf-8')).hexdigest()


def canonical(value):
    if isinstance(value, float) and math.isnan(value):
        return 'NaN'
    if isinstance(value, dict):
        return {key: canonical(item) for key, item in value.items() if key != 'rx_monotonic'}
    if isinstance(value, (tuple, list)):
        return [canonical(item) for item in value]
    return value


class GatedStream(io.StringIO):
    def __init__(self):
        super().__init__()
        self.blocked = threading.Event()
        self.release = threading.Event()
        self.saved = ''
        self.calls = 0

    def write(self, text):
        self.calls += 1
        if self.calls == 2:  # header is allowed; first sample remains in flight
            self.blocked.set()
            if not self.release.wait(10.0):
                raise TimeoutError('fake writer gate exceeded 10-second watchdog')
        return super().write(text)

    def close(self):
        if not self.closed:
            self.saved = self.getvalue()
        super().close()


def run(root):
    sys.path.insert(0, str(Path(root).resolve()))
    import numpy as np
    from PyQt5.QtCore import Qt
    from PyQt5.QtWidgets import QApplication
    import protocol
    from serial_link import SerialLink
    from capture import CaptureRecorder
    from scope_tab import ScopeTab
    from scope_analysis import waveform_stats

    app = QApplication.instance() or QApplication([])
    count, generation, capacity = 6001, 23, 23
    masks = (0, 1, (1 << 18) | (1 << 25), protocol.TELEM_MASK_ALL,
             (1 << 2) | (1 << 7) | (1 << 19), (1 << 18) - 1)
    expected, frames = [], []
    for index in range(count):
        mask = masks[index % len(masks)]
        row = dict(motor=index % 2, mask=mask, mode=3, state=4, faults=index % 3,
                   generation=generation, sample_seq=index)
        floats = []
        for bit, key, _label, _unit in protocol.TELEM_CHANNELS:
            if mask & (1 << bit):
                value = float('nan') if bit >= 18 and (index + bit) % 5 == 0 else (index % 101 - 50) * .25 + bit
                floats.append(value)
                row[key] = value
        # tseq is device metadata and must survive decoding unchanged.
        row['tseq'] = index % 65536
        payload = struct.pack('<BHBBHI%df' % len(floats), row['motor'], row['tseq'],
                              row['state'], row['mode'], row['faults'], mask, *floats)
        frames.append(protocol.build_frame(protocol.RSP_TELEMETRY, payload, seq=index % 256))
        expected.append(row)

    class BoundedLink(SerialLink):
        TELEMETRY_CAPACITY = 97

    link = BoundedLink(buffered_telemetry=True)
    link._generation = generation
    stream = GatedStream()
    recorder = CaptureRecorder(queue_capacity=capacity, opener=lambda *a, **kw: stream)
    raw, replies, errors = [], [], []

    def batch_sink(samples):
        raw.extend(samples)
        recorder.enqueue_batch(samples)

    def single_sink(sample):
        raw.append(sample)
        recorder.enqueue(sample)

    if hasattr(link, 'set_telemetry_batch_sink'):
        link.set_telemetry_batch_sink(batch_sink)
    else:
        link.set_telemetry_sink(single_sink)
    # Direct delivery measures worker/control signal dispatch, not Qt UI latency.
    link.frame_received.connect(lambda seq, cmd, payload, _now:
                                replies.append([seq, cmd, payload.hex()]), Qt.DirectConnection)
    expected_replies, chunks = [], []
    for index in range(1, count):
        chunks.append(frames[index])
        if index % 17 == 0:
            reply = [index % 256, protocol.RSP_ACK, '0300']
            expected_replies.append(reply)
            chunks.append(protocol.build_frame(reply[1], bytes.fromhex(reply[2]), seq=reply[0]))
    mixed = b''.join(chunks)

    def feed():
        try:
            cursor, part = 0, 0
            sizes = (1, 2, 5, 31, 127, 1024)
            while cursor < len(mixed):
                size = sizes[part % len(sizes)]
                link._dispatch(mixed[cursor:cursor + size])
                cursor += size
                part += 1
        except BaseException as exc:
            errors.append(repr(exc))

    feeder = None
    try:
        assert recorder.start('memory-only.csv'), recorder.snapshot()
        link._dispatch(frames[0])
        assert stream.blocked.wait(2.0), 'writer never reached gate'
        started = time.perf_counter()
        feeder = threading.Thread(target=feed, name='offline-mixed-feed', daemon=True)
        feeder.start()
        feeder.join(3.0)
        feed_s = time.perf_counter() - started
        assert not feeder.is_alive(), 'acquisition blocked more than 3 seconds'
        assert not errors, errors
        assert not stream.release.is_set() and stream.calls == 2, 'writer must remain blocked'
        assert replies == expected_replies, 'control replies lost, changed or reordered while writer blocked'
        blocked = recorder.snapshot()
        assert blocked['queued'] == capacity and blocked['written'] == 0, blocked
        assert blocked['accepted'] == capacity + 1, blocked  # one in-flight row
        assert blocked['accepted'] + blocked['dropped'] == count, blocked
        assert canonical(raw) == canonical(expected), 'raw values/NaNs/masks/metadata differ from source'
        metrics = link.metrics_snapshot()
        retained = link.drain_telemetry()
        assert len(retained) == 97
        assert metrics['telemetry_received'] == count
        assert metrics['telemetry_dropped'] + len(retained) == count
        assert metrics['rx_frames'] == count + len(expected_replies)
        assert metrics['malformed_frames'] == metrics['crc_errors'] == metrics['sink_errors'] == 0
    finally:
        stream.release.set()
        if feeder is not None:
            feeder.join(2.0)
        stopped = recorder.stop(2.0)
    assert stopped, 'writer did not stop within cleanup bound'
    final = recorder.snapshot()
    assert not final['error'] and final['queued'] == 0, final
    assert final['written'] == final['accepted'] == capacity + 1, final
    assert final['written'] + final['dropped'] == count, final
    csv_rows = list(csv.DictReader(io.StringIO(stream.saved)))
    assert len(csv_rows) == final['written']
    for index, row in enumerate(csv_rows):
        source = expected[index]
        assert int(row['sample_seq']) == index and int(row['mask']) == source['mask']
        for _bit, key, _label, _unit in protocol.TELEM_CHANNELS:
            assert row[key] == '' if key not in source else canonical(float(row[key])) == canonical(source[key])

    # Deterministic receive time for raw-ring/ROI comparison, independent of clock.
    scope = ScopeTab(2)
    try:
        samples = [dict(sample, rx_monotonic=100 + index * .001) for index, sample in enumerate(raw)]
        scope.on_telemetry_batch(samples)
        arrays, stats = {}, {}
        keys = [channel.key for channel in protocol.CHANNELS]
        for motor in (0, 1):
            axis = [sample for sample in samples if sample['motor'] == motor]
            times, values = scope._read_display(motor, 0, len(axis), keys)
            assert len(times) == len(axis)
            arrays[str(motor)] = {key: canonical(value.tolist()) for key, value in values.items()}
            for key in keys:
                want = np.asarray([sample.get(key, np.nan) for sample in axis])
                np.testing.assert_equal(values[key], want)
            stats[str(motor)] = {key: waveform_stats(times, value, (101.125, 104.875))
                                 for key, value in values.items()}
    finally:
        scope.close()
        app.processEvents()

    evidence = dict(raw_sha256=digest(canonical(raw)), scope_values_gaps_sha256=digest(arrays),
                    roi_stats_sha256=digest(stats), replies_sha256=digest(replies),
                    masks=list(masks), samples=count, nan_values=sum(
                        isinstance(value, float) and math.isnan(value) for row in raw for value in row.values()),
                    replies_while_writer_blocked=len(replies), display_retained=len(retained),
                    display_dropped=metrics['telemetry_dropped'], recording_accepted=final['accepted'],
                    recording_written=final['written'], recording_dropped=final['dropped'])
    return dict(root=str(Path(root).resolve()), kind='offline correctness/stress; fake gated stream',
                evidence=evidence, feed_observed_s=feed_s,
                bounds_s=dict(feed_join=3, writer_watchdog=10, writer_cleanup=2),
                assertions_passed=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', default=str(Path(__file__).parent))
    parser.add_argument('--output')
    parser.add_argument('--compare', help='prior JSON whose deterministic evidence must match')
    args = parser.parse_args()
    report = run(args.root)
    if args.compare:
        previous = json.loads(Path(args.compare).read_text(encoding='utf-8'))
        assert report['evidence'] == previous['evidence'], 'baseline/current deterministic evidence mismatch'
        report['comparison_passed'] = str(Path(args.compare).resolve())
    text = json.dumps(report, indent=2, allow_nan=False)
    if args.output:
        Path(args.output).write_text(text, encoding='utf-8')
    print(text)
