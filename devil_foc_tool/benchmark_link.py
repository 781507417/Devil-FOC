"""Reproducible in-memory SerialLink benchmark. Never opens a hardware port.
Run the identical script before/after changes; measurements are host simulator
throughput and queue latency, NOT USB/device latency or real-time guarantees.
"""
import argparse
import inspect
import json
import statistics
import struct
import threading
import time

from PyQt5.QtCore import QCoreApplication, Qt
import protocol
from serial_link import SerialLink


class MemoryEndpoint:
    def __init__(self):
        self.lock = threading.Lock()
        self.rx = bytearray()
        self.writes = []
        self.written = threading.Event()
        self._open = True
        self.wakeup = None

    def set_wakeup(self, callback):
        self.wakeup = callback

    def inject(self, data):
        with self.lock:
            self.rx.extend(data)
        if self.wakeup:
            self.wakeup()

    @property
    def in_waiting(self):
        with self.lock:
            return len(self.rx)

    @property
    def is_open(self):
        return self._open

    def read(self, count):
        with self.lock:
            data = bytes(self.rx[:count])
            del self.rx[:count]
        return data

    def write(self, data):
        with self.lock:
            self.writes.append((bytes(data), time.perf_counter()))
        self.written.set()
        return len(data)

    def close(self):
        self._open = False


def telemetry_frame(seq=1):
    return protocol.build_frame(protocol.RSP_TELEMETRY,
        struct.pack('<BHBBHI%df' % len(protocol.CHANNELS), 0, seq & 65535, 3, 0, 0,
                    protocol.TELEM_MASK_ALL, *[float(i) for i in range(len(protocol.CHANNELS))]), 0)


def percentile(values, percent):
    values = sorted(values)
    return values[min(len(values) - 1, int((len(values) - 1) * percent))]


def run(frames=20000, requests=100):
    app = QCoreApplication.instance() or QCoreApplication([])
    modern = 'buffered_telemetry' in inspect.signature(SerialLink).parameters
    kwargs = {'buffered_telemetry': True} if modern else {}
    link = SerialLink(**kwargs)
    leaked = []
    link.text_received.connect(leaked.append, Qt.DirectConnection)
    wire = protocol.build_frame(protocol.RSP_INFO, b'HELLO', 1)
    for byte in wire:
        link._dispatch(bytes([byte]))
    if modern and hasattr(link, 'drain_console'):
        leaked.extend(value for kind, value in link.drain_console() if kind == 'text')
    fragment_leak = ''.join(leaked)
    # Use a separate instance so correctness probe is not counted as throughput.
    link = SerialLink(**kwargs)
    count = [0]
    if modern:
        link.set_telemetry_sink(lambda sample: count.__setitem__(0, count[0] + 1))
    else:
        link.telemetry_received.connect(lambda sample: count.__setitem__(0, count[0] + 1), Qt.DirectConnection)
    packet = telemetry_frame()
    chunk = packet * 100
    start = time.perf_counter()
    remaining = frames
    while remaining:
        n = min(remaining, 100)
        link._dispatch(chunk[:n * len(packet)])
        if modern:
            link.drain_telemetry()
        remaining -= n
    elapsed = time.perf_counter() - start
    endpoint = MemoryEndpoint()
    worker = SerialLink(factory=lambda name: endpoint, **kwargs)
    worker.open('MEMORY-ONLY')
    latencies = []
    try:
        for i in range(requests):
            endpoint.written.clear()
            t0 = time.perf_counter()
            worker.send_frame(protocol.CMD_PING)
            if not endpoint.written.wait(1.0):
                raise RuntimeError('memory send timeout')
            with endpoint.lock:
                latencies.append((endpoint.writes[-1][1] - t0) * 1000)
            # Deterministic phase sweep relative to old 2ms polling.
            time.sleep((i % 5) * 0.0002)
    finally:
        worker.close()
        app.processEvents()
    return dict(implementation='buffered/event' if modern else 'legacy/polling',
                frames=frames, decoded=count[0], bytes=frames * len(packet),
                dispatch_seconds=round(elapsed, 6),
                dispatch_frames_per_s=round(frames / elapsed),
                dispatch_MB_per_s=round(frames * len(packet) / elapsed / 1e6, 3),
                fragmented_binary_text_leak=fragment_leak,
                memory_tx_requests=requests,
                memory_enqueue_to_write_ms=dict(mean=round(statistics.fmean(latencies), 4),
                    p50=round(percentile(latencies, .5), 4), p95=round(percentile(latencies, .95), 4),
                    max=round(max(latencies), 4)),
                note='In-process memory simulation only; no hardware USB latency measured')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames', type=int, default=20000)
    parser.add_argument('--requests', type=int, default=100)
    args = parser.parse_args()
    if args.frames < 1 or args.requests < 1:
        parser.error('counts must be positive')
    print(json.dumps(run(args.frames, args.requests), indent=2))
