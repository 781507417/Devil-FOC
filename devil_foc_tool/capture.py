"""Bounded asynchronous telemetry CSV recorder (no Qt and no device commands).

start(path) creates exclusively before returning True; existing files fail.
enqueue(sample) never waits for disk and returns False on inactive/full/error.
stop(timeout) stops accepting and waits at most timeout for queue drain/close;
False means the writer is still stopping. Never start a replacement while alive.
snapshot() is thread-safe; accepted/written/dropped/error are per recording.
written means a complete writerows batch returned (possibly still buffered),
NOT fsync durability. A failed batch is wholly unconfirmed even if a prefix
reached the stream; counters never claim an incomplete batch was written.
A flush/close error leaves persistence of already-written rows uncertain.
start performs a synchronous exclusive open; use local paths (network open can block).
This is best-effort recording, NOT a lossless or crash-durable acquisition system.
"""
import csv
import math
import queue
import threading
import time
from collections import deque
from functools import lru_cache

import protocol

CHANNELS = tuple(key for _bit, key, _name, _unit in protocol.TELEM_CHANNELS)
METADATA = ('mode', 'state', 'faults', 'generation')
FIELDS = ('time_s', 'rx_monotonic', 'motor', 'mask', 'sample_seq') + CHANNELS + METADATA


@lru_cache(maxsize=64)
def _row_keys(mask):
    return tuple(key if mask & (1 << bit) else None
                 for bit, key, _name, _unit in protocol.TELEM_CHANNELS)


class _RowQueue:
    """Bounded row queue with one lock per producer batch, one disk consumer."""
    def __init__(self, capacity):
        self.capacity = capacity
        self.rows = deque()
        self.condition = threading.Condition()

    def put_batch(self, rows):
        with self.condition:
            accepted = min(len(rows), self.capacity - len(self.rows))
            self.rows.extend(rows[:accepted])
            if accepted:
                self.condition.notify()
            return accepted

    def get(self, timeout=0):
        with self.condition:
            if not self.condition.wait_for(lambda: bool(self.rows), timeout):
                raise queue.Empty
            return self.rows.popleft()

    def get_nowait(self):
        return self.get(0)

    def get_batch(self, limit):
        with self.condition:
            return [self.rows.popleft() for _ in range(min(limit, len(self.rows)))]

    def qsize(self):
        with self.condition:
            return len(self.rows)

    def empty(self):
        return self.qsize() == 0


class CaptureRecorder:
    def __init__(self, queue_capacity=8192, flush_interval=1.0, opener=None):
        if queue_capacity < 1 or flush_interval <= 0:
            raise ValueError('capacity and flush interval must be positive')
        self._capacity = int(queue_capacity)
        self._flush_interval = float(flush_interval)
        self._opener = opener or open
        self._lock = threading.Lock()
        self._queue = _RowQueue(self._capacity)
        self._stop = threading.Event()
        self._thread = None
        self._starting = False
        self._accepting = False
        self._state = 'idle'
        self._path = ''
        self._error = ''
        self._accepted = self._written = self._dropped = self._invalid = 0
        self._first_rx = None
        self._seq = 0

    def start(self, path):
        with self._lock:
            if self._starting or (self._thread is not None and self._thread.is_alive()):
                return False
            self._path = str(path)
            self._error = ''
            self._accepted = self._written = self._dropped = self._invalid = 0
            self._first_rx = None
            self._seq = 0
            self._queue = _RowQueue(self._capacity)
            self._stop = threading.Event()
            self._starting = True
            self._accepting = False
            self._state = 'starting'
        # Never hold the enqueue metadata lock across filesystem operations.
        try:
            stream = self._opener(self._path, 'x', encoding='utf-8', newline='')
        except Exception as exc:
            with self._lock:
                self._error = '%s: %s' % (type(exc).__name__, exc)
                self._state = 'error'
                self._starting = False
            return False
        with self._lock:
            if not self._stop.is_set():
                self._accepting = True
                self._starting = False
                self._state = 'recording'
                self._thread = threading.Thread(target=self._run, args=(stream,),
                                                name='telemetry-csv-writer', daemon=True)
                self._thread.start()
                return True
        # A concurrent stop during slow open cancels this recording.
        try:
            stream.close()
        finally:
            with self._lock:
                self._starting = False
                self._state = 'stopped'
        return False

    def enqueue(self, sample):
        return self.enqueue_batch((sample,)) == 1

    def enqueue_batch(self, samples):
        """Copy raw values into bounded CSV rows; return accepted sample count.

        This never waits for disk. At most256 rows share the metadata lock,
        so a large caller batch cannot monopolize start/stop or diagnostics.
        """
        accepted = 0
        for start in range(0, len(samples), 256):
            accepted += self._enqueue_chunk(samples[start:start + 256])
        return accepted

    def _enqueue_chunk(self, samples):
        # Brief metadata lock only; writer never holds it during filesystem I/O.
        with self._lock:
            if not self._accepting:
                return 0
            rows = []
            fallback = time.perf_counter()
            for sample in samples:
                try:
                    rx = float(sample.get('rx_monotonic', fallback))
                    if not math.isfinite(rx):
                        raise ValueError('nonfinite timestamp')
                    motor = int(sample['motor'])
                    mask = int(sample.get('mask', 0))
                    if self._first_rx is None:
                        self._first_rx = rx
                    self._seq += 1
                    row = (rx - self._first_rx, rx, motor, mask, sample.get('sample_seq', self._seq))
                    get = sample.get
                    row += tuple([get(key, '') if key is not None else '' for key in _row_keys(mask)])
                    row += tuple(sample.get(key, '') for key in METADATA)
                except (ValueError, TypeError, KeyError, OverflowError):
                    self._invalid += 1
                    self._dropped += 1
                    continue
                rows.append(row)
            accepted = self._queue.put_batch(rows)
            self._dropped += len(rows) - accepted
            self._accepted += accepted
            return accepted

    def _run(self, stream):
        error = ''
        try:
            writer = csv.writer(stream)
            writer.writerow(FIELDS)
            last_flush = time.perf_counter()
            while not self._stop.is_set() or not self._queue.empty():
                try:
                    row = self._queue.get(timeout=min(self._flush_interval, 0.1))
                except queue.Empty:
                    row = None
                if row is not None:
                    batch = [row] + self._queue.get_batch(255)
                    # Increment only after writerows returns. If a later row
                    # raises, the whole incomplete batch is conservatively
                    # unconfirmed, never falsely counted as written.
                    writer.writerows(batch)
                    with self._lock:
                        self._written += len(batch)
                now = time.perf_counter()
                if now - last_flush >= self._flush_interval:
                    stream.flush()
                    last_flush = now
            stream.flush()
        except Exception as exc:
            error = '%s: %s' % (type(exc).__name__, exc)
        finally:
            try:
                stream.close()
            except Exception as exc:
                error = error or '%s: %s' % (type(exc).__name__, exc)
            with self._lock:
                self._accepting = False
                if error:
                    self._error = error
                    # Unwritten accepted samples are also lost on disk failure.
                    self._dropped += self._accepted - self._written
                    self._state = 'error'
                else:
                    self._state = 'stopped'
                while True:
                    try:
                        self._queue.get_nowait()
                    except queue.Empty:
                        break

    def stop(self, timeout=2.0):
        with self._lock:
            self._accepting = False
            self._stop.set()
            thread = self._thread
            if thread is not None and thread.is_alive():
                self._state = 'stopping'
        if thread is not None:
            thread.join(max(0.0, float(timeout)))
        with self._lock:
            return not self._starting and (thread is None or not thread.is_alive())

    def snapshot(self):
        with self._lock:
            return dict(state=self._state, path=self._path, error=self._error,
                        error_count=int(bool(self._error)),
                        accepted=self._accepted, written=self._written,
                        dropped=self._dropped, invalid=self._invalid,
                        queued=self._queue.qsize(), capacity=self._capacity,
                        accepting=self._accepting,
                        alive=bool(self._starting or (self._thread and self._thread.is_alive())))
