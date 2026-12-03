# -*- coding: utf-8 -*-
"""Single-owner serial worker with bounded queues and incremental mixed decoding.

All read/write/close operations belong to the worker's immutable session port.
An idle Event wakes immediately for queued TX; ordinary pyserial RX readiness
is checked every <=2 ms nominally (OS scheduling may be much slower). Optional
transport.set_wakeup(callback) supports notification-capable memory transports.
No host timing measurement is a hardware USB latency guarantee.
"""
from collections import deque
import struct
import threading
import time

import serial
from PyQt5.QtCore import QThread, pyqtSignal
import protocol


class PyserialTransport:
    def __init__(self, port_name):
        self._port = serial.Serial(port=port_name, baudrate=115200,
                                   timeout=0, write_timeout=0.2)

    def write(self, data):
        return self._port.write(data)

    def read(self, count):
        return self._port.read(count)

    @property
    def in_waiting(self):
        return self._port.in_waiting

    @property
    def is_open(self):
        return self._port is not None and self._port.is_open

    def close(self):
        if self._port is not None:
            self._port.close()


def open_serial(port_name):
    return PyserialTransport(port_name)


class SerialLink(QThread):
    connected = pyqtSignal(bool)
    session_changed = pyqtSignal(int, bool)
    frame_transmitted = pyqtSignal(int, int, float)
    frame_received = pyqtSignal(int, int, bytes, float)
    frame_cancelled = pyqtSignal(int, int)
    frame_transmitted_session = pyqtSignal(int, int, int, float)
    frame_received_session = pyqtSignal(int, int, int, bytes, float)
    frame_cancelled_session = pyqtSignal(int, int, int)
    info_received = pyqtSignal(dict)
    status_received = pyqtSignal(dict)
    ack_received = pyqtSignal(int, bool, int)
    telemetry_received = pyqtSignal(dict)
    param_received = pyqtSignal(int, int, float)
    param_response = pyqtSignal(int, int, int, float)
    diag_received = pyqtSignal(dict)
    text_received = pyqtSignal(str)
    raw_received = pyqtSignal(bytes)
    error_occurred = pyqtSignal(str)

    TX_QUEUE_DEPTH = 1024
    TELEMETRY_CAPACITY = 8192
    CONSOLE_MAX_BYTES = 65536
    CONSOLE_MAX_CHUNKS = 256
    MAX_TX_BLOCK = 4096
    TX_BUDGET_FRAMES = 4
    TX_BUDGET_BYTES = 4096
    RX_BUDGET_BYTES = 8192
    IDLE_WAIT_S = 0.002
    CLOSE_TIMEOUT_MS = 2000
    CONTROL_LENGTHS = {protocol.RSP_INFO: 5, protocol.RSP_STATUS: 88,
                       protocol.RSP_ACK: 2, protocol.RSP_NAK: 2,
                       protocol.RSP_PARAM_VALUE: 7, protocol.RSP_DIAG: 47}

    def __init__(self, factory=None, parent=None, buffered_telemetry=False):
        super().__init__(parent)
        self._factory = factory or open_serial
        self.buffered_telemetry = bool(buffered_telemetry)
        self._serial = None
        self._session = None
        self._generation = 0
        self._life_lock = threading.RLock()
        self._tx_lock = threading.Lock()
        self._tx = deque()
        self._seq = 0
        self._parser = protocol.MixedStreamDecoder()
        self._telemetry_lock = threading.Lock()
        self._telemetry = deque(maxlen=self.TELEMETRY_CAPACITY)
        self._sink = None
        self._batch_sink = None
        self._raw_enabled = False
        self._console_lock = threading.Lock()
        self._console = deque()
        self._console_bytes = 0
        self._metrics_lock = threading.Lock()
        self._metrics = self._new_metrics()
        self._sample_seq = 0  # host lifetime sequence, not a device loss counter
        self._last_parse_error = -1e30

    @staticmethod
    def _new_metrics():
        return dict(rx_bytes=0, tx_bytes=0, rx_frames=0, tx_frames=0,
                    crc_errors=0, malformed_frames=0, length_errors=0,
                    partial_frame_timeouts=0, decoder_buffer_bytes=0,
                    decoder_discarded_bytes=0, telemetry_received=0,
                    telemetry_dropped=0, telemetry_depth=0, telemetry_high_water=0,
                    telemetry_batches=0, telemetry_batch_max=0, tx_rejected=0,
                    tx_cancelled=0, partial_writes=0, unverified_writes=0,
                    sink_errors=0, sink_max_s=0.0, console_depth=0,
                    console_buffer_bytes=0, console_dropped_bytes=0, generation=0,
                    session_started_monotonic=0.0, tx_queue_latency_count=0,
                    tx_queue_latency_sum_s=0.0, tx_queue_latency_max_s=0.0,
                    tx_queue_latency_last_s=0.0)

    def _inc(self, **values):
        with self._metrics_lock:
            for key, value in values.items():
                self._metrics[key] += value

    def metrics_snapshot(self):
        with self._tx_lock:
            depth = len(self._tx)
            with self._metrics_lock:
                result = dict(self._metrics)
        result['tx_depth'] = depth
        n = result['tx_queue_latency_count']
        result['tx_queue_latency_mean_s'] = result['tx_queue_latency_sum_s'] / n if n else 0.0
        return result

    @property
    def generation(self):
        return self._generation

    @property
    def session_started_monotonic(self):
        with self._metrics_lock:
            return self._metrics['session_started_monotonic']

    def set_raw_enabled(self, enabled):
        self._raw_enabled = bool(enabled)

    def _console_event(self, kind, value):
        if not self.buffered_telemetry:
            (self.text_received if kind == 'text' else self.raw_received).emit(value)
            return
        encoded = value.encode('utf-8') if kind == 'text' else bytes(value)
        dropped = 0
        if len(encoded) > self.CONSOLE_MAX_BYTES:
            retained = encoded[-self.CONSOLE_MAX_BYTES:]
            value = retained.decode('utf-8', 'ignore') if kind == 'text' else retained
            retained = value.encode('utf-8') if kind == 'text' else value
            dropped += len(encoded) - len(retained)
            encoded = retained
        size = len(encoded)
        if not size:
            return
        with self._console_lock:
            while self._console and (len(self._console) >= self.CONSOLE_MAX_CHUNKS
                                     or self._console_bytes + size > self.CONSOLE_MAX_BYTES):
                _kind, _value, old_size = self._console.popleft()
                self._console_bytes -= old_size
                dropped += old_size
            self._console.append((kind, value, size))
            self._console_bytes += size
            with self._metrics_lock:
                self._metrics['console_dropped_bytes'] += dropped
                self._metrics['console_depth'] = len(self._console)
                self._metrics['console_buffer_bytes'] = self._console_bytes

    def drain_console(self, limit=256):
        """Batch console delivery; text limits/counters count UTF-8 bytes."""
        limit = max(0, int(limit))
        with self._console_lock:
            result = []
            for _ in range(min(limit, len(self._console))):
                kind, value, size = self._console.popleft()
                self._console_bytes -= size
                result.append((kind, value))
            with self._metrics_lock:
                self._metrics['console_depth'] = len(self._console)
                self._metrics['console_buffer_bytes'] = self._console_bytes
        return result

    def _clear_console(self):
        with self._console_lock:
            discarded = self._console_bytes
            self._console.clear()
            self._console_bytes = 0
            with self._metrics_lock:
                self._metrics['console_dropped_bytes'] += discarded
                self._metrics['console_depth'] = 0
                self._metrics['console_buffer_bytes'] = 0

    def set_telemetry_sink(self, callback_or_None):
        if callback_or_None is not None and not callable(callback_or_None):
            raise TypeError('sink must be callable or None')
        with self._telemetry_lock:
            self._sink = callback_or_None
            self._batch_sink = None

    def set_telemetry_batch_sink(self, callback_or_None):
        """Select a nonblocking raw-batch sink instead of the legacy sink.

        The sink receives owned sample dictionaries before any display drop or
        downsampling. It must enqueue and return; disk I/O belongs elsewhere.
        """
        if callback_or_None is not None and not callable(callback_or_None):
            raise TypeError('batch sink must be callable or None')
        with self._telemetry_lock:
            self._batch_sink = callback_or_None
            self._sink = None

    def drain_telemetry(self, limit=4096):
        limit = max(0, int(limit))
        with self._telemetry_lock:
            samples = [self._telemetry.popleft() for _ in range(min(limit, len(self._telemetry)))]
            with self._metrics_lock:
                self._metrics['telemetry_depth'] = len(self._telemetry)
        return samples

    def open(self, port):
        # Public open/close should be called by the owning GUI thread.
        if not self.close(timeout_ms=0):
            self.error_occurred.emit('旧链路线程尚未退出，拒绝重开；不会替换它的端口')
            return False
        with self._life_lock:
            try:
                transport = self._factory(port)
            except Exception as exc:
                self.error_occurred.emit('打开串口失败: %s' % exc)
                return False
            self._generation += 1
            started = time.perf_counter()
            parser = protocol.MixedStreamDecoder()
            session = dict(port=transport, generation=self._generation,
                           stop=threading.Event(), wake=threading.Event(), parser=parser)
            self._session = session
            self._serial = transport
            self._parser = parser
            self._clear_console()
            with self._telemetry_lock:
                self._telemetry.clear()
            with self._metrics_lock:
                self._metrics = self._new_metrics()
                self._metrics.update(generation=self._generation, session_started_monotonic=started)
            self._last_parse_error = -1e30
            self.session_changed.emit(self._generation, True)
            self.connected.emit(True)
            self.start()
            return True

    def close(self, timeout_ms=2000):
        timeout_ms = max(0, int(timeout_ms))
        with self._life_lock:
            session = self._session
            if session is not None:
                session['stop'].set()
                session['wake'].set()
        self.discard_pending()
        if self.isRunning():
            if QThread.currentThread() is self or not self.wait(timeout_ms):
                if timeout_ms:
                    self.error_occurred.emit('串口线程关闭超时；端口仍归旧线程，禁止重开')
                return False
        with self._telemetry_lock:
            self._telemetry.clear()
            with self._metrics_lock:
                self._metrics['telemetry_depth'] = 0
        self._clear_console()
        return True

    @property
    def is_open(self):
        session = self._session
        return bool(session is not None and not session['stop'].is_set()
                    and session['port'].is_open)

    @staticmethod
    def _is_stop_item(item):
        data, _seq, cmd, _queued, _generation = item
        return (cmd == protocol.CMD_MOTOR_ACTION and len(data) == 9
                and data[4] == 2 and data[6] == protocol.ACTION_STOP)

    def send_frame(self, cmd, payload=b'', priority=False, seq=None):
        if seq is not None and (not isinstance(seq, int) or not 0 <= seq <= 255):
            raise ValueError('seq must be an integer in 0..255')
        cancelled = []
        with self._tx_lock:
            if seq is None:
                self._seq = (self._seq + 1) & 255
                seq = self._seq
            data = protocol.build_frame(cmd, payload, seq)
            session = self._session
            if session is None or session['stop'].is_set():
                self._inc(tx_rejected=1)
                return None
            # STOP cannot preempt bytes already being written. Cancel pending
            # non-STOP traffic, but preserve ALL previous binary STOP requests
            # (including same-axis duplicates), in FIFO order. Otherwise a
            # rapid M0 STOP / M1 STOP sequence could silently cancel M0's stop.
            is_stop = (cmd == protocol.CMD_MOTOR_ACTION and len(payload) == 2
                       and payload[1] == protocol.ACTION_STOP)
            if priority and is_stop:
                retained = []
                for pending in self._tx:
                    (retained if self._is_stop_item(pending) else cancelled).append(pending)
                self._tx.clear()
                self._tx.extend(retained)
            accepted = len(self._tx) < self.TX_QUEUE_DEPTH
            if not accepted:
                # A full all-STOP queue is not silently merged or evicted.
                self._inc(tx_rejected=1)
            else:
                item = (data, seq, cmd, time.perf_counter(), session['generation'])
                if priority and not is_stop:
                    # Other priority traffic must not jump ahead of queued STOPs.
                    index = 0
                    for pending in self._tx:
                        if not self._is_stop_item(pending):
                            break
                        index += 1
                    self._tx.insert(index, item)
                else:
                    # A priority STOP queue now contains only earlier STOPs.
                    self._tx.append(item)
                session['wake'].set()
        self._notify_cancelled(cancelled)
        return seq if accepted else None

    def send_text(self, line):
        return self._enqueue((line.rstrip('\r\n') + '\n').encode('ascii', 'replace'))

    def _enqueue(self, data):
        if len(data) > self.MAX_TX_BLOCK:
            self._inc(tx_rejected=1)
            return False
        with self._tx_lock:
            session = self._session
            if session is None or session['stop'].is_set() or len(self._tx) >= self.TX_QUEUE_DEPTH:
                self._inc(tx_rejected=1)
                return False
            self._tx.append((bytes(data), None, None, time.perf_counter(), session['generation']))
            session['wake'].set()
        return True

    def _notify_cancelled(self, items):
        if items:
            self._inc(tx_cancelled=len(items))
        result = []
        for _data, seq, cmd, _queued, generation in items:
            if seq is not None:
                result.append((seq, cmd))
                self.frame_cancelled_session.emit(generation, seq, cmd)
                self.frame_cancelled.emit(seq, cmd)
        return result

    def discard_pending(self):
        with self._tx_lock:
            items = list(self._tx)
            self._tx.clear()
        return self._notify_cancelled(items)

    def _drain_tx(self):
        return self.discard_pending()

    def run(self):
        # Never look up self._serial inside the loop/finally: this local port
        # remains owned by this worker until close completes.
        session = self._session
        if session is None:
            return
        port = session['port']
        try:
            if hasattr(port, 'set_wakeup'):
                port.set_wakeup(session['wake'].set)
            self._run_loop(session)
        except Exception as exc:
            self.error_occurred.emit('链路线程异常终止: %s' % exc)
        finally:
            session['stop'].set()
            try:
                if hasattr(port, 'set_wakeup'):
                    port.set_wakeup(None)
            except Exception as exc:
                self.error_occurred.emit('注销端口通知失败: %s' % exc)
            try:
                port.close()
            except Exception as exc:
                self.error_occurred.emit('关闭端口失败: %s' % exc)
            self.discard_pending()
            with self._life_lock:
                if self._session is session:
                    self._serial = None
            self._clear_console()
            self.session_changed.emit(session['generation'], False)
            self.connected.emit(False)

    def _write_one(self, port, item):
        data, seq, cmd, queued, generation = item
        started = time.perf_counter()
        delay = started - queued
        with self._metrics_lock:
            self._metrics['tx_queue_latency_count'] += 1
            self._metrics['tx_queue_latency_sum_s'] += delay
            self._metrics['tx_queue_latency_last_s'] = delay
            self._metrics['tx_queue_latency_max_s'] = max(delay, self._metrics['tx_queue_latency_max_s'])
        written = port.write(data)
        # Older injected MemoryTransport implementations return None. Preserve
        # that compatibility but count it explicitly; real pyserial returns n.
        if written is None:
            self._inc(unverified_writes=1)
            written = len(data)
        if not isinstance(written, int) or written != len(data):
            self._inc(partial_writes=1)
            if isinstance(written, int) and 0 <= written <= len(data):
                self._inc(tx_bytes=written)
            raise OSError('partial/invalid write %r/%d; action outcome unknown, no retry' % (written, len(data)))
        self._inc(tx_bytes=written)
        if seq is not None:
            self._inc(tx_frames=1)
            sent = time.perf_counter()
            self.frame_transmitted_session.emit(generation, seq, cmd, sent)
            self.frame_transmitted.emit(seq, cmd, sent)

    def _run_loop(self, session):
        port, stop, wake = session['port'], session['stop'], session['wake']
        while not stop.is_set():
            wake.clear()  # clear BEFORE inspecting queues; enqueue then sets it
            worked = False
            tx_bytes = 0
            for _ in range(self.TX_BUDGET_FRAMES):
                if stop.is_set() or tx_bytes >= self.TX_BUDGET_BYTES:
                    break
                with self._tx_lock:
                    item = self._tx.popleft() if self._tx else None
                if item is None:
                    break
                self._write_one(port, item)
                tx_bytes += len(item[0])
                worked = True
            if stop.is_set():
                break
            if not port.is_open:
                raise OSError('transport disconnected')
            waiting = port.in_waiting
            if waiting:
                data = port.read(min(waiting, self.RX_BUDGET_BYTES))
                if data:
                    self._dispatch(data, session=session)
                    worked = True
            self._handle_events(session['parser'].expire(time.perf_counter()), time.perf_counter(), session['generation'])
            self._decoder_metrics(session['parser'])
            if not worked:
                wake.wait(self.IDLE_WAIT_S)

    def _decoder_metrics(self, parser):
        with self._metrics_lock:
            self._metrics.update(crc_errors=parser.crc_errors, length_errors=parser.length_errors,
                partial_frame_timeouts=parser.partial_timeouts,
                decoder_buffer_bytes=parser.buffered_bytes,
                decoder_discarded_bytes=parser.discarded_bytes)

    def _dispatch(self, data, session=None):
        parser = session['parser'] if session else self._parser
        generation = session['generation'] if session else self._generation
        now = time.perf_counter()
        self._inc(rx_bytes=len(data))
        if self._raw_enabled:
            self._console_event('raw', bytes(data))
        self._handle_events(parser.feed(data, now), now, generation)
        self._decoder_metrics(parser)

    def _handle_events(self, events, now, generation):
        samples = []
        frames = 0
        for kind, value in events:
            if kind == 'text':
                self._console_event('text', value)
                continue
            seq, cmd, payload = value
            frames += 1
            try:
                self._emit_frame(seq, cmd, payload, now, generation, samples)
            except (struct.error, ValueError, IndexError) as exc:
                self._inc(malformed_frames=1)
                if now - self._last_parse_error >= 1.0:
                    self._last_parse_error = now
                    self.error_occurred.emit('丢弃畸形帧 cmd=0x%02X: %s' % (cmd, exc))
        if frames:
            self._inc(rx_frames=frames)
        if samples:
            self._publish_telemetry(samples)

    def _publish_telemetry(self, samples):
        count = len(samples)
        with self._telemetry_lock:
            dropped = 0
            if self.buffered_telemetry:
                dropped = max(0, len(self._telemetry) + count - self._telemetry.maxlen)
                self._telemetry.extend(samples)
            sink, batch_sink = self._sink, self._batch_sink
            depth = len(self._telemetry)
        with self._metrics_lock:
            self._metrics['telemetry_received'] += count
            self._metrics['telemetry_dropped'] += dropped
            self._metrics['telemetry_depth'] = depth
            self._metrics['telemetry_high_water'] = max(depth, self._metrics['telemetry_high_water'])
            self._metrics['telemetry_batches'] += 1
            self._metrics['telemetry_batch_max'] = max(count, self._metrics['telemetry_batch_max'])
        if sink is not None or batch_sink is not None:
            started = time.perf_counter()
            if batch_sink is not None:
                try:
                    batch_sink([dict(sample) for sample in samples])
                except Exception:
                    self._inc(sink_errors=1)
            else:
                for sample in samples:
                    try:
                        sink(dict(sample))
                    except Exception:
                        self._inc(sink_errors=1)
            elapsed = time.perf_counter() - started
            with self._metrics_lock:
                self._metrics['sink_max_s'] = max(elapsed, self._metrics['sink_max_s'])
        if not self.buffered_telemetry:
            for sample in samples:
                self.telemetry_received.emit(sample)

    def _emit_frame(self, seq, cmd, payload, rx_monotonic=None, generation=None, telemetry_batch=None):
        now = time.perf_counter() if rx_monotonic is None else rx_monotonic
        generation = self._generation if generation is None else generation
        expected = self.CONTROL_LENGTHS
        if cmd in expected and len(payload) != expected[cmd]:
            raise ValueError('payload length %d != %d' % (len(payload), expected[cmd]))
        if cmd in (protocol.RSP_FEEDBACK_STATE, protocol.RSP_FEEDBACK_RECEIPT, protocol.RSP_FEEDBACK_PAGE, protocol.RSP_IMPEDANCE, 0x90, 0x91, 0x92):
            protocol.decode(cmd, payload)
        if cmd == protocol.RSP_TELEMETRY:
            if len(payload) < 11:
                raise ValueError('short telemetry header')
            mask = struct.unpack_from('<I', payload, 7)[0]
            if mask & ~protocol.TELEM_MASK_ALL or len(payload) != 11 + 4 * mask.bit_count():
                raise ValueError('telemetry mask/length mismatch')
            sample = protocol.parse_telemetry(payload)
            sample.update(rx_monotonic=now, generation=generation, sample_seq=self._sample_seq)
            self._sample_seq += 1
            if telemetry_batch is not None:
                telemetry_batch.append(sample)
            else:
                self._publish_telemetry([sample])
            return
        self.frame_received_session.emit(generation, seq, cmd, payload, now)
        self.frame_received.emit(seq, cmd, payload, now)
        if cmd == protocol.RSP_INFO:
            self.info_received.emit(protocol.parse_info(payload))
        elif cmd == protocol.RSP_STATUS:
            self.status_received.emit(protocol.parse_status(payload))
        elif cmd in (protocol.RSP_ACK, protocol.RSP_NAK):
            self.ack_received.emit(payload[0], cmd == protocol.RSP_ACK, payload[1])
        elif cmd == protocol.RSP_PARAM_VALUE:
            motor, param, value = protocol.parse_param_value(payload)
            self.param_received.emit(motor, param, value)
            self.param_response.emit(seq, motor, param, value)
        elif cmd == protocol.RSP_DIAG:
            self.diag_received.emit(protocol.parse_diag(payload))


def _pair(payload):
    return (payload[0], payload[1]) if len(payload) >= 2 else (-1, 0)


def text_of(data):
    """Compatibility helper for one complete chunk; streaming uses the decoder."""
    text = ''.join(value for kind, value in protocol.MixedStreamDecoder().feed(data) if kind == 'text')
    return text if text.strip() else ''
