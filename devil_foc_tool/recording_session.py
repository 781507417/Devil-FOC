"""Independent recording demand and thread-safe raw telemetry admission.

Lifecycle methods run on the GUI thread. Only enqueue/enqueue_batch and
snapshot are worker-safe; the raw sink performs no Qt or filesystem calls.
The subscription broker supplies replies for this consumer's requested profile.
"""
import threading
import time

from PyQt5.QtCore import QObject, QTimer, pyqtSignal
import protocol
from capture import CaptureRecorder


class RecordingSession(QObject):
    changed = pyqtSignal(dict)
    telem_config_requested = pyqtSignal(int, int, int)

    def __init__(self, recorder=None, parent=None):
        super().__init__(parent)
        self.recorder = recorder if recorder is not None else CaptureRecorder()
        self._lock = threading.Lock()
        self._connected = False
        self._generation = None
        self._recording_generation = None
        self._recording_id = 0
        self._configs = {}
        self._requested = set()
        self._confirmed = set()
        self._removing = {}
        self._accepting = False
        self._state = 'idle'
        self._error = ''
        self._filtered = 0
        self._started_at = None
        self._ended_at = None
        self._timer = QTimer(self)
        self._timer.setInterval(100)
        self._timer.timeout.connect(self._poll)
        self._timer.start()

    def set_connected(self, connected, generation=None):
        connected = bool(connected)
        with self._lock:
            changed_generation = generation is not None and generation != self._generation
            active = self._state in ('waiting', 'recording')
            self._connected = connected
            if generation is not None:
                self._generation = generation
        if active and (not connected or changed_generation):
            self._finish('连接已断开' if not connected else '连接会话已更换')
        self.changed.emit(self.snapshot())

    def start(self, path, configs):
        """Exclusively create a file, then wait for every fixed axis ACK."""
        with self._lock:
            if (not self._connected or self._state in ('waiting', 'recording', 'stopping')
                    or self.recorder.snapshot()['alive']):
                return False
        try:
            profile = dict(configs)
            if not profile:
                raise ValueError('请选择记录轴和通道')
            for motor, config in profile.items():
                mask, divider = config
                if (type(motor) is not int or motor not in (0, 1)
                        or type(mask) is not int or mask <= 0 or mask & ~protocol.TELEM_MASK_ALL
                        or type(divider) is not int or not 1 <= divider <= 255):
                    raise ValueError('非法记录轴、通道或分频')
                profile[motor] = (mask, divider)
            if not str(path).strip():
                raise ValueError('请选择新的CSV路径')
        except (ValueError, TypeError) as exc:
            with self._lock:
                self._error = str(exc)
                self._state = 'error'
            self.changed.emit(self.snapshot())
            return False
        with self._lock:
            self._configs = profile
            self._recording_id += 1
            self._recording_generation = self._generation
            self._requested.clear()
            self._confirmed.clear()
            self._removing.clear()
            self._filtered = 0
            self._error = ''
            self._started_at = time.monotonic()
            self._ended_at = None
            self._accepting = False
            self._state = 'waiting'
        if not self.recorder.start(path):
            with self._lock:
                self._state = 'error'
                self._error = self.recorder.snapshot()['error'] or '记录文件未能打开'
                self._ended_at = time.monotonic()
            self.changed.emit(self.snapshot())
            return False
        self.changed.emit(self.snapshot())
        for motor, (mask, divider) in profile.items():
            with self._lock:
                # A synchronous broker failure may already have terminated us.
                if self._state != 'waiting':
                    break
                self._requested.add(motor)
            self.telem_config_requested.emit(motor, mask, divider)
        self._poll()
        return self.snapshot()['state'] in ('waiting', 'recording')

    def on_subscription_result(self, motor, mask, divider, ok, reason=''):
        failure = ''
        with self._lock:
            if mask == 0 and self._removing.get(motor) == divider:
                self._removing.pop(motor, None)
                if not ok:
                    detail = '设备配置未确认：' + (reason or '取消记录订阅失败')
                    self._error = (self._error + '；' + detail).strip('；')
                    if self._state != 'stopping':
                        self._state = 'error'
            elif (self._state in ('waiting', 'recording') and motor in self._requested
                  and self._configs.get(motor) == (mask, divider)):
                if not ok:
                    failure = reason or '记录订阅未确认'
                elif self._state == 'waiting':
                    self._confirmed.add(motor)
                    if self._confirmed == set(self._configs):
                        self._state = 'recording'
                        self._accepting = True
            else:
                return
        if failure:
            self._finish(failure)
        self.changed.emit(self.snapshot())

    def _finish(self, error='', timeout=0):
        with self._lock:
            self._accepting = False
            if error and not self._error:
                self._error = error
            if self._started_at is not None and self._ended_at is None:
                self._ended_at = time.monotonic()
            removals = [(motor, self._configs[motor][1]) for motor in sorted(self._requested)]
            self._requested.clear()
            self._confirmed.clear()
            self._removing.update(removals)
            self._state = 'stopping'
        # Close admission before signals; a synchronous NAK cannot recurse into
        # another removal, and other consumers retain their own broker demands.
        for motor, divider in removals:
            self.telem_config_requested.emit(motor, 0, divider)
        done = self.recorder.stop(timeout)
        status = self.recorder.snapshot()
        with self._lock:
            if status['error'] and not self._error:
                self._error = status['error']
            if done:
                self._state = 'error' if self._error else 'stopped'
        self.changed.emit(self.snapshot())
        return done

    def stop(self, timeout=0):
        return self._finish(timeout=timeout)

    def _poll(self):
        status = self.recorder.snapshot()
        with self._lock:
            active = self._state in ('waiting', 'recording')
        if active and (status['error'] or not status['alive']):
            self._finish(status['error'] or '记录线程意外停止')
        else:
            with self._lock:
                if status['error'] and not self._error:
                    self._error = status['error']
                if self._state == 'stopping' and not status['alive']:
                    self._state = 'error' if self._error else 'stopped'
            self.changed.emit(self.snapshot())

    def enqueue(self, sample):
        return self.enqueue_batch((sample,)) == 1

    def enqueue_batch(self, samples):
        with self._lock:
            if not self._accepting:
                return 0
            recording_id = self._recording_id
        accepted = 0
        for offset in range(0, len(samples), 256):
            # This includes the memory-only recorder enqueue, ensuring stop
            # closes the gate before any subsequent raw sample can enter.
            with self._lock:
                if not self._accepting or recording_id != self._recording_id:
                    return accepted
                selected = []
                for sample in samples[offset:offset + 256]:
                    motor = sample.get('motor')
                    config = self._configs.get(motor)
                    if (config is None or (self._recording_generation is not None
                            and sample.get('generation') != self._recording_generation)):
                        self._filtered += 1
                        continue
                    copy = dict(sample)
                    try:
                        copy['mask'] = int(sample.get('mask', 0)) & config[0]
                    except (ValueError, TypeError, OverflowError):
                        # Preserve malformed mask for recorder invalid accounting.
                        pass
                    selected.append(copy)
                accepted += self.recorder.enqueue_batch(selected)
        return accepted

    def snapshot(self):
        with self._lock:
            result = self.recorder.snapshot()
            end = self._ended_at if self._ended_at is not None else time.monotonic()
            elapsed = max(0., end - self._started_at) if self._started_at is not None else 0.
            result.update(state=self._state, error=self._error or result['error'],
                          accepting=self._accepting and result['accepting'],
                          connected=self._connected, generation=self._recording_generation,
                          configs=dict(self._configs), filtered=self._filtered,
                          elapsed_s=elapsed, pending_removals=sorted(self._removing),
                          confirmed=sorted(self._confirmed))
            result['error_count'] = int(bool(result['error']))
            return result
