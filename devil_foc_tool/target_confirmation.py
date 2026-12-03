"""Scalar target proof for START: ACK plus a later successful device command."""
import struct
import time


class TargetConfirmation:
    def __init__(self): self.request = None

    def clear(self): self.request = None

    def note(self, mode, value, phase, state):
        wire = struct.pack('<Bf', mode, value)
        if phase == 'queued':
            self.request = dict(wire=wire, mode=mode, before=(state or {}).get('command_count'), ack_at=None)
        elif self.request and self.request['wire'] == wire:
            if phase == 'ack': self.request['ack_at'] = time.perf_counter()
            elif phase in ('nak', 'timeout', 'cancelled', 'send_failed'): self.clear()

    def error(self, mode, value, state):
        request = self.request
        if not request or request['wire'] != struct.pack('<Bf', mode, value):
            return '模式 / 目标仍是草稿：先应用目标，再启动'
        if request['ack_at'] is None:
            return '目标正在受理；等待设备确认后启动'
        if (not state or state.get('mode') != mode or not state.get('last_command_ok')
            or state.get('_received_at', 0) < request['ack_at'] or request['before'] is None
            or not 0 < (state.get('command_count', request['before']) - request['before']) & 0xffffffff < 0x80000000):
            return '等待新鲜状态确认目标已执行；尚未启动'
        return None
