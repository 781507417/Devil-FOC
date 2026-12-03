# -*- coding: utf-8 -*-
"""端到端联调测试：固件模拟器 <-> SerialLink 完整协议流程。

默认使用内存管道（确定性，无需虚拟串口驱动）:
    python test_loopback.py

也可指定一对真实串口（如 ELTIMA/com0com 的 COM1<->COM2）:
    python test_loopback.py --real COM1 COM2
"""
import struct
import sys
import threading
import time

from PyQt5.QtWidgets import QApplication

import protocol
from serial_link import SerialLink


# ---------------- 内存传输层 ----------------

class MemoryTransport(object):
    """与 PyserialTransport 接口一致的内存管道端点。"""

    def __init__(self, inbox, outbox, lock):
        self._inbox = inbox
        self._outbox = outbox
        self._lock = lock
        self._open = True

    def write(self, data):
        with self._lock:
            self._outbox.extend(data)

    def read(self, count):
        with self._lock:
            chunk = bytes(self._inbox[:count])
            del self._inbox[:count]
        if not chunk:
            time.sleep(0.002)
        return chunk

    @property
    def in_waiting(self):
        with self._lock:
            return len(self._inbox)

    @property
    def is_open(self):
        return self._open

    def close(self):
        self._open = False


def make_pair():
    lock = threading.Lock()
    a_in, b_in = bytearray(), bytearray()
    a = MemoryTransport(a_in, b_in, lock)     # A 收 a_in，写 b_in
    b = MemoryTransport(b_in, a_in, lock)     # B 收 b_in，写 a_in
    return a, b


# ---------------- 固件模拟器 ----------------

class FirmwareEmulator(threading.Thread):
    """按 motor_protocol.c 的行为应答帧。transport 为内存端点或 pyserial 封装。"""

    MOTOR_COUNT = 2
    FW_VERSION = (1, 3, 0)

    def __init__(self, transport):
        super().__init__(daemon=True)
        self.port = transport
        self.parser = protocol.FrameParser()
        self.running = True
        self.received = []          # (cmd, payload)
        self.text_lines = []
        self.telem_mask = 0
        self.telem_divider = 1
        self.telem_motor = 0
        self._reply_seq = 0
        self.parameters = {}
        self._tseq = 0
        self._last_telem = 0.0
        self._inbuf = bytearray()
        self._text_bytes = bytearray()

    def _send(self, cmd, payload=b''):
        self.port.write(protocol.build_frame(cmd, payload, 0 if cmd == protocol.RSP_TELEMETRY else self._reply_seq))

    def _ack(self, seq):
        self._send(protocol.RSP_ACK, bytes([seq, 0]))

    def _nak(self, seq, code):
        self._send(protocol.RSP_NAK, bytes([seq, code]))

    def _status_payload(self, motor):
        floats = [0.0, 0.0, 0.0, 0.0, 1.5, 0.5, 0.0, 0.0,
                  24.0, 2.5, 12.0, 3.25, 0.0, 0.0, 0.0, 0.05, 0.4, 0.5]
        payload = struct.pack('<BBBIBI', motor, 3, 2, 0, 7, 42)
        payload += struct.pack('<18f', *floats)
        payload += struct.pack('<I', 9)
        return payload

    def _diag_payload(self, motor):
        return struct.pack(
            '<BIIIIHHBB5fHH', motor,
            0x12, 3560, 3540, 400000,          # board_fault, isr, samples
            0x0111, 0x0082,                     # drv status1/2
            2, 0,                               # ident state/reason
            7.0, 0.5, 1.25, 2047.0, 2048.0,     # pp, ident_off, elec_off, off_b/c
            2050, 2044)                          # raw_b/c

    def _telemetry_payload(self, motor):
        floats = []
        for bit in range(18):
            if self.telem_mask & (1 << bit):
                floats.append({0: 1.5, 3: 12.0}.get(bit, float(bit)))
        payload = struct.pack('<BHBBHI', motor, self._tseq & 0xFFFF, 3, 2,
                              0, self.telem_mask)
        payload += struct.pack('<%df' % len(floats), *floats)
        self._tseq += 1
        return payload

    def run(self):
        while self.running:
            try:
                waiting = self.port.in_waiting
            except Exception:
                break
            data = self.port.read(waiting if waiting else 1)
            if data:
                self._feed(data)
            if self.telem_mask:
                # 真实固件节拍：应用任务 1 kHz × divider
                period = 0.001 * max(1, self.telem_divider)
                now = time.time()
                if now - self._last_telem >= period:
                    self._last_telem = now
                    self._send(protocol.RSP_TELEMETRY,
                               self._telemetry_payload(self.telem_motor))

    def _feed(self, data):
        """按帧头切分：帧交给解析器/处理器，其余字节按文本行处理。"""
        self._inbuf.extend(data)
        while True:
            buf = self._inbuf
            index = buf.find(b'\xAA\x55')
            if index < 0:
                self._text_bytes.extend(buf)
                buf.clear()
                break
            if index > 0:
                self._text_bytes.extend(buf[:index])
                del buf[:index]
                continue
            if len(buf) < 7:
                break                       # 等帧头/长度
            frame_len = buf[4] + 7
            if len(buf) < frame_len:
                break                       # 等整帧
            frame = bytes(buf[:frame_len])
            del buf[:frame_len]
            body = frame[3:5 + frame[4]]
            from binascii import crc_hqx
            if crc_hqx(body, 0) != (frame[5 + frame[4]] |
                                    (frame[6 + frame[4]] << 8)):
                continue                    # CRC 错，丢弃
            seq, cmd = frame[2], frame[3]
            payload = frame[5:5 + frame[4]]
            self.received.append((cmd, payload))
            self._reply_seq = seq
            self._handle(seq, cmd, payload)
        # 文本行
        while b'\n' in self._text_bytes:
            line, self._text_bytes = self._text_bytes.split(b'\n', 1)
            text = line.rstrip(b'\r').decode('ascii', 'replace').strip()
            if text:
                self.text_lines.append(text)
                # 模拟固件的文本回复
                self.port.write(b'QUEUED %s\r\n' % text.encode('ascii'))

    def _handle(self, seq, cmd, payload):
        if cmd == protocol.CMD_PING:
            self._send(protocol.RSP_INFO, bytes([1, self.MOTOR_COUNT,
                                                 *self.FW_VERSION]))
        elif cmd == protocol.CMD_GET_STATUS:
            if payload[0] >= self.MOTOR_COUNT:
                self._nak(seq, protocol.CODE_MOTOR)
            else:
                self._send(protocol.RSP_STATUS, self._status_payload(payload[0]))
        elif cmd == protocol.CMD_GET_DIAG:
            if payload[0] >= self.MOTOR_COUNT:
                self._nak(seq, protocol.CODE_MOTOR)
            else:
                self._send(protocol.RSP_DIAG, self._diag_payload(payload[0]))
        elif cmd == protocol.CMD_MOTOR_ACTION:
            if payload[0] >= self.MOTOR_COUNT or payload[1] > 5:
                self._nak(seq, protocol.CODE_MOTOR if payload[0] >= self.MOTOR_COUNT
                          else protocol.CODE_CMD)
            else:
                self._ack(seq)
        elif cmd == protocol.CMD_SET_TARGET:
            if payload[0] >= self.MOTOR_COUNT:
                self._nak(seq, protocol.CODE_MOTOR)
            elif payload[1] > 3:
                self._nak(seq, protocol.CODE_CMD)
            else:
                self._ack(seq)
        elif cmd == protocol.CMD_TELEM_CONFIG:
            motor, mask, divider = struct.unpack('<BIB', payload)
            if motor >= self.MOTOR_COUNT or divider == 0:
                self._nak(seq, protocol.CODE_VALUE)
            else:
                self.telem_motor = motor
                self.telem_mask = mask
                self.telem_divider = divider
                self._ack(seq)
        elif cmd == protocol.CMD_PARAM_GET:
            motor, pid = struct.unpack('<BH', payload)
            if motor >= self.MOTOR_COUNT:
                self._nak(seq, protocol.CODE_MOTOR)
            elif pid not in protocol.PARAMS:
                self._nak(seq, protocol.CODE_PARAM)
            else:
                self._send(protocol.RSP_PARAM_VALUE,
                           struct.pack('<BHf', motor, pid, self.parameters.get((motor, pid), 2.5)))
        elif cmd == protocol.CMD_PARAM_SET:
            motor, pid, value = struct.unpack('<BHf', payload)
            if motor >= self.MOTOR_COUNT:
                self._nak(seq, protocol.CODE_MOTOR)
            elif pid in protocol.PARAM_READONLY:
                self._nak(seq, protocol.CODE_READONLY)
            elif pid not in protocol.PARAMS:
                self._nak(seq, protocol.CODE_PARAM)
            else:
                self.parameters[(motor, pid)] = value
                self._ack(seq)
        else:
            self._nak(seq, protocol.CODE_CMD)

    def stop(self):
        self.running = False


# ---------------- 测试 ----------------

def wait_until(app, predicate, timeout=3.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        app.processEvents()
        if predicate():
            return True
        time.sleep(0.01)
    return False


def main():
    real = '--real' in sys.argv
    args = [a for a in sys.argv[1:] if not a.startswith('--')]

    if real:
        from serial_link import open_serial
        link_port = args[0] if args else 'COM1'
        dev_port = args[1] if len(args) > 1 else 'COM2'
        device_transport = open_serial(dev_port)
        link = SerialLink()
        link_port_name = link_port
    else:
        host_end, device_end = make_pair()
        device_transport = device_end
        link = SerialLink(factory=lambda _name: host_end)
        link_port_name = 'MEM'

    emulator = FirmwareEmulator(device_transport)
    emulator.start()

    app = QApplication(sys.argv[:1])
    info, status, acks, telems, params = [], [], [], [], []
    texts = []
    link.info_received.connect(info.append)
    link.status_received.connect(status.append)
    link.ack_received.connect(lambda s, ok, code: acks.append((s, ok, code)))
    link.telemetry_received.connect(telems.append)
    link.param_received.connect(lambda m, p, v: params.append((m, p, v)))
    link.text_received.connect(texts.append)
    link.error_occurred.connect(lambda m: print('ERROR:', m))

    assert link.open(link_port_name), '打开链路失败'
    try:
        # 1. PING / INFO
        link.send_frame(protocol.CMD_PING)
        assert wait_until(app, lambda: info), '未收到 INFO'
        assert info[0]['proto'] == 1 and info[0]['motors'] == 2
        assert info[0]['fw'] == '1.3.0'
        print('PASS: INFO', info[0])

        # 2. GET_STATUS
        link.send_frame(protocol.CMD_GET_STATUS,
                        protocol.payload_get_status(0))
        assert wait_until(app, lambda: status), '未收到 STATUS'
        s = status[-1]
        assert s['state'] == 3 and s['mode'] == 2 and s['iq_a'] == 1.5
        assert s['vbus'] == 24.0 and s['speed'] == 12.0
        assert s['pos_target'] == 3.25 and s['saturation_count'] == 9
        print('PASS: STATUS iq=%.2f speed=%.2f vbus=%.1f pos_t=%.2f'
              % (s['iq_a'], s['speed'], s['vbus'], s['pos_target']))

        # 3. SET_TARGET 位置模式
        link.send_frame(protocol.CMD_SET_TARGET,
                        protocol.payload_set_target(0,
                                                    protocol.TARGET_POSITION,
                                                    5.5))
        assert wait_until(app, lambda: acks), 'SET_TARGET 无 ACK'
        assert acks[-1][1] and acks[-1][2] == 0
        print('PASS: SET_TARGET ACK seq=%d' % acks[-1][0])

        # 4. MOTOR_ACTION
        link.send_frame(protocol.CMD_MOTOR_ACTION,
                        protocol.payload_motor_action(1,
                                                      protocol.ACTION_START))
        assert wait_until(app, lambda: len(acks) >= 2)
        assert acks[-1][1]
        print('PASS: MOTOR_ACTION ACK')

        # 5. 遥测流（分频 5 → 模拟器应按 5 ms 节拍发送）
        mask = (1 << 0) | (1 << 3)
        link.send_frame(protocol.CMD_TELEM_CONFIG,
                        protocol.payload_telem_config(0, mask, 5))
        assert wait_until(app, lambda: telems, 3.0), '未收到 TELEMETRY'
        assert emulator.telem_divider == 5 and emulator.telem_motor == 0
        t = telems[-1]
        assert t['mask'] == mask and t['iq_a'] == 1.5 and t['speed'] == 12.0
        count = len(telems)
        assert wait_until(app, lambda: len(telems) > count + 1, 2.0), '遥测未持续'
        print('PASS: TELEMETRY stream (%d frames @ divider=%d)'
              % (len(telems), emulator.telem_divider))

        # 6. 关闭遥测
        link.send_frame(protocol.CMD_TELEM_CONFIG,
                        protocol.payload_telem_config(0, 0, 1))
        assert wait_until(app, lambda: len(acks) >= 3)
        time.sleep(0.1)
        app.processEvents()
        quiet = len(telems)
        time.sleep(0.3)
        app.processEvents()
        assert len(telems) == quiet, '关闭遥测后仍有数据'
        print('PASS: telemetry stopped')

        # 7. 参数读写
        link.send_frame(protocol.CMD_PARAM_GET,
                        protocol.payload_param_get(0, 0x0101))
        assert wait_until(app, lambda: params), '未收到 PARAM_VALUE'
        assert params[-1] == (0, 0x0101, 2.5)
        link.send_frame(protocol.CMD_PARAM_SET,
                        protocol.payload_param_set(0, 0x0111, 2.5))
        assert wait_until(app, lambda: len(acks) >= 4) and acks[-1][1]
        print('PASS: PARAM_GET/SET')

        # 8. 文本命令与二进制共存
        link.send_text('m0 status')
        assert wait_until(app, lambda: emulator.text_lines, 2.0), '文本命令未到达'
        assert wait_until(
            app, lambda: any('QUEUED m0 status' in t for t in texts), 2.0), \
            '上位机未收到文本回复'
        print('PASS: text command coexists (device saw %r, host saw %r)'
              % (emulator.text_lines[-1],
                 [t for t in texts if 'QUEUED' in t][-1].strip()))
        assert emulator.text_lines[-1] == 'm0 status'

        # 9. 设备侧记录的帧数
        cmds = [c for c, _ in emulator.received]
        assert cmds == [protocol.CMD_PING, protocol.CMD_GET_STATUS,
                        protocol.CMD_SET_TARGET, protocol.CMD_MOTOR_ACTION,
                        protocol.CMD_TELEM_CONFIG, protocol.CMD_TELEM_CONFIG,
                        protocol.CMD_PARAM_GET, protocol.CMD_PARAM_SET], cmds
        print('PASS: device received %d frames in expected order' % len(cmds))

        # 10. 诊断帧
        diags = []
        link.diag_received.connect(diags.append)
        link.send_frame(protocol.CMD_GET_DIAG,
                        protocol.payload_get_diag(1))
        assert wait_until(app, lambda: diags), '未收到 DIAG'
        d = diags[-1]
        assert d['motor'] == 1 and d['board_fault'] == 0x12
        assert d['isr_max_cycles'] == 3560 and d['isr_max_steady'] == 3540
        assert d['driver_status1'] == 0x0111 and d['driver_status2'] == 0x0082
        assert d['ident_state'] == 2 and d['ident_pole_pairs'] == 7.0
        assert d['elec_offset_rad'] == 1.25
        assert d['offset_b'] == 2047.0 and d['raw_b'] == 2050
        print('PASS: DIAG snapshot')

        # 11. NAK 错误路径
        nak_before = len(acks)
        link.send_frame(protocol.CMD_PARAM_SET,
                        protocol.payload_param_set(0, 0x012B, 100.0))
        assert wait_until(app, lambda: len(acks) > nak_before and
                          not acks[-1][1]), '只读参数未收到 NAK'
        assert acks[-1][2] == protocol.CODE_READONLY
        link.send_frame(protocol.CMD_GET_STATUS, protocol.payload_get_status(9))
        assert wait_until(app, lambda: len(acks) > nak_before + 1 and
                          not acks[-1][1]), '无效电机未收到 NAK'
        assert acks[-1][2] == protocol.CODE_MOTOR
        link.send_frame(protocol.CMD_PARAM_GET,
                        protocol.payload_param_get(0, 0x9999))
        assert wait_until(app, lambda: len(acks) > nak_before + 2 and
                          not acks[-1][1]), '未知参数未收到 NAK'
        assert acks[-1][2] == protocol.CODE_PARAM
        print('PASS: NAK paths (readonly/motor/param)')

        # 12. 畸形帧（CRC 正确但 payload 截断的 STATUS）不得崩溃
        broken = protocol.build_frame(protocol.RSP_STATUS, b'\x00' * 20)
        link._dispatch(broken)
        app.processEvents()
        assert link.isRunning(), '解析异常导致线程死亡'
        print('PASS: malformed frame dropped safely')

        print('全部端到端联调测试通过。')
    finally:
        link.close()
        emulator.stop()
        emulator.join(timeout=2)


if __name__ == '__main__':
    main()
