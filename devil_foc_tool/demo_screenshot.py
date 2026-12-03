# -*- coding: utf-8 -*-
"""演示/截图脚本：用内存管道接固件模拟器，产生正弦遥测并截图各页面。

用法:  python demo_screenshot.py [--hold]
"""
import math
import struct
import sys
import threading
import time

from PyQt5.QtWidgets import QApplication

import protocol
import main as entry
from serial_link import SerialLink
from test_loopback import make_pair


class SineEmulator(threading.Thread):
    """应答协议帧，并按 50 Hz 推送正弦遥测（iq/speed/vbus）。"""

    def __init__(self, transport):
        super().__init__(daemon=True)
        self.port = transport
        self.parser = protocol.FrameParser()
        self.running = True
        self.mask = 0
        self.divider = 5
        self.t0 = time.time()
        self._tseq = 0
        self._reply_seq = 0
        self.parameters = {}
        from sensorless_demo import FeedbackDemo
        self.feedback = FeedbackDemo(self._send)

    def _send(self, cmd, payload=b''):
        self.port.write(protocol.build_frame(cmd, payload,
            0 if cmd == protocol.RSP_TELEMETRY else self._reply_seq))

    def run(self):
        while self.running:
            waiting = self.port.in_waiting
            data = self.port.read(waiting if waiting else 1)
            for seq, cmd, payload in self.parser.feed(data):
                self._reply_seq = seq
                self._handle(seq, cmd, payload)
            if self.mask:
                t = time.time() - self.t0
                iq = 1.2 * math.sin(2 * math.pi * 0.8 * t)
                speed = 20.0 * math.sin(2 * math.pi * 0.3 * t)
                vbus = 24.0 + 0.6 * math.sin(2 * math.pi * 2.0 * t)
                floats = []
                for bit in range(26):
                    if self.mask & (1 << bit):
                        available = self.feedback.configs[0].source in (1,2)
                        simulated = {18:(20*t+.02) % (2*math.pi), 19:20., 20:.8, 21:.006, 22:.02, 23:.03, 24:2*math.sin(t), 25:2*math.cos(t)}
                        floats.append(simulated[bit] if bit >= 18 and available else float('nan') if bit >= 18 else {0:iq,3:speed,6:vbus,4:t % 6.28}.get(bit,0.0))
                payload = struct.pack('<BHBBHI', 0, self._tseq & 0xFFFF, 3, 2,
                                      0, self.mask)
                payload += struct.pack('<%df' % len(floats), *floats)
                self._tseq += 1
                self._send(protocol.RSP_TELEMETRY, payload)
                time.sleep(0.001 * max(1, self.divider))

    def _handle(self, seq, cmd, payload):
        if self.feedback.handle(seq, cmd, payload): return
        if cmd == protocol.CMD_PING:
            self._send(protocol.RSP_INFO, bytes([1, 2, 1, 5, 0]))
        elif cmd == protocol.CMD_GET_STATUS:
            floats = [0.4, -0.32, -0.08, -0.05, 1.18, 1.2, 0.31, 23.9,
                      24.0, 1.57, 18.4, 3.14, 0.02, 1.57, 0.021, 0.55,
                      0.32, 0.13]
            p = struct.pack('<BBBIBI', payload[0], 3, 2, 0, 7, 128)
            p += struct.pack('<18f', *floats)
            p += struct.pack('<I', 3)
            self._send(protocol.RSP_STATUS, p)
        elif cmd == protocol.CMD_GET_DIAG:
            p = struct.pack('<BIIIIHHBB5fHH', payload[0],
                            0, 3620, 3580, 512000,
                            0x0000, 0x0082, 0, 0,
                            0.0, 0.0, 1.25, 2047.0, 2048.5,
                            2049, 2047)
            self._send(protocol.RSP_DIAG, p)
        elif cmd == protocol.CMD_TELEM_CONFIG:
            _motor, self.mask, self.divider = struct.unpack('<BIB', payload)
            self._send(protocol.RSP_ACK, bytes([seq, 0]))
        elif cmd == protocol.CMD_PARAM_GET:
            motor, pid = struct.unpack('<BH', payload)
            values = {0x0101: 0.45, 0x0102: 320.0, 0x0103: 0.02,
                      0x0104: 0.15, 0x0105: 2.0, 0x0106: 8.0,
                      0x0107: 60.0, 0x0108: 0.037, 0x0109: 7.0,
                      0x010A: 1.0, 0x010B: 0.5, 0x010C: 1.0,
                      0x010D: 0.65, 0x010E: 8.0, 0x010F: 30.0,
                      0x0110: 0.3, 0x0111: 5.0, 0x0112: 0.0,
                      0x0113: 0.0, 0x0114: 0.0, 0x0115: 0.0,
                      0x0116: 0.0, 0x0117: 0.0, 0x0118: 0.0,
                      0x0119: 150.0, 0x011A: 12.0, 0x011B: 1.0,
                      0x011C: 1500.0, 0x011D: 60.0, 0x011E: 25.0,
                      0x011F: 8000.0, 0x0120: 300.0, 0x0121: 120.0,
                      0x0122: 1.5, 0x0123: 2.0, 0x0124: 4.0,
                      0x0125: 0.08, 0x0126: 0.4, 0x0127: 0.02,
                      0x0128: 0.080585, 0x0129: 20.0, 0x012A: 1.25,
                      0x012B: 2047.0, 0x012C: 2048.5, 0x012D: 2049.0,
                      0x012E: 2047.0, 0x012F: 10000.0, 0x0130: 10000.0}
            self._send(protocol.RSP_PARAM_VALUE,
                       struct.pack('<BHf', motor, pid,
                                   self.parameters.get((motor, pid), values.get(pid, 0.0))))
        elif cmd == protocol.CMD_PARAM_SET:
            motor, pid, value = struct.unpack('<BHf', payload)
            self.parameters[(motor, pid)] = value
            self._send(protocol.RSP_ACK, bytes([seq, 0]))
        elif cmd in (protocol.CMD_MOTOR_ACTION, protocol.CMD_SET_TARGET):
            self._send(protocol.RSP_ACK, bytes([seq, 0]))
        else:
            self._send(protocol.RSP_NAK, bytes([seq, 3]))


def main():
    app = QApplication(sys.argv[:1])
    import theme
    theme.apply(app)
    host, device = make_pair()
    emulator = SineEmulator(device)
    emulator.start()

    # 让 MainWindow 用内存端点代替真实串口
    entry.SerialLink = lambda *a, **k: SerialLink(factory=lambda _n: host, **k)
    window = entry.MainWindow(refresh_ports=False)
    window.show()
    window.port_combo.addItem('MEM - 演示模拟器', 'MEM')
    window.port_combo.setCurrentIndex(window.port_combo.count() - 1)

    def step_connect():
        window.toggle_connect()

    def step_scope():
        window.tabs.setCurrentIndex(1)
        # 模拟器按 divider 节拍推送：分频 20 -> dt = 20 ms，X 轴时间刻度正确
        window.scope_tab.divider_spin.setValue(20)
        window.scope_tab.window_spin.setValue(1000)
        window.scope_tab.start_btn.setChecked(True)

    def step_param():
        window.tabs.setCurrentIndex(2)
        window.param_tab._read_all()

    def step_diag():
        window.tabs.setCurrentIndex(3)
        window.diag_tab._request()

    def step_shots():
        for index, name in enumerate(['control', 'scope', 'param', 'diag', 'console', 'capture', 'comm']):
            window.tabs.setCurrentIndex(index)
            if name == 'param':
                window.param_tab._read_all()
            if name == 'diag':
                window.diag_tab._request()
            app.processEvents()
            time.sleep(0.35)
            app.processEvents()
            window.grab().save('demo_%s.png' % name)
            print('saved demo_%s.png' % name)

    from PyQt5.QtCore import QTimer
    QTimer.singleShot(200, step_connect)
    QTimer.singleShot(600, step_scope)
    QTimer.singleShot(3000, step_diag)
    QTimer.singleShot(3600, step_shots)
    QTimer.singleShot(6600, window.close)  # async serial/writer shutdown; lastWindowClosed quits
    app.exec_()
    emulator.running = False
    print('demo done')


if __name__ == '__main__':
    main()
