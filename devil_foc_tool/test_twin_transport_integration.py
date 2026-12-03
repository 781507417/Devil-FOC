"""Explicit Qt offline integration: no OS port discovery or device open."""
import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import struct
import time
import unittest
from unittest.mock import patch,PropertyMock
from PyQt5.QtWidgets import QApplication
from main import MainWindow
import protocol
from impedance_codec import CAP_IMPEDANCE

APP=QApplication.instance() or QApplication([])


class Tests(unittest.TestCase):
    def setUp(self):
        self.w=MainWindow(refresh_ports=False); self.w.poll_timer.stop(); self.w.health_timer.stop()
        self.w.commands.begin_session(1); self.w._ready=True
        self.connected=patch.object(type(self.w.link),'is_open',new_callable=PropertyMock,return_value=True)
        self.connected.start()
        self.sent=[]
        self.w.commands.send=lambda cmd,payload,**kw:self.sent.append((cmd,payload)) or kw['seq']
    def tearDown(self): self.connected.stop(); self.w.close(); APP.processEvents()
    def ack(self):
        seq,item=next((s,i) for s,i in self.w.commands.pending.items() if i['cmd']==5)
        now=time.perf_counter(); self.w.commands.on_transmitted(1,seq,5,now)
        self.assertTrue(self.w.commands.on_frame(1,seq,0x83,bytes((seq,0)),now))
    def test_view_page_and_union_do_not_send_motion(self):
        self.assertTrue(hasattr(self.w,'motor_view_tab'))
        self.w._send_telem_config(0,1,10); self.ack()
        self.w.motor_view_tab.telem_config_requested.emit(0,2,20); self.ack()
        self.assertEqual(struct.unpack('<BIB',[p for cmd,p in self.sent if cmd==5][-1]),(0,3,10))
        self.w._send_telem_config(0,0,1); self.ack()
        self.assertEqual(struct.unpack('<BIB',[p for cmd,p in self.sent if cmd==5][-1]),(0,2,20))
        self.assertTrue(all(cmd in (5,6) for cmd,_ in self.sent))
        self.assertIn('电机视图',[self.w.tabs.tabText(i) for i in range(self.w.tabs.count())])
    def test_backend_selection_is_lazy_and_scope_hidden(self):
        with patch('main.enumerate_winusb',side_effect=AssertionError('must be explicit')):
            self.w.transport_combo.setCurrentIndex(1)
        self.assertEqual(self.w.port_combo.count(),0)
        with patch.object(self.w.scope_tab,'set_render_active') as setter:
            self.w.tabs.setCurrentWidget(self.w.motor_view_tab)
            setter.assert_called_with(False)
    def test_stats_reply_requires_same_boot(self):
        self.w.jobs.caps=dict(boot=7,feature_bits=1024,config_mask=1,init_reason=0)
        seq=self.w.commands.submit(protocol.CMD_GET_TRANSPORT_STATS,struct.pack('<I',7),quiet=True)
        now=time.perf_counter(); self.w.commands.on_transmitted(1,seq,0x1c,now)
        packet=struct.pack('<IBBHIIIIIHHII',8,1,1,0,1,2,0,0,0,2,0,2,0)
        self.assertFalse(self.w.commands.on_frame(1,seq,0x90,packet,now))
        packet=struct.pack('<I',7)+packet[4:]
        self.assertTrue(self.w.commands.on_frame(1,seq,0x90,packet,now))
        self.assertEqual(self.w._device_transport_stats['boot'],7)

    def _set_impedance_poll_context(self):
        self.w.impedance.caps=dict(boot=7, feature_bits=CAP_IMPEDANCE,
                                   config_mask=3, init_reason=0)
        self.w._states={0: {'mode': 4}, 1: {'mode': 2}}
        self.w.tabs.setCurrentWidget(self.w.motor_view_tab)

    def test_replay_view_adds_no_live_poll_requests(self):
        self._set_impedance_poll_context()
        combo=self.w.motor_view_tab.source_combo
        combo.setCurrentIndex(combo.findData('replay'))
        self.w._poll_status()
        self.assertEqual(self.sent,[(protocol.CMD_GET_STATUS, b'\x00'),
                                    (protocol.CMD_GET_STATUS, b'\x01')])

    def test_live_view_keeps_impedance_poll_for_impedance_axis(self):
        self._set_impedance_poll_context()
        self.w._poll_status()
        self.assertEqual(self.sent,[(protocol.CMD_GET_STATUS, b'\x00'),
                                    (0x1b, struct.pack('<IB', 7, 0)),
                                    (protocol.CMD_GET_STATUS, b'\x01')])


if __name__=='__main__': unittest.main()
