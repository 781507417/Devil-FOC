"""Offline transport ownership tests; never loads SetupAPI or enumerates USB."""
import unittest
from unittest.mock import patch
from winusb_transport import WinUSBTransport, enumerate_winusb, open_transport


class Session:
    def __init__(self):
        self.events=[]; self.result=None; self.fail=None; self.count=None
    def submit_read(self, size):
        self.events.append(('read',size)); return object()
    def poll_read(self, token):
        if self.fail: raise self.fail
        result=self.result; self.result=None; return result
    def write(self, data, timeout_ms):
        self.events.append(('write',bytes(data),timeout_ms))
        return len(data) if self.count is None else self.count
    def close(self): self.events.append(('cancel_drain_close',))


class Api:
    def __init__(self): self.session=Session(); self.paths=[]
    def open(self,path): self.paths.append(path); return self.session
    def enumerate(self): return [{'path':'device-A','label':'Devil FOC WinUSB'}]


class Tests(unittest.TestCase):
    def test_only_explicit_enumeration_uses_api(self):
        api=Api(); self.assertEqual(enumerate_winusb(api)[0]['path'],'device-A')
        self.assertEqual(api.paths,[])
    def test_completed_read_buffer_is_consumed_before_rearming(self):
        api=Api(); t=WinUSBTransport('device-A',api=api)
        self.assertEqual(t.in_waiting,0)
        api.session.result=b'abcdef'
        self.assertEqual(t.in_waiting,6)
        self.assertEqual(t.read(2),b'ab')
        self.assertEqual(len(api.session.events),1)
        self.assertEqual(t.read(9),b'cdef')
        self.assertEqual(len(api.session.events),2)
        t.close()
    def test_empty_completion_rearms_without_spinning(self):
        api=Api(); t=WinUSBTransport('device-A',api=api)
        api.session.result=b''
        self.assertEqual(t.in_waiting,0)
        self.assertEqual(len(api.session.events),2)
        t.close()
    def test_close_drains_and_is_idempotent(self):
        api=Api(); t=WinUSBTransport('device-A',api=api)
        t.close(); t.close()
        self.assertFalse(t.is_open)
        self.assertEqual(api.session.events[-1],('cancel_drain_close',))
        self.assertEqual(api.session.events.count(('cancel_drain_close',)),1)
        with self.assertRaises(OSError): t.write(b'x')
    def test_write_reports_short_result_without_retry(self):
        api=Api(); t=WinUSBTransport('device-A',api=api)
        api.session.count=1
        self.assertEqual(t.write(b'command'),1)
        self.assertEqual(sum(e[0]=='write' for e in api.session.events),1)
        t.close()
    def test_read_failure_closes_before_raising(self):
        api=Api(); t=WinUSBTransport('device-A',api=api)
        api.session.fail=OSError('disconnected')
        with self.assertRaises(OSError): _=t.in_waiting
        self.assertFalse(t.is_open)
        self.assertEqual(api.session.events[-1],('cancel_drain_close',))
    def test_oversize_completion_is_rejected(self):
        api=Api(); t=WinUSBTransport('device-A',api=api)
        api.session.result=b'x'*(t.READ_SIZE+1)
        with self.assertRaises(OSError): _=t.in_waiting
        self.assertFalse(t.is_open)
    def test_factory_does_not_fallback_after_winusb_failure(self):
        with patch('winusb_transport.WinUSBTransport',side_effect=OSError('open')) as w:
            with self.assertRaises(OSError): open_transport('winusb://device-A')
            w.assert_called_once_with('device-A')


if __name__=='__main__': unittest.main()
