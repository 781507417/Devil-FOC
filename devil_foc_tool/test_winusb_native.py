"""Exercise native OVERLAPPED ownership with fake DLLs, never device APIs."""
import ctypes as C
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
from winusb_transport import _NativeSession


class NativeTests(unittest.TestCase):
    def session(self, immediate=False, count=3):
        events=[]
        def submit(interface,pipe,buffer,length,n,ov):
            events.append('submit'); C.memmove(buffer,b'abc',min(length,3))
            n._obj.value=count
            C.set_last_error(997)
            return immediate
        def finish(interface,ov,n,wait):
            events.append('drain' if wait else 'poll')
            if not wait:
                C.set_last_error(996); return False
            C.set_last_error(995); return False
        api=SimpleNamespace(kernel=SimpleNamespace(
            CreateEventW=Mock(return_value=77),
            CancelIoEx=Mock(side_effect=lambda *a:events.append('cancel') or True),
            CloseHandle=Mock(side_effect=lambda *a:events.append('close') or True),
            WaitForSingleObject=Mock(return_value=258)),
            usb=SimpleNamespace(WinUsb_ReadPipe=submit,WinUsb_WritePipe=submit,
                WinUsb_GetOverlappedResult=Mock(side_effect=finish),
                WinUsb_Free=Mock(side_effect=lambda *a:events.append('free') or True)),
            error=lambda op:OSError(C.get_last_error(),op))
        session=_NativeSession.__new__(_NativeSession)
        session.api=api; session.file=88; session.interface=C.c_void_p(99)
        session.read_token=None; session.in_pipe=0x81; session.out_pipe=1
        return session,events

    def test_pending_read_keeps_memory_until_cancel_drains(self):
        s,events=self.session(); token=s.submit_read(64)
        self.assertIsNone(s.poll_read(token)); self.assertTrue(token.pending)
        self.assertIs(s.read_token,token); self.assertEqual(token.buffer.raw[:3],b'abc')
        s.close(); s.close()
        self.assertEqual(events,['submit','poll','cancel','drain','close','free','close'])
        self.assertFalse(token.pending)

    def test_immediate_read_releases_event_without_cancel(self):
        s,events=self.session(immediate=True)
        token=s.submit_read(64)
        self.assertEqual(s.poll_read(token),b'abc')
        self.assertEqual(events,['submit','close'])
        with self.assertRaises(OSError): s.poll_read(token)
        s.close()

    def test_write_timeout_is_drained_once_without_retry(self):
        s,events=self.session()
        with self.assertRaises(TimeoutError):s.write(b'abc',200)
        self.assertEqual(events,['submit','cancel','drain','close'])
        s.close()

    def test_immediate_oversize_read_is_invalid(self):
        s,events=self.session(immediate=True,count=65)
        with self.assertRaises(OSError):s.submit_read(64)
        s.close()

    def test_immediate_oversize_write_is_invalid(self):
        s,events=self.session(immediate=True,count=65)
        with self.assertRaises(OSError):s.write(b'abc',200)
        s.close()


if __name__=='__main__':unittest.main()
