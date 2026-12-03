"""CLI backend routing using fakes only; never enumerate physical devices."""
import contextlib
import io
import unittest
from unittest.mock import Mock, patch
import devil_cli


class CliTests(unittest.TestCase):
    def invoke(self,args):
        with patch('sys.argv',['devil_cli']+args),contextlib.redirect_stdout(io.StringIO()):
            return devil_cli.main()

    def test_missing_winusb_path_does_not_enumerate_or_open(self):
        with patch('winusb_transport.enumerate_winusb') as enum,patch('winusb_transport.WinUSBTransport') as ctor:
            self.assertEqual(self.invoke(['--transport','winusb','info']),2)
            enum.assert_not_called(); ctor.assert_not_called()

    def test_explicit_ports_enumerates_selected_backend_only(self):
        with patch('winusb_transport.enumerate_winusb',return_value=[dict(path='fake')]) as enum,patch('serial.tools.list_ports.comports') as serial:
            self.assertEqual(self.invoke(['--transport','winusb','ports']),0)
            enum.assert_called_once_with(); serial.assert_not_called()

    def test_selected_path_is_used_and_closed(self):
        transport=Mock()
        with patch('winusb_transport.WinUSBTransport',return_value=transport) as ctor,patch.object(devil_cli.Device,'info',return_value={'version':'fake'}):
            self.assertEqual(self.invoke(['--transport','winusb','--device-path','fake','info']),0)
        ctor.assert_called_once_with('fake'); transport.close.assert_called_once_with()

    def test_stats_without_capability_sends_no_request(self):
        with patch('winusb_transport.WinUSBTransport'),patch.object(devil_cli.Device,'caps',return_value=dict(boot=7,feature_bits=0)),patch.object(devil_cli.Device,'request') as request:
            self.assertEqual(self.invoke(['--transport','winusb','--device-path','fake','usb-stats']),1)
            request.assert_not_called()


if __name__=='__main__':unittest.main()
