import struct
import unittest
from transport_stats import parse_stats,reply_matches


class Tests(unittest.TestCase):
    def payload(self,boot=7,backend=1,flags=1,reserved=0):
        return struct.pack('<IBBHIIIIIHHII',boot,backend,flags,reserved,100,200,3,4,5,8,2,30,1)
    def test_golden_fields(self):
        payload=self.payload(); self.assertEqual(len(payload),40)
        got=parse_stats(payload)
        self.assertEqual((got['rx_bytes'],got['tx_completed_bytes'],got['telemetry_dropped']),(100,200,5))
        self.assertEqual((got['queue_high_water'],got['queue_depth'],got['completed_batches']),(8,2,30))
    def test_identity_and_malformed_guards(self):
        self.assertTrue(reply_matches(0x1c,struct.pack('<I',7),0x90,self.payload()))
        self.assertFalse(reply_matches(0x1c,struct.pack('<I',8),0x90,self.payload()))
        for data in (self.payload()[:-1],self.payload(boot=0),self.payload(backend=2),self.payload(flags=2),self.payload(reserved=1)):
            with self.assertRaises(ValueError): parse_stats(data)
    def test_protocol_schema_and_tracker_match(self):
        import protocol
        from command_tracker import CommandTracker,REPLIES
        self.assertEqual(protocol.CMD_GET_TRANSPORT_STATS,0x1c)
        self.assertEqual(REPLIES[0x1c],0x90)
        self.assertEqual(protocol.decode(0x90,self.payload())['backend'],1)
        self.assertEqual(CommandTracker.key(0x1c,b'\x07\0\0\0'),(0x1c,b'\x07\0\0\0'))


if __name__=='__main__': unittest.main()
