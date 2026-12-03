import unittest
from PyQt5.QtCore import QCoreApplication
from telemetry_subscriptions import TelemetrySubscriptions

APP=QCoreApplication.instance() or QCoreApplication([])


class Tests(unittest.TestCase):
    def setUp(self):
        self.sent=[]; self.results=[]
        self.b=TelemetrySubscriptions(lambda *v: self.sent.append(v) or len(self.sent))
        self.b.result.connect(lambda *v:self.results.append(v))
    def ack(self):
        axis,mask,divider=self.sent[-1]; self.b.on_result(axis,mask,divider,True,'ACK')
    def test_union_waits_for_matching_ack(self):
        self.b.request('scope',0,1,10); self.b.request('view',0,2,20)
        self.assertEqual(self.sent,[(0,1,10)]); self.assertEqual(self.results,[])
        self.ack(); self.assertEqual(self.sent[-1],(0,3,10))
        self.assertFalse(any(v[0]=='view' and v[4] for v in self.results))
        self.ack(); self.assertIn(('view',0,2,20,True,'ACK'),self.results)
    def test_remove_one_keeps_other_axis_stream(self):
        self.b.request('scope',0,1,10); self.ack()
        self.b.request('view',0,2,20); self.ack()
        self.b.request('scope',0,0,1)
        self.assertEqual(self.sent[-1],(0,2,20)); self.ack()
        self.b.request('view',0,0,1)
        self.assertEqual(self.sent[-1],(0,0,1))
    def test_timeout_never_automatically_retries(self):
        self.b.request('scope',0,1,10); self.b.request('view',0,2,20)
        self.b.on_result(0,1,10,False,'timeout')
        self.assertEqual(len(self.sent),1)
        self.assertTrue(all(not v[4] for v in self.results))
        self.b.request('scope',0,0,1)
        self.assertEqual(self.sent[-1],(0,2,20))
    def test_rapid_stop_waits_for_stop_ack(self):
        self.b.request('view',0,1,20)
        self.b.request('view',0,0,20)
        self.ack()
        self.assertEqual(self.sent,[(0,1,20),(0,0,1)])
        self.assertEqual(self.results,[])
        self.ack()
        self.assertIn(('view',0,0,20,True,'ACK'),self.results)
    def test_rapid_stop_timeout_never_confirms_cancellation(self):
        self.b.request('view',0,1,20)
        self.b.request('view',0,0,20)
        self.ack()
        self.b.on_result(0,0,1,False,'stop timeout')
        self.assertEqual(self.results,[('view',0,0,20,False,'stop timeout')])
        self.assertEqual(self.sent,[(0,1,20),(0,0,1)])
    def test_remove_consumer_can_confirm_unchanged_shared_configuration(self):
        self.b.request('scope',0,3,10); self.ack()
        self.b.request('view',0,1,20)
        self.results.clear()
        self.b.request('view',0,0,20)
        self.assertEqual(self.sent,[(0,3,10)])
        self.assertTrue(any(v[:5]==('view',0,0,20,True) for v in self.results))
    def test_unsent_full_window_reports_failure(self):
        b=TelemetrySubscriptions(lambda *v:None); result=[]
        b.result.connect(lambda *v:result.append(v))
        b.request('view',1,1,20)
        self.assertEqual(len(result),1); self.assertFalse(result[0][4])
    def test_recording_cleanup_requested_during_nak_is_dispatched(self):
        def cleanup(owner,motor,mask,divider,ok,reason):
            if owner=='recording' and mask and not ok:
                self.b.request(owner,motor,0,divider)
        self.b.result.connect(cleanup)
        self.b.request('recording',0,1,20)
        self.b.on_result(0,1,20,False,'NAK')
        self.assertEqual(self.sent,[(0,1,20),(0,0,1)])
    def test_unsent_start_cleanup_is_not_stranded_by_reentrant_notification(self):
        sent=[]
        b=TelemetrySubscriptions(lambda *v:sent.append(v) and None)
        def cleanup(owner,motor,mask,divider,ok,reason):
            if mask and not ok:b.request(owner,motor,0,divider)
        b.result.connect(cleanup)
        b.request('recording',0,1,20)
        self.assertEqual(sent,[(0,1,20),(0,0,1)])
    def test_ack_for_old_session_does_not_revive_subscription(self):
        self.b.request('scope',0,1,10); self.b.reset()
        self.b.on_result(0,1,10,True,'old')
        self.assertEqual(self.results,[]); self.assertEqual(self.b.desired(0),(0,1))
    def test_axes_independent_and_bad_input_has_no_effect(self):
        self.b.request('scope',0,1,10); self.b.request('view',1,2,20)
        self.assertEqual(self.sent,[(0,1,10),(1,2,20)])
        with self.assertRaises(ValueError): self.b.request('view',1,1,0)
        self.assertEqual(self.b.desired(1),(2,20))


if __name__=='__main__': unittest.main()
