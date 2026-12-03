"""Offline behavior regressions for batching; never opens a device."""
import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import io
import math
import struct
import threading
import unittest
import numpy as np
from PyQt5.QtWidgets import QApplication
import protocol
from serial_link import SerialLink
from capture import CaptureRecorder,FIELDS
from scope_tab import ScopeTab
import scope_analysis

APP=QApplication.instance() or QApplication([])

def sample(i=0,mask=1):
    return dict(motor=0,mask=mask,iq_a=float(i),rx_monotonic=10+i*.001,
                sample_seq=i,generation=7,mode=4,state=3,faults=0)

class PipelineTests(unittest.TestCase):
    def test_batch_sink_is_one_call_and_keeps_all_raw_samples(self):
        link=SerialLink(buffered_telemetry=True)
        batches=[]
        link.set_telemetry_batch_sink(batches.append)
        frame=protocol.build_frame(protocol.RSP_TELEMETRY,
            struct.pack('<BHBBHIf',0,1,3,4,0,1,2.5))
        link._dispatch(frame*80)
        self.assertEqual(len(batches),1)
        self.assertEqual(len(batches[0]),80)
        self.assertEqual([s['sample_seq'] for s in batches[0]],list(range(80)))
        self.assertTrue(all(s['iq_a']==2.5 for s in batches[0]))
        self.assertEqual(link.metrics_snapshot()['telemetry_received'],80)

    def test_recorder_batch_capacity_and_metadata(self):
        rec=CaptureRecorder(queue_capacity=2)
        rec._accepting=True  # no disk worker: deterministic capacity boundary
        self.assertEqual(rec.enqueue_batch([sample(i) for i in range(3)]),2)
        state=rec.snapshot()
        self.assertEqual((state['accepted'],state['dropped'],state['queued']),(2,1,2))
        self.assertEqual(FIELDS[-4:],('mode','state','faults','generation'))
        row=rec._queue.get_nowait()
        self.assertEqual(tuple(row[-4:]),(4,3,0,7))

    def test_scope_hidden_gates_render_but_retains_raw_data(self):
        scope=ScopeTab(1)
        scope.set_render_active(False)
        scope.on_telemetry_batch([sample(i) for i in range(120)])
        scope._redraw();scope._refresh_analysis()
        self.assertIsNone(scope._display_data)
        self.assertEqual(scope._count[0],120)
        scope.set_render_active(True);scope._redraw()
        self.assertEqual(len(scope._display_data[0]),120)
        self.assertEqual(scope._display_data[1]['iq_a'][-1],119)
        scope.close()

    def test_scope_wrap_and_sparse_masks_preserve_nan(self):
        scope=ScopeTab(1)
        n=scope._cap+53
        values=[sample(i,1 if i%2 else 0) for i in range(n)]
        scope.on_telemetry_batch(values)
        self.assertEqual(scope._time_origin,10.0)
        times,data=scope._read_display(0,n-scope._cap,n,['iq_a'])
        expected=np.arange(n-scope._cap,n,dtype=float)
        expected[expected%2==0]=np.nan
        np.testing.assert_equal(data['iq_a'],expected)
        self.assertAlmostEqual(times[-1],10+(n-1)*.001)
        scope.close()

    def test_peak_envelope_keeps_impulse_and_nan_gap(self):
        x=np.arange(10000,dtype=float);y=np.zeros(10000)
        y[1234]=99.;y[4990:5010]=np.nan
        px,py=scope_analysis.peak_envelope(x,y,200)
        self.assertEqual(np.nanmax(py),99.)
        self.assertLess(len(px),1500)
        self.assertTrue(np.any(np.isnan(py[(px>=4990)&(px<=5010)])))
        self.assertTrue(np.all(np.diff(px)>=0))
        rows=scope_analysis.waveform_stats_many(x,{'iq_a':y},(0,9999))
        self.assertEqual(rows['iq_a']['count'],9980)
        self.assertEqual(rows['iq_a']['total'],10000)

    def test_batch_overflow_preserves_raw_sink_and_generation(self):
        class TinyLink(SerialLink):TELEMETRY_CAPACITY=3
        link=TinyLink(buffered_telemetry=True)
        raw=[];link.set_telemetry_batch_sink(raw.extend)
        frame=protocol.build_frame(protocol.RSP_TELEMETRY,
            struct.pack('<BHBBHIf',0,1,3,4,0,1,2.5))
        link._generation=19
        link._dispatch(frame*7)
        kept=link.drain_telemetry()
        self.assertEqual(len(raw),7)
        self.assertEqual([s['sample_seq'] for s in kept],[4,5,6])
        self.assertTrue(all(s['generation']==19 for s in raw))
        self.assertEqual(link.metrics_snapshot()['telemetry_dropped'],4)

    def test_batch_sink_mutation_and_failure_leave_display_intact(self):
        link=SerialLink(buffered_telemetry=True)
        def bad_sink(samples):
            samples[0]['iq_a']=999
            raise OSError('simulated enqueue failure')
        link.set_telemetry_batch_sink(bad_sink)
        frame=protocol.build_frame(protocol.RSP_TELEMETRY,
            struct.pack('<BHBBHIf',0,1,3,4,0,1,2.5))
        link._dispatch(frame*5)
        self.assertEqual([s['iq_a'] for s in link.drain_telemetry()],[2.5]*5)
        self.assertEqual(link.metrics_snapshot()['sink_errors'],1)

    def test_batch_disk_failure_never_counts_incomplete_rows_written(self):
        class FailAfterHeader(io.StringIO):
            def write(self,text):
                if self.tell()>0:raise OSError('simulated batch failure')
                return super().write(text)
        rec=CaptureRecorder()
        # Preload actual row data, then exercise the production writer directly.
        rec._accepting=True
        self.assertEqual(rec.enqueue_batch([sample(i) for i in range(10)]),10)
        rec._stop.set()
        rec._run(FailAfterHeader())
        state=rec.snapshot()
        self.assertEqual((state['written'],state['dropped'],state['queued']),(0,10,0))
        self.assertEqual(state['state'],'error')

    def test_mask_cache_is_bounded_and_layout_remains_correct(self):
        for mask in range(100):
            count=mask.bit_count()
            result=protocol.parse_telemetry(struct.pack('<BHBBHI%df'%count,
                0,1,3,0,0,mask,*range(count)))
            self.assertEqual(result['mask'],mask)
        self.assertLessEqual(protocol._channel_layout.cache_info().currsize,64)

if __name__=='__main__':unittest.main()
