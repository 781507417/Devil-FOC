"""Identical baseline/current CPU workloads, no ports or device enumeration."""
import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import argparse,json,time,sys,statistics,io
from pathlib import Path

def run(root,runs=5):
    sys.path.insert(0,str(Path(root).resolve()))
    import numpy as np
    from PyQt5.QtWidgets import QApplication
    from serial_link import SerialLink
    from scope_tab import ScopeTab
    from capture import CaptureRecorder
    import protocol,struct
    app=QApplication.instance() or QApplication([])
    mask=protocol.TELEM_MASK_ALL
    payload=struct.pack('<BHBBHI26f',0,1,3,4,0,mask,*[float(i) for i in range(26)])
    frame=protocol.build_frame(protocol.RSP_TELEMETRY,payload)
    samples=[dict(motor=0,mask=mask,rx_monotonic=1+i*.001,sample_seq=i,
        **{channel.key:float(i%31) for channel in protocol.CHANNELS}) for i in range(20000)]
    result=[]
    for _ in range(runs):
        link=SerialLink(buffered_telemetry=True)
        t=time.perf_counter()
        for __ in range(200):link._dispatch(frame*100);link.drain_telemetry()
        parse=time.perf_counter()-t
        assert link.metrics_snapshot()['telemetry_received']==20000
        scope=ScopeTab(1)
        t=time.perf_counter()
        for i in range(0,len(samples),100):scope.on_telemetry_batch(samples[i:i+100])
        ingest=time.perf_counter()-t
        for box in scope.channel_boxes.values():box.setChecked(True)
        if hasattr(scope,'set_visible_channels'):
            scope.set_visible_channels([channel.key for channel in protocol.CHANNELS])
        scope._window=10000
        t=time.perf_counter()
        for __ in range(15):scope._last_render=None;scope._redraw();scope._refresh_analysis()
        render=time.perf_counter()-t
        if hasattr(scope,'set_render_active'):scope.set_render_active(False)
        t=time.perf_counter()
        for __ in range(15):scope._last_render=None;scope._redraw();scope._refresh_analysis()
        hidden=time.perf_counter()-t
        rec=CaptureRecorder(queue_capacity=25000);rec._accepting=True
        t=time.perf_counter()
        for i in range(0,len(samples),100):
            if hasattr(rec,'enqueue_batch'):rec.enqueue_batch(samples[i:i+100])
            else:
                for s in samples[i:i+100]:rec.enqueue(s)
        capture=time.perf_counter()-t
        assert rec.snapshot()['accepted']==20000
        rec._stop.set()
        t=time.perf_counter();rec._run(io.StringIO());write=time.perf_counter()-t
        assert rec.snapshot()['written']==20000 and not rec.snapshot()['error']
        result.append(dict(parse_s=parse,frames_per_s=20000/parse,scope_ingest_s=ingest,
            scope_render_analysis_15_s=render,hidden_15_s=hidden,capture_enqueue_s=capture,csv_write_s=write))
        scope.close();app.processEvents()
    return dict(root=str(root),kind='offline CPU only',frames=20000,runs=result,
        medians={key:statistics.median(row[key] for row in result) for key in result[0]})

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',default=str(Path(__file__).parent));parser.add_argument('--runs',type=int,default=5)
    parser.add_argument('--output')
    args=parser.parse_args();report=run(args.root,args.runs)
    text=json.dumps(report,indent=2)
    if args.output:Path(args.output).write_text(text,encoding='utf-8')
    print(text)
