"""Offline small-position/static-friction diagnosis. No device access.

This intentionally simplified outer-loop fixture uses production foc_step with
an idealized first-order current actuator. It cannot establish the real motor's
friction, electrical dynamics, noise floor, or the cause of a hardware symptom.
"""
import argparse
import hashlib
import itertools
import json
import os
from pathlib import Path
import subprocess
import time

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'.build/position_stiction_20261123')
    parser.add_argument('--seconds',type=float,default=12.)
    parser.add_argument('--quick',action='store_true',help='Cold positive 1/3/5 degree cases only')
    args=parser.parse_args()
    if not 5<=args.seconds<=12:parser.error('seconds must be 5..12')
    args.output.mkdir(parents=True,exist_ok=True)
    trace_dir=args.output/'traces';trace_dir.mkdir(exist_ok=True)
    binary=args.output/'test_position_stiction.exe'
    sources=[ROOT/'src'/name for name in ('foc.c','foc_ctrl.c','foc_observer.c','foc_sensorless.c')]
    sources+=[ROOT/'tests/test_position_stiction.c']
    env=dict(os.environ,TMP=str(args.output.resolve()),TEMP=str(args.output.resolve()))
    subprocess.run(['gcc','-pipe','-std=c99','-O2','-Wall','-Wextra','-Werror','-pedantic',
        '-I',str(ROOT/'include'),*(str(p) for p in sources),'-lm','-o',str(binary)],check=True,env=env)
    cases=[]
    for profile,history,direction,step,friction in itertools.product(range(2),
            (0,) if args.quick else range(3),(1,) if args.quick else (-1,1),
            (1.,3.,5.),(0.,.02,.1,.2)):
        name=f'p{profile}_h{history}_d{direction}_step{step:g}_fs{friction:g}'
        trace=int(direction==1 and friction==.1 and step in (1.,3.))
        cases.append(dict(name=name,profile=profile,history=history,direction=direction,
            step_deg=step,static_a=friction,seconds=args.seconds,trace=trace))
    input_text='\n'.join(' '.join(str(c[k]) for k in
        ('name','profile','history','direction','step_deg','static_a','seconds','trace')) for c in cases)+'\n'
    (args.output/'inputs.txt').write_text(input_text,encoding='ascii')
    started=time.perf_counter()
    with (args.output/'results.jsonl').open('w',encoding='ascii') as out:
        completed=subprocess.run([str(binary),str(trace_dir.resolve())],input=input_text,text=True,
            stdout=out,stderr=subprocess.PIPE,timeout=300)
    if completed.returncode:raise RuntimeError(completed.stderr)
    rows=[json.loads(line) for line in (args.output/'results.jsonl').read_text().splitlines()]
    assert len(rows)==len(cases)
    # Same input runs without a trace write and must match its numeric result.
    first=input_text.splitlines()[0].rsplit(' ',1)[0]+' 0\n'
    repeat=subprocess.run([str(binary),str(trace_dir.resolve())],input=first,text=True,capture_output=True,check=True)
    assert json.loads(repeat.stdout)==rows[0]
    by_case={(r['profile'],r['history'],r['direction'],r['step_deg'],r['static_a']):r for r in rows}
    if not args.quick:
        # The ideal model is symmetric; a large mismatch is a fixture warning.
        for p,h,deg,fs in itertools.product(range(2),range(3),(1.,3.,5.),(0.,.02,.1,.2)):
            a=by_case[p,h,1,deg,fs];b=by_case[p,h,-1,deg,fs]
            assert abs(a['final_error_deg']+b['final_error_deg'])<.05,(a['case'],b['case'])
    provenance=sources+[ROOT/'include/foc.h',ROOT/'include/foc_ctrl.h',Path(__file__).resolve()]
    report=dict(kind='focused_cascade_stiction_hypothesis_not_identification',schema=1,
        definitions=dict(profile0='speed PI .02/.2, position P5',profile1='speed PI .4/2, position P10',
            history0='cold start from rest after STOP with cleared controller state',
            history1='90deg then return, 2s per leg, hot small step from actual final angle',
            history2='90deg then return, STOP/passive settling until abs(speed)<1e-4, then cold small step',
            first_motion='first actual displacement >=0.05 degree from small-step anchor',
            first_release='first static-friction breakaway; -1 for zero static friction or no release',
            settled_final='earliest entry into the final continuous <=0.1deg interval lasting >=0.2s; -1 if absent',
            final_error='instantaneous error at the end of the finite observation, not steady-state error',
            tail='last 1 second, including error range, peak speed, and exact static sticking fraction',
            current_limit_fraction='fraction with abs(q_target_a)>=0.999A; output clipping proximity, not phase overcurrent',
            speed_integral_limit_fraction='fraction with abs(speed integral)>=0.999A; integral state at its configured limit',
            negative_time='event did not occur within the simulated window'),
        assumptions=dict(current_actuator_tau_s=.001,accel_per_a=600.,drag_per_s=10.,
            static_friction_a=[0,.02,.1,.2],kinetic_to_static_ratio=.6,
            current_limit_a=1.,speed_limit_rad_s=5.,outer_period_s=.001,
            ideal_encoder=True,current_amp_per_count=.0001,current_adc_max=65535,
            current_filter_alpha=.2,current_pid=[.6,25.,0.],
            pwm_voltage_not_used_by_actuator=True,no_measurement_noise=True,
            mechanical_parameters_not_identified=True),
        source_sha256={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in provenance},
        executable_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
        model_invariants_passed=True,stop_and_numeric_fault_invariants_passed=True,deterministic_repeat=True,
        count=len(rows),elapsed_s=round(time.perf_counter()-started,3),results=rows)
    (args.output/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(f'{len(rows)} scenarios completed, invariants/STOP/repeat passed ({report["elapsed_s"]:.2f}s)')
    for r in rows:
        if r['history']==0 and r['direction']==1 and r['static_a'] in (.1,.2):
            print(r['case'],'move_s',r['first_motion_005deg_s'],'errors_1_3_5s',r['error_at_1_3_5s_deg'],
                'final_deg',r['final_error_deg'],'integral_A',r['speed_integral_final_a'])
    return 0


if __name__=='__main__':
    raise SystemExit(main())
