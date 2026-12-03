"""Build/run deterministic offline FOC model banks. No hardware imports or I/O.

R/L/acceleration/drag/load/EMF are explicit stress hypotheses, not identified
motor parameters. Every failed model is retained, including the measured PID
baseline's failures. The matrix evaluates bounded completion separately from
tracking; finite simulation does not establish asymptotic stability.
"""
import argparse
from collections import defaultdict
import hashlib
import itertools
import json
import os
from pathlib import Path
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
FIELDS = ('mode current speed position r l accel drag load cog ke encoder_ms '
          'pwm_delay noise_scale noise_ticks initial_angle seed').split()
LOOP_FIELDS = ('b0', 'wc', 'wo', 'kp', 'ki', 'kswitch', 'phi')
CURRENT = dict(b0=20000., wc=300., wo=900., kp=.6, ki=25., kswitch=.02, phi=.3)
CURRENT_SMC = dict(CURRENT, kp=.5)
SPEED = dict(b0=300., wc=20., wo=60., kp=.4, ki=2., kswitch=.05, phi=.5)
POSITION = dict(b0=1., wc=5., wo=15., kp=10., ki=0., kswitch=.03, phi=.1)
BASE = dict(r=.12, l=.0002, accel=600., drag=10., load=.08, cog=.15,
            ke=.008, encoder_ms=1., pwm_delay=0, noise_scale=1., noise_ticks=1,
            initial_angle=.4, seed=917431)
MODELS = [('nominal_hypothesis', {}), ('low_r',dict(r=.05)), ('high_r',dict(r=.3)),
          ('l_20uh',dict(l=.00002)), ('l_50uh',dict(l=.00005)),
          ('l_1mh',dict(l=.001)), ('delay_1',dict(pwm_delay=1)),
          ('delay_2',dict(pwm_delay=2)), ('encoder_2ms',dict(encoder_ms=2)),
          ('encoder_10ms_stress',dict(encoder_ms=10)),
          ('accel_100',dict(accel=100)), ('accel_2000',dict(accel=2000)),
          ('load_030',dict(load=.3)), ('cog_035',dict(cog=.35)),
          ('noise_double',dict(noise_scale=2)), ('noise_hold_4',dict(noise_ticks=4)),
          ('angle_13',dict(initial_angle=1.3)),
          ('fast_delay_2',dict(l=.00002,accel=2000,pwm_delay=2,encoder_ms=2)),
          ('slow_drag',dict(l=.001,accel=100,drag=20,load=.2)),
          ('large_position_reversal',dict(reverse_position_offset=-.35)),
          ('legacy_electromechanical_parameters',dict(r=1,l=.01,accel=10,drag=.5,load=.0,cog=0,ke=0,noise_scale=0))]


def case(name, model, *, algorithms=(0, 0, 0), mode=3, duration=3.,
         current=None, speed=None, position=None, group='matrix', candidate='selected'):
    return dict(name=name, group=group, candidate=candidate, model=dict(BASE, **model),
                algorithms=algorithms, mode=mode, duration=duration,
                gains=dict(current=current or (CURRENT_SMC if algorithms[0]==2 else CURRENT),
                           speed=speed or SPEED, position=position or POSITION))


def line(c):
    values = dict(c['model'], mode=c['mode'], **dict(zip(('current','speed','position'), c['algorithms'])))
    fields = [c['name']] + [str(values[k]) for k in FIELDS]
    for loop in ('current','speed','position'):
        fields.extend(str(c['gains'][loop][k]) for k in LOOP_FIELDS)
    fields.append(str(c['duration']))
    fields.append(str(c['model'].get('reverse_position_offset',0)))
    assert len(fields) == 41
    return ' '.join(fields)


def build(binary):
    sources = [ROOT/'src'/p for p in ('foc.c','foc_ctrl.c','foc_observer.c','foc_sensorless.c')]
    sources += [ROOT/'tests/test_control_plant.c']
    env=dict(os.environ,TMP=str(binary.parent.resolve()),TEMP=str(binary.parent.resolve()))
    subprocess.run(['gcc','-pipe','-std=c99','-O2','-Wall','-Wextra','-Werror','-pedantic',
                    '-I',str(ROOT/'include'),*(str(p) for p in sources),'-lm','-o',str(binary)],check=True,env=env)
    provenance=sources+[ROOT/'include/foc.h',ROOT/'include/foc_ctrl.h',Path(__file__).resolve()]
    return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in provenance}


def run_batch(binary, cases, output, phase):
    path=output/(phase+'_inputs.txt')
    path.write_text('\n'.join(line(c) for c in cases)+'\n',encoding='ascii')
    started=time.perf_counter()
    with path.open('r',encoding='ascii') as inp, (output/(phase+'.jsonl')).open('w',encoding='ascii') as out:
        result=subprocess.run([str(binary)],stdin=inp,stdout=out,stderr=subprocess.PIPE,text=True,timeout=300)
    if result.returncode:
        raise RuntimeError(result.stderr or 'model runner failed')
    records=[json.loads(s) for s in (output/(phase+'.jsonl')).read_text().splitlines()]
    assert len(records)==len(cases)
    by_name={c['name']:c for c in cases}
    for r in records:
        r['input']=by_name[r['case']]
        # Compare both directions together; strict residual criteria can fail
        # a bounded SMC controller, which is intentional and visible.
        r['tracking_pass']=bool(r['bounded'] and r['tail_rmse'] < {0:.08,2:.6,3:.03}[r['mode']]
                                and r['tail_abs_bias'] < {0:.04,2:.15,3:.01}[r['mode']])
    print(f'{phase}: {len(records)} cases; bounded {sum(r["bounded"] for r in records)}, '
          f'tracking {sum(r["tracking_pass"] for r in records)}; {time.perf_counter()-started:.2f}s',flush=True)
    return records


def tune_cases(quick):
    models=[MODELS[i] for i in ([0] if quick else [0,8,10,11])]
    choices={}
    for b,w in itertools.product((100.,300.,600.),(10.,20.,40.)):
        choices[f'speed_ladrc_b{b:g}_w{w:g}']=('speed',1,dict(SPEED,b0=b,wc=w,wo=3*w))
    for ks,phi in ((.02,.5),(.05,.5),(.1,.5),(.05,1.)):
        choices[f'speed_smc_k{ks}_phi{phi}']=('speed',2,dict(SPEED,kswitch=ks,phi=phi))
    for w in (2.,5.,8.):
        choices[f'position_ladrc_w{w:g}']=('position',1,dict(POSITION,wc=w,wo=3*w))
    for ks,phi in ((.01,.1),(.03,.1),(.05,.1),(.03,.2)):
        choices[f'position_smc_k{ks}_phi{phi}']=('position',2,dict(POSITION,kswitch=ks,phi=phi))
    cases=[]
    for name,(loop,algorithm,gains) in choices.items():
        for model,values in models:
            kwargs={loop:gains}
            cases.append(case(name+'__'+model,values,
                algorithms=(0,algorithm,0) if loop=='speed' else (0,0,algorithm),
                mode=2 if loop=='speed' else 3,group='outer_candidates',candidate=name,**kwargs))
    return cases,choices


def choose(records, choices):
    buckets=defaultdict(list)
    for r in records:buckets[r['input']['candidate']].append(r)
    rankings=defaultdict(list)
    for name,rs in buckets.items():
        loop,algo,gains=choices[name]
        score=(sum(not r['bounded'] for r in rs),sum(not r['tracking_pass'] for r in rs),
               sum(r['tail_rmse'] for r in rs)/len(rs))
        rankings[f'{loop}_{algo}'].append(dict(name=name,score=score,gains=gains))
    selected={}
    for key,rank in rankings.items():
        rank.sort(key=lambda item:(item['score'],item['name']));selected[key]=rank[0]['gains']
    return selected,rankings


def joint_cases(choices, quick, selected, loop):
    """Jointly evaluate ADRC against actual selected inner algorithms.

    SMC stays on the measured PID-inner comparison: static offset is reported,
    not forced to disappear through progressively larger switching gains.
    """
    models=[MODELS[i] for i in ([0] if quick else [0,8,10,11])]
    cases=[]
    for name,(candidate_loop,algorithm,gains) in choices.items():
        if candidate_loop!=loop:continue
        for ca in (range(3) if algorithm==1 else (0,)):
            for sa in ((0,1) if loop=='position' and algorithm==1 else (0,)):
                for model,values in models:
                    kwargs={loop:gains}
                    if loop=='position' and sa==1:kwargs['speed']=selected['speed_1']
                    cases.append(case(name+'__'+model+f'__c{ca}s{sa}',values,
                        algorithms=(ca,algorithm,0) if loop=='speed' else (ca,sa,algorithm),
                        mode=2 if loop=='speed' else 3,group='joint_outer_candidates',
                        candidate=name,**kwargs))
    return cases


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'.build/control_plant_final_v3_20261123')
    parser.add_argument('--quick',action='store_true',help='One-model candidate selection; two-model 27-combination smoke run')
    parser.add_argument('--current-ladrc',type=float,nargs=3,metavar=('B0','WC','WO'))
    parser.add_argument('--current-smc',type=float,nargs=2,metavar=('KSWITCH','PHI'))
    args=parser.parse_args()
    if args.current_ladrc:CURRENT.update(zip(('b0','wc','wo'),args.current_ladrc))
    if args.current_smc:CURRENT_SMC.update(zip(('kswitch','phi'),args.current_smc))
    args.output.mkdir(parents=True,exist_ok=True)
    binary=args.output/'test_control_plant.exe'
    hashes=build(binary)
    _,choices=tune_cases(args.quick)
    tuning=run_batch(binary,joint_cases(choices,args.quick,{},'speed'),args.output,'speed_candidates')
    selected,rankings=choose(tuning,choices)
    position_tuning=run_batch(binary,joint_cases(choices,args.quick,selected,'position'),args.output,'position_candidates')
    position_selected,position_rankings=choose(position_tuning,choices)
    selected.update(position_selected);rankings.update(position_rankings);tuning+=position_tuning
    cases=[]
    models=MODELS[:2] if args.quick else MODELS
    for model,values in models:
        for mode in (2,3):
            for ca,sa,pa in itertools.product(range(3),repeat=3):
                if mode==2 and pa!=0:continue # inactive position algorithm is unchanged
                cases.append(case(f'{model}__m{mode}_{ca}{sa}{pa}',values,
                    algorithms=(ca,sa,pa),mode=mode,
                    speed=selected.get(f'speed_{sa}',SPEED),position=selected.get(f'position_{pa}',POSITION)))
    matrix=run_batch(binary,cases,args.output,'matrix')
    # Separate current-mode uncertainty grid keeps the PID-failure domain clear.
    current_cases=[]
    for r,l,delay,ca in itertools.product((.05,.12,.3),(.00002,.00005,.0002,.001),range(3),range(3)):
        current_cases.append(case(f'i_r{r}_l{l}_d{delay}_a{ca}',dict(r=r,l=l,pwm_delay=delay),
                                  algorithms=(ca,0,0),mode=0,duration=1.,group='electrical_grid'))
    # Explicitly retain the old temptation to share measured PID Kp=0.6 with
    # SMC. These are separate pressure cases, not part of the selected profile.
    for r,l,delay in itertools.product((.05,.12,.3),(.00002,.00005,.0002,.001),range(3)):
        current_cases.append(case(f'smc06_r{r}_l{l}_d{delay}',dict(r=r,l=l,pwm_delay=delay),
                                  algorithms=(2,0,0),current=dict(CURRENT_SMC,kp=.6),
                                  mode=0,duration=1.,group='smc_shared_kp_stress'))
    electrical=run_batch(binary,current_cases,args.output,'electrical_grid')
    # Repeating the same seed/input must produce identical numeric output.
    repeat=subprocess.run([str(binary)],input=line(cases[0])+'\n',text=True,capture_output=True,check=True)
    repeated=json.loads(repeat.stdout)
    assert all(matrix[0][key]==value for key,value in repeated.items()), 'Non-deterministic model output'
    baseline=[r for r in matrix if (r['current'],r['speed'],r['position'])==(0,0,0)]
    report=dict(kind='hypothesis_bank_not_identified_motor',schema=2,determinism_check=True,
        selection_method='LADRC speed jointly across three selected current algorithms; LADRC position across all three current algorithms and PID/selected LADRC speed; SMC evaluated with measured PID inner loops',
        measured_constraints=dict(current_period_s=.00005,bus_v=12,
            current_amp_per_count=.08058606833219528,phase_noise_sigma_a=[.1363,.1512],
            phase_noise_correlation=.8252111344,current_filter_alpha=.2,speed_filter_alpha=.2),
        screen_criteria=dict(bounded='complete finite run; no core fault; physical phase current<=10A and speed<=30rad/s; STOP verified, not a proof of asymptotic stability',
            tracking='worst directional tail RMSE and absolute bias below mode thresholds',
            rmse_thresholds=dict(current_a=.08,speed_rad_s=.6,position_rad=.03),
            bias_thresholds=dict(current_a=.04,speed_rad_s=.15,position_rad=.01)),
        assumptions=dict(current_grid_locked_rotor=True,r_l_not_identified=True,mechanical_gain_not_identified=True,
            pwm_delay_convention='integer extra periods plus a half-period split',
            noise_distribution='fixed-seed approximate Gaussian; B/C shared component',
            noise_spectrum_not_measured=True,friction_model='smooth Coulomb + angle harmonic + 0.05A equivalent step',
            encoder_angle_noise_rad=.00065,encoder_resolution=16384,pwm_resolution=4200),
        source_sha256=hashes,current_gains=CURRENT,current_smc_gains=CURRENT_SMC,selected_outer=selected,
        candidate_rankings=rankings,models=[dict(name=n,**dict(BASE,**m)) for n,m in models],
        counts=dict(matrix=len(matrix),electrical=len(electrical),candidate=len(tuning),
                    matrix_bounded=sum(r['bounded'] for r in matrix),matrix_tracking=sum(r['tracking_pass'] for r in matrix)),
        pid_baseline=[dict(case=r['case'],bounded=r['bounded'],tracking_pass=r['tracking_pass'],
                          reason=r['reason'],tail_rmse=r['tail_rmse']) for r in baseline],
        matrix=matrix,electrical=electrical,outer_candidates=tuning)
    (args.output/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(dict(selected_outer=selected,counts=report['counts'],pid_baseline=report['pid_baseline']),indent=2))
    if any(not r['stop_ok'] for r in matrix+electrical+tuning):return 1
    # Model instability is recorded evidence, not a tool invocation failure.
    return 0


if __name__=='__main__':
    raise SystemExit(main())
