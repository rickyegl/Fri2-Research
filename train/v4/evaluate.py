"""Whole-scene matched evaluation with independent geometry and policy contrasts."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time

import mujoco as mj
import numpy as np
from sim.scene import DT, SIDES
from sim.trial import SCORE
from sim.benchmark import source, digest, rates
from train.grip.env import N
from train.grip.evaluate import load, differences
from train.grip.fit import write
from warpbench.native import compile_trace
from .world import episode

# geometry, dispatch, negative control
RUNS = {'reference':(False,False,False),'scheduled':(False,True,False),
        'shape_reference':(True,False,False),'integrated':(True,True,False),
        'open':(False,True,True),'shape_open':(True,True,True)}


def summary(rows):
    if len(rows)%2 or not rows:
        raise ValueError('incomplete scenes')
    for i,(a,b) in enumerate(zip(rows[::2],rows[1::2])):
        if (a['scene'],b['scene'],a['arm'],b['arm'])!=(i,i,'L','R') or a['world_steps']!=b['world_steps']:
            raise ValueError('invalid episode order or timing')
    steps = sum(r['world_steps'] for r in rows[::2])
    n = sum(r['success'] for r in rows)
    pairs = sum(a['success'] and b['success'] for a,b in zip(rows[::2],rows[1::2]))
    def by(key):
        return {name:rates([r for r in rows if r[key]==name]) for name in sorted({r[key] for r in rows})}
    return dict(overall=rates(rows),both=pairs,attempted_scenes=len(rows)//2,
                world_steps=steps,sim_seconds=steps*DT,placements_per_sim_minute=60*n/(DT*steps),
                complete_pair_placements_per_sim_minute=120*pairs/(DT*steps),
                serial_scenes=sum(r['strategy'] not in ('parallel','blocked') for r in rows[::2]),
                max_joint_speed_rad_s=max(r['peak_joint_rad_s'] for r in rows),
                by_object=by('name'),by_strategy=by('strategy'))


def compare(ref,new,opened):
    if not len(ref)==len(new)==len(opened):
        raise ValueError('unmatched control')
    events = []
    gains = 0
    for a,b,c in zip(ref,new,opened):
        if any(a[k]!=b[k] or b[k]!=c[k] for k in
               ('seed','scene','arm','name','size','xy','goal','kg','mu','yaw','error','yaw_error')):
            raise ValueError('changed scenario')
        if any(b[k]!=c[k] for k in ('strategy','grippers','world_steps')):
            raise ValueError('changed negative control assignment')
        bad = differences(a,b)
        if bad:
            events.append([b['scene'],b['arm'],b['name'],bad])
        gains += int(b['success'] and not a['success'])
    lost = sum('lost_placement' in e[-1] for e in events)
    open_pass = sum(r['success'] for r in opened)
    speed = summary(new)['placements_per_sim_minute']/summary(ref)['placements_per_sim_minute'] if any(
        r['success'] for r in ref) else None
    return dict(gained=gains,lost=lost,regressions=events,rate_ratio=speed,
                events=dict(Counter(x for e in events for x in e[-1])),
                open_placements=open_pass,open_lifts=sum(r['sustained_lift'] for r in opened),
                qualified=bool(gains and not events and not open_pass and speed and speed>=1),
                zero_misses=all(r['success'] for r in new))


def benchmark(out,seed,workers,worlds,table,fast):
    if seed<0 or workers<1 or worlds<1:
        raise ValueError('invalid run parameters')
    base = load(table) if table else np.zeros(N,int)
    out.mkdir(exist_ok=False,parents=True)
    report = dict(seed=seed,worlds=worlds,source=source(),mujoco=mj.__version__,dt=DT,
                  thresholds=SCORE,multiple_contacts=True,sim_sha256=digest(),fast=fast,
                  baseline_sha256=hashlib.sha256(table.read_bytes()).hexdigest() if table else None,
                  runs={},comparisons={})
    rows = {}
    with TemporaryDirectory() as tmp, ProcessPoolExecutor(workers) as pool:
        lib = compile_trace(tmp)
        for label,(detail,dispatch,opened) in RUNS.items():
            job = partial(episode,lib,seed,base=base,detailed=detail,dispatch=dispatch,
                          opened=opened,fast=fast and dispatch)
            start = time.monotonic()
            group = [r for pair in pool.map(job,range(worlds),chunksize=4) for r in pair]
            elapsed = time.monotonic()-start
            if len(group)!=2*worlds:
                raise RuntimeError('missing attempts')
            stats = summary(group)
            data = ''.join(json.dumps(r,sort_keys=True,allow_nan=False)+'\n' for r in group).encode()
            (out/(label+'.jsonl')).write_bytes(data)
            stats.update(sha256=hashlib.sha256(data).hexdigest(),wall_seconds=elapsed,
                         end_to_end_world_sps=stats['world_steps']/elapsed)
            write(out/(label+'.json'),stats)
            report['runs'][label] = {k:v for k,v in stats.items() if k!='by_object'}
            rows[label] = group
            print(label,stats['overall'],round(stats['placements_per_sim_minute'],2),flush=True)
    for a,b,c in [('reference','scheduled','open'),('shape_reference','integrated','shape_open'),
                  ('reference','integrated','shape_open')]:
        result = compare(rows[a],rows[b],rows[c])
        report['comparisons'][a+'_to_'+b] = result
        print(a,b,result['gained'],result['lost'],result['events'],flush=True)
    write(out/'report.json',report)
    return report


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed',type=int,default=995000)
    parser.add_argument('--worlds',type=int,default=500)
    parser.add_argument('--base',type=Path)
    parser.add_argument('--workers',type=int,default=2)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--standard-time',action='store_true')
    parser.add_argument('--strict',action='store_true')
    a = parser.parse_args()
    result = benchmark(a.out,a.seed,a.workers,a.worlds,a.base,not a.standard_time)
    if a.strict and not all(c['qualified'] for c in result['comparisons'].values()):
        raise SystemExit('Unqualified run. Keep the previous reference.')
