"""Paired native transfers and no-squeeze controls for the physical selector."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

import mujoco as mj
import numpy as np

from sim.scene import SIDES, DT
from train.v4.timing import CLOCK
from warpbench.native import PHASE, compile_trace
from .bench import execute
from .ggx import choose
from .ggx_policy import TOOLS
from .ggx_proposals import fingerprint, observe, nominal
from .selection import select
from .world import load, model, scenario


def trial(lib, executor, asset, seed, i, cache, analytical=False, prefer_level=False):
    meta = asset[0]
    name = meta['name']
    m = model(asset,*scenario(meta,seed,i))
    item,j,xyz,obs,arm = observe(m,meta,seed,i)
    if obs is None:
        raise ValueError('missing stereo fit')
    with np.load(cache/f'{name}-{i}.npz') as sample:
        if str(sample['key'])!=fingerprint(xyz,SIDES[j]):
            raise ValueError('stale proposals')
        poses,scores = sample['poses'], sample['scores']
        latency = float(sample['seconds'])
    # Decide the policy before running either arm of the paired evaluation.
    start = perf_counter()
    motion,info = select(lib,executor,obs[0],xyz,j,
                         None if analytical else poses,None if analytical else scores,prefer_level=prefer_level)
    elapsed = perf_counter()-start
    reference = nominal(obs,xyz,j)
    if arm in SIDES:
        previous,_ = choose(obs[0],xyz,j,arm,poses,scores)
        reference = previous or reference
    moves,clock = motion if motion else ([],PHASE)
    rows = []
    for k,mode in enumerate(('grip','open')):
        empty = dict(outcome='unreachable',lift=0,collision='')
        old = execute(lib,m,j,item,reference[k]) if reference else empty
        actual = (execute(lib,m,j,item,moves[k],feedback=k==0,clock=clock)
                  if moves else dict(empty,outcome='rejected'))
        seconds = DT*(len(clock)+actual.get('extra_steps',0))
        rows.append(dict(name=name,scene=i,mode=mode,side=SIDES[j],
                         hand=moves[k].owners[j] if moves else '',
                         source=moves[k].strategy if moves else 'rejected',
                         fast=int(clock is CLOCK),seconds=seconds,
                         ref_outcome=old['outcome'],ref_lift=old['lift'],
                         ref_collision=old['collision'],outcome=actual['outcome'],
                         collision=actual['collision'],lift=actual['lift'],
                         load=actual.get('effort_state',''),error=actual.get('error',''),
                         contact=actual.get('contact',''),planning_s=elapsed,
                         inference_s=0. if analytical else latency,
                         ref_inference_s=latency if arm in SIDES else 0.,**info))
    return rows


def summary(rows):
    grip = [r for r in rows if r['mode']=='grip']
    controls = [r for r in rows if r['mode']=='open']
    before = [r['ref_outcome']=='success' for r in grip]
    after = [r['outcome']=='success' for r in grip]
    return dict(requests=len(grip),reference=sum(before),placed=sum(after),
                gained=sum(b and not a for a,b in zip(before,after)),
                lost=sum(a and not b for a,b in zip(before,after)),
                outcomes=dict(Counter(r['outcome'] for r in grip)),
                ref_outcomes=dict(Counter(r['ref_outcome'] for r in grip)),
                sources=dict(Counter(r['source'] for r in grip)),
                hands=dict(Counter(r['hand'] for r in grip)),
                fast=sum(r['fast'] for r in grip),
                forecasts=sum(r['forecasts'] for r in grip),
                controlled=sum(r['source']!='rejected' for r in controls),
                open_lifts=sum(r['lift'] for r in controls),
                open_placements=sum(r['outcome']=='success' for r in controls),
                reference_open_lifts=sum(r['ref_lift'] for r in controls),
                reference_open_placements=sum(r['ref_outcome']=='success' for r in controls),
                motion_s=round(sum(r['seconds'] for r in grip),6),
                planning_s=sum(r['planning_s'] for r in grip),
                inference_s=sum(r['inference_s'] for r in grip),
                reference_inference_s=sum(r['ref_inference_s'] for r in grip))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--seed',type=int,default=984211)
    p.add_argument('--cases',type=int,default=16)
    p.add_argument('--workers',type=int,default=6)
    p.add_argument('--prefer-level',action='store_true')
    p.add_argument('--analytical',action='store_true')
    p.add_argument('--cache',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    a = p.parse_args()
    if min(a.cases,a.workers)<1:
        p.error('cases and workers must be positive')
    a.out.mkdir(parents=True,exist_ok=True)
    rows = []
    with TemporaryDirectory() as tmp, ThreadPoolExecutor(a.workers) as executor:
        lib = compile_trace(tmp)
        with (a.out/'trials.csv').open('w') as stream:
            for name in sorted(TOOLS):
                asset = load(name)
                for i in range(a.cases):
                    pair = trial(lib,executor,asset,a.seed,i,a.cache,a.analytical,a.prefer_level)
                    if not rows:
                        writer = csv.DictWriter(stream,fieldnames=list(pair[0]),lineterminator='\n')
                        writer.writeheader()
                    writer.writerows(pair)
                    stream.flush()
                    rows.extend(pair)
                    r = pair[0]
                    print(name,i,r['source'],r['hand'],r['outcome'],r['wins'],
                          r['forecasts'],round(r['planning_s'],3),flush=True)
    result = dict(seed=a.seed,cases=a.cases,engine=mj.__version__,workers=a.workers,
                  analytical=a.analytical,prefer_level=a.prefer_level,overall=summary(rows),
                  assets={n:summary([r for r in rows if r['name']==n]) for n in sorted(TOOLS)})
    (a.out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print(result['overall'])
    if any(v for k,v in result['overall'].items() if 'open_' in k):
        raise RuntimeError('no-squeeze control failed')


if __name__=='__main__':
    main()
