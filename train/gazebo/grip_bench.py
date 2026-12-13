"""Paired grip regulation ablation on the selector's frozen motion choices."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

from sim.scene import DT, SIDES
from sim.trial import CYCLE
from warpbench.native import compile_trace
from .bench import execute
from .effort import TARGET_N
from .ggx_policy import TOOLS
from .ggx_proposals import fingerprint, observe
from .selection import select
from .world import load, model, scenario

MODES = ('pickup','fixed','lower','lift','open')


def paired(lib, m, item, j, i, plan):
    """Each execution starts from fresh data. Only the grip law changes."""
    rows = []
    for mode in MODES:
        result = dict(outcome='rejected',lift=0,collision='')
        hand = source = ''
        seconds = CYCLE
        if plan is not None:
            moves,clock = plan
            move = moves[int(mode=='open')]
            hand,source = move.owners[j],move.strategy
            result = execute(lib,m,j,item,move,feedback=mode!='open',clock=clock,
                             grip_mode=None if mode in ('pickup','open') else mode)
            seconds = round(DT*(len(clock)+result.get('extra_steps',0)),6)
        rows.append(dict(name=item.name,scene=i,mode=mode,hand=hand,source=source,
                         outcome=result['outcome'],lift=result['lift'],collision=result['collision'],
                         seconds=seconds,error_m=result.get('error',''),
                         samples=result.get('regulation_samples',0),
                         low_samples=result.get('low_samples',0),
                         peak_mm=result.get('peak_correction_mm',0)))
    return rows


def summarize(rows,cases,reference=None):
    by_key = {(r['name'],int(r['scene']),r['mode']):r for r in rows}
    expected = {(name,i,mode) for name in TOOLS for i in range(cases) for mode in MODES}
    if len(rows)!=len(expected) or set(by_key)!=expected:
        raise ValueError('duplicate or missing pairs')
    if reference is not None:
        with (reference/'trials.csv').open() as f:
            previous = list(csv.DictReader(f))
        if len(previous)!=4*cases:
            raise ValueError('wrong reference size')
        seen = set()
        for ref in previous:
            key = ref['name'],int(ref['scene']),'pickup' if ref['mode']=='grip' else ref['mode']
            r = by_key[key]
            if key in seen or key[-1] not in ('pickup','open') or any(
                    str(r[k])!=ref[k] for k in ('outcome','lift','collision','hand')):
                raise ValueError(f'published reference mismatch {key}')
            seen.add(key)
    summary = {}
    for mode in MODES:
        group = [r for r in rows if r['mode']==mode]
        counts = Counter(r['outcome'] for r in group)
        seconds = sum(float(r['seconds']) for r in group)
        before = [by_key[r['name'],int(r['scene']),'pickup'] for r in group]
        if any(x['source']!=y['source'] or x['hand']!=y['hand'] or
               (mode!='open' and float(x['seconds'])!=float(y['seconds']))
               for x,y in zip(before,group)):
            raise ValueError('grasp or cycle mismatch')
        lifts = sum(int(r['lift']) for r in group)
        if mode=='open':
            if lifts or counts['success']:
                raise ValueError('no-squeeze control failed')
            summary[mode] = dict(executed=len(group)-counts['rejected'],lifts=lifts,
                                 placed=counts['success'])
            continue
        summary[mode] = dict(placed=counts['success'],lifts=lifts,outcomes=dict(counts),
            gained=sum(x['outcome']!='success' and y['outcome']=='success' for x,y in zip(before,group)),
            lost=sum(x['outcome']=='success' and y['outcome']!='success' for x,y in zip(before,group)),
            by_tool={n:sum(r['name']==n and r['outcome']=='success' for r in group) for n in sorted(TOOLS)},
            motion_s=round(seconds,6),per_sim_min=round(60*counts['success']/seconds,4))
    return summary


def save(path,rows,seed,cases,mixed,reference=None):
    stats = summarize(rows,cases,reference)
    path.mkdir(parents=True,exist_ok=True)
    with (path/'trials.csv').open('w') as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    report = dict(seed=seed,cases_per_tool=cases,mixed=mixed,engine=mj.__version__,
                  target_n=TARGET_N,results=stats)
    (path/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(stats,flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--seed',type=int,default=985073)
    p.add_argument('--cases',type=int,default=64)
    p.add_argument('--workers',type=int,default=5)
    p.add_argument('--cache',type=Path,help='add cached GraspGen-X candidates')
    p.add_argument('--reference',type=Path,help='published selector directory to audit')
    p.add_argument('--out',type=Path,required=True)
    a = p.parse_args()
    if min(a.cases,a.workers)<1:
        p.error('expected positive workers and cases')
    if a.reference:
        metadata = json.loads((a.reference/'summary.json').read_text())
        if (metadata['seed']!=a.seed or metadata['cases']!=a.cases or
                metadata['analytical']!=(a.cache is None) or metadata['prefer_level']):
            p.error('wrong selector or split')
    rows = []
    with TemporaryDirectory() as tmp, ThreadPoolExecutor(a.workers) as pool:
        lib = compile_trace(tmp)
        for name in sorted(TOOLS):
            asset = load(name)
            for i in range(a.cases):
                m = model(asset,*scenario(asset[0],a.seed,i))
                item,j,xyz,obs,_ = observe(m,asset[0],a.seed,i)
                proposals = ()
                if a.cache:
                    with np.load(a.cache/f'{name}-{i}.npz') as data:
                        if str(data['key'])!=fingerprint(xyz,SIDES[j]):
                            raise ValueError('stale proposals')
                        proposals = data['poses'],data['scores']
                plan,_ = select(lib,pool,obs[0],xyz,j,*proposals)
                rows.extend(paired(lib,m,item,j,i,plan))
                print(name,i,flush=True)
    save(a.out,rows,a.seed,a.cases,a.cache is not None,a.reference)


if __name__=='__main__':
    main()
