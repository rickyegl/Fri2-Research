"""Evaluate an actual wider policy, with no oracle choices on the scored scene."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from collections import Counter
import csv
import json
from pathlib import Path
from time import perf_counter

from sim.scene import DT
from sim.trial import CYCLE
from .bench import execute
from .ggx_proposals import observe
from .oracle import tool_jobs, run_jobs, TOOLS_SEED, SUITE
from .ggx_policy import TOOLS
from .selection import select
from .world import load, model, scenario


def trial(job,*,lib):
    seed,name,i,ref = job
    asset = load(name)
    m = model(asset,*scenario(asset[0],seed,i))
    item,j,xyz,obs,_ = observe(m,asset[0],seed,i)
    if seed not in (SUITE,TOOLS_SEED):
        with ThreadPoolExecutor(1) as pool:
            baseline,_ = select(lib,pool,obs[0],xyz,j)
        ref = dict(outcome='rejected',collision='',seconds=CYCLE)
        if baseline:
            pair,clock = baseline
            ref = execute(lib,m,j,item,pair[0],True,clock=clock,grip_mode='lift')
            ref['seconds'] = round(DT*(len(clock)+ref['extra_steps']),5)
            check = execute(lib,m,j,item,pair[1],clock=clock)
            if check['lift'] or check['outcome']=='success':
                raise ValueError('baseline open control failed')
    start = perf_counter()
    with ThreadPoolExecutor(1) as pool:
        plan,stats = select(lib,pool,obs[0],xyz,j,limit=12,prefer_level=True,grip_mode='lift')
    latency = perf_counter()-start
    row = dict(name=name,scene=i,before=ref['outcome'],outcome='rejected',hand='',
               collision='',lift=0,control='',seconds=CYCLE,forecasts=stats['forecasts'],
               planning_s=round(latency,5))
    if plan:
        moves,clock = plan
        r = execute(lib,m,j,item,moves[0],True,clock=clock,grip_mode='lift')
        control = execute(lib,m,j,item,moves[1],clock=clock)
        if control['lift'] or control['outcome']=='success':
            raise ValueError('open control failed')
        row.update(outcome=r['outcome'],hand=moves[0].owners[j],collision=r['collision'],
                   lift=r['lift'],control=control['outcome'],seconds=round(DT*(len(clock)+r['extra_steps']),5))
    if seed not in (SUITE,TOOLS_SEED):
        row.update(before_collision=ref['collision'],before_seconds=ref['seconds'])
    return dict(seed=seed,name=name,scene=i,baseline=ref['outcome'],traces=[row])


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--workers',type=int,default=5)
    p.add_argument('--work',type=Path,default=Path('local/wide-bench'))
    p.add_argument('--out',type=Path,default=Path('local/side-results'))
    args = p.parse_args()
    for seed,jobs in [(985311,[(985311,n,i,None) for i in range(32) for n in sorted(TOOLS)]),
                      (TOOLS_SEED,[x for x in tool_jobs() if x[0]==TOOLS_SEED])]:
        run_jobs(jobs,trial,args.work,args.workers)
        rows = []
        for _,name,i,ref in jobs:
            row, = json.loads((args.work/f'{seed}-{name}-{i}.json').read_text())['traces']
            if (row['name'],row['scene'])!=(name,i):
                raise ValueError('wrong job')
            if ref:
                row.update(before_collision=ref['collision'],before_seconds=ref['seconds'])
            rows.append(row)
        args.out.mkdir(parents=True,exist_ok=True)
        with (args.out/f'wide-{seed}.csv').open('w') as f:
            writer = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
            writer.writeheader()
            writer.writerows(rows)
        print(seed,Counter(r['before'] for r in rows),Counter(r['outcome'] for r in rows))


if __name__=='__main__':
    main()
