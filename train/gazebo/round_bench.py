"""Paired opposed approach evaluation on four additional rounded models."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from tempfile import TemporaryDirectory
from functools import partial
import json
from pathlib import Path

from .lateral_report import paired, read, key
from .oracle import RESULTS, SUITE, run_jobs
from .selection import ROUND_MODELS
from .side_policy import trial
from .side_bench import round_options
from .bench import execute
from .ggx_proposals import nominal, observe
from .world import load, model, scenario
from warpbench.native import compile_trace

FRESH = 985449
# Freeze the vessel-only alternative before evaluating the new seed.
VESSELS = frozenset({'ycb_019_pitcher_base','ycb_025_mug'})


def combine(suite,group,enabled):
    """Switch by object label only, regardless of individual outcomes."""
    changed = {key(r):r for r in group if r['name'] in enabled}
    expected = {key(r) for r in suite if r['name'] in enabled}
    if changed.keys()!=expected:
        raise ValueError('incomplete paired comparison')
    result = []
    for r in suite:
        new = changed.get(key(r),r)
        result.append(dict(name=r['name'],scene=int(r['scene']),before=r['outcome'],
                           before_collision=r['collision'],selected=new['selected'],
                           outcome=new['outcome'],collision=new['collision'],lift=new['lift']))
    return result


def replay_control(row,lib):
    """Check lift directly. A brief rise can end in lost_grip without sustained lift."""
    if row['selected']=='rejected':
        return dict(open_lift='',open_rise_m='',open_collision='')
    seed,name,i = row['seed'],row['name'],row['scene']
    asset = load(name)
    m = model(asset,*scenario(asset[0],seed,i%2))
    item,j,xyz,obs,_ = observe(m,asset[0],seed,i)
    if row['selected']=='reference':
        pair = nominal(obs,xyz,j)
    else:
        build, = [b for label,k,b in round_options(obs[0],xyz,j)
                  if f'{label}_{k}'==row['selected']]
        pair = build()
    op = execute(lib,m,j,item,pair[1])
    if op['outcome']!=row['control']:
        raise ValueError(f'control mismatch {row}')
    invalid = op['lift'] or op['outcome']=='success'
    if bool(invalid)!=(row['outcome']=='invalid_control'):
        raise ValueError(f'control classification mismatch {row}')
    return dict(open_lift=op['lift'],open_rise_m=op['rise'],open_collision=op['collision'])


def collect(work,out,jobs):
    expected = {(seed,n,i) for seed in (SUITE,FRESH) for n in ROUND_MODELS for i in range(16)}
    if len(jobs)!=len(expected) or set(jobs)!=expected:
        raise ValueError('wrong split')
    suite = read(RESULTS/'lateral/suite.csv',1264)
    ref = {key(r):r for r in suite}
    data = []
    for seed,name,i in jobs:
        batch = json.loads((work/f'{seed}-{name}-{i}.json').read_text())
        row, = batch['traces']
        if batch['seed']!=seed or (row['name'],row['scene'])!=(name,i):
            raise ValueError('wrong request')
        if row['outcome']=='success' and (row['collision'] or not row['lift'] or
                                          row['control'] in ('','success')):
            raise ValueError('invalid placement')
        if seed==SUITE:
            frozen = ref[name,i]
            before = frozen['outcome']
            if before in ('unreachable','no_fit'):
                before = 'rejected'
            if before!=row['before'] or frozen['collision']!=row['before_collision']:
                raise ValueError(f'baseline mismatch {name} {i} {before} {row}')
        data.append(dict(seed=seed,**row))
    with TemporaryDirectory() as tmp, ProcessPoolExecutor(5) as pool:
        replay = partial(replay_control,lib=compile_trace(tmp))
        for row,details in zip(data,pool.map(replay,data)):
            row.update(details)
    out.mkdir(exist_ok=True,parents=True)
    with (out/'trials.csv').open('w') as f:
        w = csv.DictWriter(f,fieldnames=list(data[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(data)
    summary = {}
    for seed in (SUITE,FRESH):
        group = [r for r in data if r['seed']==seed]
        stats = summary[seed] = paired(group)
        stats['models'] = {name:paired([r for r in group if r['name']==name])
                           for name in sorted(ROUND_MODELS)}
        stats['vessels'] = paired([r for r in group if r['name'] in VESSELS])
        if seed==SUITE:
            for field,filename,enabled in [('all_four_suite','suite.csv',ROUND_MODELS),
                                           ('vessel_suite','vessels.csv',VESSELS)]:
                updated = combine(suite,group,enabled)
                stats[field] = paired(updated)
                with (out/filename).open('w') as f:
                    w = csv.DictWriter(f,fieldnames=list(updated[0]),lineterminator='\n')
                    w.writeheader()
                    w.writerows(updated)
            with (RESULTS/'lateral/coverage.csv').open() as f:
                covered = {key(r) for r in csv.DictReader(f) if r['combined']=='1'}
            additions = {key(r) for r in group if r['outcome']=='success'}-covered
            stats['extra_coverage_all_four'] = sorted(additions)
            stats['combined_coverage'] = len(covered)+len(additions)
        print(seed,stats)
    (out/'summary.json').write_text(json.dumps(summary,indent=2,sort_keys=True)+'\n')


if __name__=='__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--workers',type=int,default=6)
    p.add_argument('--work',type=Path,default=Path('local/round-bench'))
    p.add_argument('--out',type=Path,default=Path('local/round-report'))
    a = p.parse_args()
    jobs = [(seed,name,i) for seed in (SUITE,FRESH) for i in range(16)
            for name in sorted(ROUND_MODELS)]
    run_jobs(jobs,partial(trial,include_round=True),a.work,a.workers)
    collect(a.work,a.out,jobs)
