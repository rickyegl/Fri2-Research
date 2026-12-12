"""Fixed-count, paired rim trials on the existing table with the other item left in place."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import partial
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time

import mujoco as mj
from sim.benchmark import rates, source, digest
from sim.scene import SIDES, sample
from sim.trial import CYCLE, SCORE
from warpbench.native import compile_trace
from .plate import trial


def cases(seed, count):
    if count < 2 or count%2:
        raise ValueError('use a positive even plate count')
    # Each block supplies exactly one plate per side, including two-plate scenes.
    for s in SIDES:
        for block in range(count//2):
            ix = next(i for i in range(30*block,30*block+30) if sample(seed,i,s).name=='plate')
            yield ix,s


def one(lib,seed,case):
    i,s = case
    solo = trial(lib,seed,i,s,solo=True)
    return solo,trial(lib,seed,i,s),trial(lib,seed,i,s,True)


def run(folder,seed,count,workers):
    folder.mkdir(parents=True,exist_ok=False)
    tests = list(cases(seed,count))
    start = time.monotonic()
    with TemporaryDirectory() as tmp, ProcessPoolExecutor(workers) as pool:
        lib = compile_trace(tmp)
        rows = list(pool.map(partial(one,lib,seed),tests,chunksize=4))
    summary = dict(source=source(),sim_sha256=digest(),mujoco=mj.__version__,seed=seed,
                   multiple_contacts=True,thresholds=SCORE,seconds_per_cycle=CYCLE,
                   seconds_elapsed=time.monotonic()-start,workers=workers)
    for label,group in zip(('solo','dual','open'),zip(*rows)):
        if len(group)!=count or any((r['scene'],r['arm'])!=t for r,t in zip(group,tests)):
            raise RuntimeError('mismatched plate trials')
        data = ''.join(json.dumps(r,sort_keys=True,allow_nan=False)+'\n' for r in group).encode()
        (folder/(label+'.jsonl')).write_bytes(data)
        result = rates(group)
        result.update(sha256=hashlib.sha256(data).hexdigest(),
                      successes_by_source={s:sum(r['arm']==s and r['success'] for r in group) for s in SIDES},
                      placements_per_sim_minute=60*result['success_fraction']/CYCLE)
        if label!='solo':
            result['min_four_pad_fraction'] = min(r['four_pad_fraction'] for r in group)
        summary[label] = result
        print(label,result,flush=True)
    summary['gained'] = sum(not a['success'] and b['success'] for a,b,_ in rows)
    summary['lost'] = sum(a['success'] and not b['success'] for a,b,_ in rows)
    summary['new_collisions'] = sum(bool(b['collision']) and not a['collision'] for a,b,_ in rows)
    summary['lost_lifts'] = sum(a['sustained_lift'] and not b['sustained_lift'] for a,b,_ in rows)
    summary['new_early_touches'] = sum(b['early_touch'] and not a['early_touch'] for a,b,_ in rows)
    summary['new_drops'] = sum(b.get('premature_release',False) and not a['premature_release'] for a,b,_ in rows)
    summary['qualified'] = (summary['gained']>0 and not any(summary[k] for k in
        ('lost','new_collisions','lost_lifts','new_early_touches','new_drops')) and
        not summary['open']['successes'] and not summary['open']['sustained_lifts'])
    (folder/'summary.json').write_text(json.dumps(summary,allow_nan=False,indent=2)+'\n')
    return summary


if __name__=='__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--count',type=int,default=1000)
    p.add_argument('--seed',type=int,default=981001)
    p.add_argument('--workers',type=int,default=2)
    p.add_argument('--strict',action='store_true')
    a = p.parse_args()
    result = run(a.out,a.seed,a.count,a.workers)
    if a.strict and not result['qualified']:
        raise SystemExit('plate gate failed')
