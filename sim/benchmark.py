"""Repeatable, fixed-denominator MuJoCo benchmark, two simultaneous attempts per world."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import subprocess
import time
import mujoco
import numpy as np
from .scene import CATALOG, SIDES, DT, ASSETS
from .trial import episode, SCORE, CYCLE

DEFAULT_SEED=617034

def source():
    if 'FRI2_SOURCE' in os.environ:return os.environ['FRI2_SOURCE']
    try:
        return subprocess.check_output(['git','rev-parse','HEAD'],text=True,
                                       stderr=subprocess.DEVNULL).strip()
    except (OSError,subprocess.CalledProcessError):return 'unversioned'

def digest():
    h=hashlib.sha256()
    for p in sorted(ASSETS.glob('*.obj'))+sorted(ASSETS.parent.glob('*.py')):
        h.update(p.name.encode())
        h.update(p.read_bytes())
    return h.hexdigest()

def rates(records):
    n=len(records)
    ok=sum(r['success'] for r in records)
    return dict(attempts=n,successes=ok,success_fraction=ok/n if n else None,
                sustained_lifts=sum(r['sustained_lift'] for r in records),
                collisions=sum(bool(r['collision']) for r in records),
                early_touches=sum(r['early_touch'] for r in records),
                outcomes=dict(sorted(Counter(r['outcome'] for r in records).items())))

def summarize(rows,seed,count,disabled):
    if len(rows)!=count or not rows or count%2:raise ValueError('incomplete trial set')
    for i,r in enumerate(rows):
        if (r['scene'],r['arm'],r['seed'])!=(i//2,SIDES[i%2],seed):
            raise ValueError('unexpected, reordered or duplicated trial')
    pairs=np.asarray([int(r['success']) for r in rows]).reshape(-1,2).sum(axis=1)
    n=len(pairs)
    # Each world is one independent sampling unit for this approximate interval.
    mean=float(pairs.mean()/2)
    se=float(pairs.std(ddof=1)/2/math.sqrt(n)) if n>1 else None
    return dict(schema=1,engine='MuJoCo',mujoco=mujoco.__version__,numpy=np.__version__,
                source=source(),sim_sha256=digest(),seed=seed,mode='open_control' if disabled else 'baseline',
                seconds_per_world=CYCLE,dt=DT,thresholds=SCORE,worlds=n,overall=rates(rows),
                approximate_paired_95_interval=[max(0,mean-1.96*se),min(1,mean+1.96*se)] if se else None,
                both_success=int(sum(pairs==2)),neither_success=int(sum(pairs==0)),
                placements_per_sim_minute=float(pairs.mean()*60/CYCLE),
                clean_pair_placements_per_sim_minute=float(np.mean(pairs==2)*120/CYCLE),
                by_arm={s:rates([r for r in rows if r['arm']==s]) for s in SIDES},
                by_object={k:rates([r for r in rows if r['name']==k]) for k in sorted(CATALOG)})

def markdown(r):
    a=r['overall']
    lines=['# Dual xArm 6 · MuJoCo contact benchmark','',
           f"Seed {r['seed']} · {r['worlds']} simultaneous two-object scenes · {r['mode']} · MuJoCo {r['mujoco']}",
           '',f"Source revision `{r['source']}`",'',
           'This measures a fixed tabletop motion in simulation. The controller receives perturbed object poses and known dimensions. '
           'Objects and parallel jaws are approximations. The simulation excludes camera inference, approach from home, navigation and reset time.',
           '',f"**{a['successes']} of {a['attempts']}** verified releases ({a['success_fraction']:.1%}). "
           f"Both arms succeeded in **{r['both_success']} of {r['worlds']}** scenes.",
           '',f"One cycle lasts {CYCLE:.2f} simulated seconds. The controller delivered {r['placements_per_sim_minute']:.2f} placements per simulated minute. Counting only complete pairs over all elapsed cycles gives {r['clean_pair_placements_per_sim_minute']:.2f}.",
           '', '## Breakdown', '', '| Group | Attempts | Sustained lifts | Verified placements | Success | Collision flags |',
           '|---|---:|---:|---:|---:|---:|']
    for key,stats in [('All',a),*r['by_arm'].items(),*r['by_object'].items()]:
        if stats['attempts']:
            lines.append(f"| {key} | {stats['attempts']} | {stats['sustained_lifts']} | {stats['successes']} | {stats['success_fraction']:.1%} | {stats['collisions']} |")
    lines.extend(['','## First failed check',''])
    lines.extend(f"- {k.replace('_',' ')} — {v}" for k,v in a['outcomes'].items() if k!='success')
    return '\n'.join(lines)+'\n'

def benchmark(out,count=1000,seed=DEFAULT_SEED,workers=1,disabled=False):
    if count<2 or count%2 or seed<0 or workers<1:raise ValueError('use positive even attempts, nonnegative seed and positive workers')
    out=Path(out)
    out.mkdir(exist_ok=True,parents=True)
    if any((out/f).exists() for f in ['trials.jsonl','summary.json','trials.partial']):
        raise FileExistsError('choose a fresh output directory')
    run_one=partial(episode,seed,disable=disabled)
    start=time.perf_counter()
    rows=[]
    tmp=out/'trials.partial'
    with tmp.open('x') as f, ProcessPoolExecutor(max_workers=workers) as pool:
        for i,pair in enumerate(pool.map(run_one,range(count//2))):
            for row in pair:
                f.write(json.dumps(row,sort_keys=True,allow_nan=False)+'\n')
                rows.append(row)
            if i%20==0 or len(rows)==count:
                f.flush()
                print(f"{len(rows)}/{count} attempts, {sum(r['success'] for r in rows)} verified",flush=True)
    report=summarize(rows,seed,count,disabled)
    report.update(wall_seconds=round(time.perf_counter()-start,3),workers=workers,
                  cpu_arch=platform.machine(),python=platform.python_version(),
                  trials_sha256=hashlib.sha256(tmp.read_bytes()).hexdigest())
    tmp.rename(out/'trials.jsonl')
    (out/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    (out/'README.md').write_text(markdown(report))
    return report

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--attempts',type=int,default=1000)
    p.add_argument('--workers',type=int,default=min(4,os.cpu_count() or 1))
    p.add_argument('--seed',type=int,default=DEFAULT_SEED)
    p.add_argument('--out',default='local/physics')
    p.add_argument('--open-control',action='store_true',help='leave fingers open throughout')
    a=p.parse_args()
    print(benchmark(a.out,a.attempts,a.seed,a.workers,a.open_control)['overall'])
if __name__=='__main__':main()
