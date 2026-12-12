"""Run fresh paired rollouts for the legacy and V4 public seeds."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

from sim.scene import build, sample, SIDES
from sim.control import plan
from train.grip.env import N
from train.v4.geometry import model, PRODUCE
from train.v4.plan import schedule
from train.v4.world import execute
from warpbench.native import compile_trace, score_path, PHASE
from .observe import observe

MODES = ('prior','1080p','720p')
BASE = np.zeros(N,dtype=int)


def rollout(lib,m,items,obs,seed,i,policy,opened):
    if obs is not None and any(o is None for o in obs):
        return None
    if policy=='legacy':
        path = plan(items if obs is None else obs,opened)
        d = mj.MjData(m)
        d.qpos[:16] = d.ctrl[:] = path[0]
        mj.mj_forward(m,d)
        return score_path(lib,seed,i,items,m,d,path)
    v4 = policy.startswith('v4')
    moves = schedule(items,seed,i,BASE,opened,v4,observations=obs)
    fast = v4 and items[1].kind!='fruit'
    return execute(lib,m,items,moves,seed,i,fast,v4)


def compress(pair,j):
    if pair is None:
        return ('no_fit',0,0,0,0,'blocked',len(PHASE))
    r = pair[j]
    return (r['outcome'],int(r['sustained_lift']),int(bool(r['collision'])),
            int(r['early_touch']),int(r['premature_release']),
            r.get('strategy','parallel'),r.get('world_steps',len(PHASE)))


def scene(key,lib):
    seed,i = key
    items = [sample(seed,i,s) for s in SIDES]
    rows = []
    cache = {}
    policies = ('legacy',) if seed==617034 else ('v3','v4','v4_revised')
    for policy in policies:
        detail = policy=='v4_revised'
        m = build(items) if policy=='legacy' else model(items,detail)
        different = detail and any(o.name in PRODUCE for o in items)
        for mode in MODES:
            obs = None
            if mode!='prior':
                key = mode,different
                if key not in cache:
                    cache[key] = observe(m,items,seed,i,mode)
                obs = cache[key]
            pair = rollout(lib,m,items,obs,seed,i,policy,False)
            control = rollout(lib,m,items,obs,seed,i,policy,True) if obs is not None else None
            for j,it in enumerate(items):
                outcome,lift,hit,touch,drop,path,ticks = compress(pair,j)
                if outcome=='unstable_simulation':
                    raise RuntimeError('unstable scene')
                row = dict(seed=seed,scene=i,arm=SIDES[j],name=it.name,policy=policy,mode=mode,
                           outcome=outcome,lift=lift,hit=hit,touch=touch,drop=drop,
                           strategy=path,ticks=ticks)
                if obs is not None and obs[j] is not None:
                    a = obs[j]
                    row.update(center_mm=round(1000*np.linalg.norm(np.subtract(a.xy,it.xy)),3),
                               width_mm=round(1000*(a.size[0]-it.size[0]),3),
                               height_mm=round(1000*(a.size[2]-it.size[2]),3))
                else:
                    row.update(center_mm='',width_mm='',height_mm='')
                row.update(open_outcome='',open_lift='')
                if control is not None:
                    co,cl,_,_,_,cp,ct = compress(control,j)
                    if (cp,ct)!=(path,ticks) or co=='unstable_simulation':
                        raise RuntimeError('invalid paired control')
                    row.update(open_outcome=co,open_lift=cl)
                rows.append(row)
    return rows


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--workers',type=int,default=7)
    p.add_argument('--scenes',type=int,default=500)
    p.add_argument('--out',type=Path,default=Path('local/mixed-depth'))
    args = p.parse_args()
    if min(args.workers,args.scenes)<1:
        p.error('expected positive counts')
    args.out.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory() as tmp, ProcessPoolExecutor(args.workers) as pool:
        job = partial(scene,lib=compile_trace(tmp))
        for seed in (617034,995000,996000):
            keys = [(seed,i) for i in range(args.scenes)]
            with (args.out/f'{seed}.csv').open('w') as f:
                for n,rows in enumerate(pool.map(job,keys),1):
                    if n==1:
                        writer = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
                        writer.writeheader()
                    writer.writerows(rows)
                    if n%50==0 or n==args.scenes:
                        f.flush()
                        print(f'{seed}   {n}/{args.scenes}',flush=True)
    from .report import report
    report(args.out)


if __name__=='__main__':
    main()
