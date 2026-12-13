"""Paired depth benchmark on V4 revised geometry with fresh open controls."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from functools import partial
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from sim.scene import SIDES, sample
from train.depth.bench import BASE, compress
from train.depth.observe import clouds
from train.v4.geometry import model
from train.v4.plan import schedule
from train.v4.world import execute
from warpbench.native import compile_trace
from .fit import observations

SEEDS = (995000,996000,997000,998000,999000)
SETTLE_SEEDS = (*SEEDS,1000000)
MODES = ('1080p','720p')


def run(lib,m,items,obs,seed,i,guard,opened,*,settle=False):
    if any(it is None for it in obs):
        return None
    moves = schedule(items,seed,i,BASE,opened,observations=obs,guard=guard)
    rolling = (settle and guard and len(moves)>1 and
               any(who and it.kind=='fruit' for who,it in zip(moves[0].owners,obs)))
    return execute(lib,m,items,moves,seed,i,items[1].kind!='fruit',
                   overlap=guard,full_final_rest=rolling)


def evaluate(key,lib,reader=clouds,settle=False):
    seed,i = key
    items = [sample(seed,i,s) for s in SIDES]
    m = model(items,True)
    data = []
    for mode in MODES:
        old,new = observations(items,reader(m,seed,i,mode))
        for policy,obs in (('previous',old),('fitted',new)):
            normal,control = [run(lib,m,items,obs,seed,i,policy=='fitted',opened,settle=settle)
                              for opened in (False,True)]
            for j,item in enumerate(items):
                values = compress(normal,j)
                test = compress(control,j)
                if values[-2:]!=test[-2:] or 'unstable_simulation' in (values[0],test[0]):
                    raise RuntimeError('unmatched control or unstable simulation')
                outcome,lift,hit,touch,drop,strategy,ticks = values
                # Only after both rollouts may the evaluator use the true pose.
                a = obs[j]
                angle = center = width = ''
                if a is not None:
                    center = round(1000*np.linalg.norm(np.subtract(a.xy,item.xy)),3)
                    width = round(a.size[0]*1000,3)
                    if item.kind=='fruit':
                        angle = round(abs(np.rad2deg((a.yaw-item.yaw+np.pi/2)%np.pi-np.pi/2)),3)
                data.append(dict(seed=seed,scene=i,arm=SIDES[j],name=item.name,mode=mode,
                                 policy=policy,outcome=outcome,lift=lift,hit=hit,touch=touch,
                                 drop=drop,strategy=strategy,ticks=ticks,open_outcome=test[0],
                                 open_lift=test[1],yaw_deg=angle,center_mm=center,span_mm=width))
    return data


def benchmark(folder,workers,scenes,reader=clouds,*,settle=False):
    folder.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory() as tmp,ProcessPoolExecutor(workers) as pool:
        job = partial(evaluate,lib=compile_trace(tmp),reader=reader,settle=settle)
        for seed in (SETTLE_SEEDS if settle else SEEDS):
            keys = [(seed,i) for i in range(scenes)]
            with (folder/f'{seed}.csv').open('w') as f:
                for n,rows in enumerate(pool.map(job,keys),1):
                    if n==1:
                        writer = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
                        writer.writeheader()
                    writer.writerows(rows)
                    if n%50==0 or n==scenes:
                        f.flush()
                        print(seed,n,flush=True)
    from .report import report
    return report(folder,scenes,settle=settle)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--workers',type=int,default=7)
    p.add_argument('--scenes',type=int,default=500)
    p.add_argument('--out',type=Path,default=Path('local/angle'))
    p.add_argument('--settle',action='store_true',
                   help='restore the standard final rest after a serial fruit transfer')
    args = p.parse_args()
    if min(args.workers,args.scenes)<1:
        p.error('expected positive counts')
    if not benchmark(args.out,args.workers,args.scenes,settle=args.settle):
        raise SystemExit('validation failed, see report')


if __name__=='__main__':
    main()
