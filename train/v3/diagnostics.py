"""Controls for passive wobble and uncertain rolling resistance, separate from scoring runs."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np
from sim.benchmark import source, rates
from sim.scene import sample, SIDES
from sim.trial import SCORE, initial
from train.grip.env import N
from train.grip.fit import write
from warpbench.native import compile_trace
from .planner import run, ROLLING, MODES


def idle(seed,case):
    i,s = case
    j = SIDES.index(s)
    items = [sample(seed,i,arm) for arm in SIDES]
    result = []
    for multiple in (False,True):
        m,d,path = initial(items)
        if multiple:
            m.opt.enableflags |= mj.mjtEnableBit.mjENBL_MULTICCD
        d.ctrl[:] = path[0]
        # Hold the initial hover throughout, then inspect the last 250 ms.
        n = round(SCORE['rest_s']/m.opt.timestep)
        mj.mj_step(m,d,nstep=len(path)-n)
        body = m.body(s+'item').id
        adr = m.joint(s+'free').dofadr[0]
        peak = 0.
        supported = True
        for _ in range(n):
            mj.mj_step(m,d)
            peak = max(peak,float(np.linalg.norm(d.qvel[adr+3:adr+6])))
            contacts = [g for c in d.contact.geom if body in m.geom_bodyid[c]
                        for g in c if m.geom_bodyid[g]!=body]
            supported &= bool(contacts) and all(g==m.geom('table').id for g in contacts)
        if d.warning.number.any() or not supported:
            raise RuntimeError('invalid untouched bowl control')
        result.append(peak)
    return result


def fruit(lib,seed,case):
    i,rolling,mode = case
    rows = run(lib,seed,i,np.zeros(N,int),[mode]*N,True,rolling)
    return [r for r in rows if r['name'] in ('lemon','red_bellpepper','yellow_bellpepper')]


def audit(folder,workers,seed,blocks):
    if blocks<1:
        raise ValueError('expected at least one 30-scene block')
    folder.mkdir(parents=True,exist_ok=False)
    bowls,fruits = [],set()
    for i in range(30*blocks):
        for s in SIDES:
            item = sample(seed,i,s)
            if item.name=='bowl':
                bowls.append((i,s))
            if item.name in ('lemon','red_bellpepper','yellow_bellpepper'):
                fruits.add(i)
    report = dict(source=source(),mujoco=mj.__version__,seed=seed,blocks=blocks,
                  peak_spin_limit=SCORE['max_spin_rad_s'],idle_bowls=len(bowls),rolling=[])
    with TemporaryDirectory() as tmp, ProcessPoolExecutor(workers) as pool:
        lib = compile_trace(tmp)
        peaks = list(pool.map(partial(idle,seed),bowls))
        for name,col in zip(('legacy','multi'),zip(*peaks)):
            report[name] = dict(above_limit=sum(x>SCORE['max_spin_rad_s'] for x in col),
                                median_peak_rad_s=float(np.median(col)),max_peak_rad_s=max(col))
        print('Idle controls',report['legacy'],report['multi'],flush=True)
        for rolling in ROLLING:
            for mode in MODES:
                jobs = [(i,rolling,mode) for i in sorted(fruits)]
                rows = [r for group in pool.map(partial(fruit,lib,seed),jobs) for r in group]
                assert len(rows)==6*blocks
                result = dict(mode=mode,rolling_m=rolling,overall=rates(rows),
                              median_error_mm=float(np.median([r['final_error_m'] for r in rows])*1000),
                              successes=dict(Counter(r['name'] for r in rows if r['success'])))
                report['rolling'].append(result)
                print(rolling,mode,result['overall']['successes'],result['median_error_mm'],flush=True)
    write(folder/'diagnostics.json',report)


if __name__=='__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',required=True,type=Path)
    p.add_argument('--workers',type=int,default=2)
    p.add_argument('--seed',type=int,default=981002)
    p.add_argument('--blocks',type=int,default=20)
    a = p.parse_args()
    audit(a.out,a.workers,a.seed,a.blocks)
