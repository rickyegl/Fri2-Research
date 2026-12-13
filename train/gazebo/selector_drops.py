"""Replay scored early releases. This diagnostic never feeds back into planning."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

from sim.scene import SIDES, DT
from sim.trial import SCORE
from warpbench.native import compile_trace
from . import effort
from .ggx_proposals import observe, fingerprint
from .selection import select
from .world import load, model, scenario


def replay(lib,pool,cache,seed,row,settings):
    i, name = int(row['scene']),row['name']
    asset = load(name)
    m = model(asset,*scenario(asset[0],seed,i))
    item,j,xyz,obs,_ = observe(m,asset[0],seed,i)
    with np.load(cache/f'{name}-{i}.npz') as data:
        if str(data['key'])!=fingerprint(xyz,SIDES[j]):
            raise ValueError('mismatched stereo points')
        proposals = () if settings['analytical'] else (data['poses'],data['scores'])
        plan,_ = select(lib,pool,obs[0],xyz,j,*proposals,
                        prefer_level=settings.get('prefer_level',False))
    moves,clock = plan
    d = mj.MjData(m)
    d.qpos[:16] = d.ctrl[:] = moves[0].path[0]
    mj.mj_forward(m,d)
    bodies = np.array([m.body(s+'item').id for s in SIDES],np.int32)
    trace,_,info = effort.run(lib,m,d,moves[0],bodies,clock=clock)
    lift = np.flatnonzero(clock=='lift')[0]
    clock = np.insert(clock,lift,['close']*info['extra_steps'])
    t = trace[:,j]
    rise = t[:,2]-item.size[2]/2
    support = (t[:,4].astype(int)&3)==3
    missing = np.isin(clock,['lower','release']) & ~support & (rise>SCORE['max_release_height_m'])
    ix = np.flatnonzero(np.diff(np.r_[False,missing,False])).reshape(-1,2)
    start,stop = next((a,b) for a,b in ix if (b-a)*DT>SCORE['max_unsupported_s'])
    return dict(name=name,scene=i,phase=clock[start],rise_mm=round(rise[start]*1000,2),
                unsupported_ms=round((stop-start)*DT*1000),
                ms_from_release_command=round((start-np.flatnonzero(clock=='release')[0])*DT*1000),
                tilt_deg=round(np.rad2deg(np.arccos(np.clip(t[start,3],-1,1))),2))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--cache',type=Path,required=True)
    p.add_argument('--result',type=Path,required=True)
    p.add_argument('--seed',type=int,required=True)
    a = p.parse_args()
    settings = json.loads((a.result/'summary.json').read_text())
    if a.seed!=settings['seed']:
        p.error('wrong replay seed')
    with (a.result/'trials.csv').open() as f:
        failures = [r for r in csv.DictReader(f) if r['mode']=='grip' and r['outcome']=='premature_release']
    with TemporaryDirectory() as tmp, ThreadPoolExecutor(4) as pool:
        lib = compile_trace(tmp)
        rows = [replay(lib,pool,a.cache,a.seed,row,settings) for row in failures]
    if rows:
        with (a.result/'drops.csv').open('w') as f:
            writer = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
            writer.writeheader()
            writer.writerows(rows)


if __name__=='__main__':
    main()
