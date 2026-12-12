"""Matched dual-arm lifts and placements from exact and reconstructed shapes."""
import argparse
import csv
import tempfile
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import partial
from pathlib import Path

import mujoco as mj
import numpy as np
from sim.scene import SIDES, LIMITS, DT
from train.v3.plate import commands
from train.v4.plan import Move
from train.v4.timing import score
from train.v4.world import step
from warpbench.native import compile_trace, PHASE
from .shapes import PROFILES, scenario, model
from .depth import scan, cloud, fit, Fit

MODES = ('exact','720p','1080p','damaged','adaptive','inset4','inset8',
         'open','adaptive_open','inset4_open','inset8_open')


def run(lib,m,j,item,obs,mode):
    opened = mode.endswith('open')
    variant = mode.removesuffix('_open')
    adaptive = variant=='adaptive'
    inset = {'inset4':.007,'inset8':.011}.get(variant,.003)
    if obs is None:
        return 'no_fit',False,0.,0.
    # A round plate has no measured yaw. Always approach parallel to world Y.
    proxy = replace(item,xy=tuple(obs.xy),size=(obs.diameter,obs.diameter,obs.height),
                    yaw=0.,yaw_error=0.,error=(0.,0.))
    try:
        tip = float(np.clip(obs.height-.005,.008,.045)) if adaptive else .008
        path = commands(proxy,opened,tip_height=tip,inset=inset)
    except ValueError as e:
        if str(e) not in ('outside vertical workspace','joint range'):
            raise
        return 'unreachable',False,0.,0.
    move = Move(path,('LR','') if j==0 else ('','LR'),'rim')
    bodies = np.array([m.body(s+'item').id for s in SIDES],np.int32)
    d = mj.MjData(m)
    d.qpos[:16] = d.ctrl[:] = path[0]
    mj.mj_forward(m,d)
    trace,hits = step(lib,m,d,path,move,bodies)
    mj.mj_forward(m,d)
    if abs(d.time-len(path)*DT)>1e-6:
        raise RuntimeError('bad simulation clock')
    flags = trace[:,:,4].astype(int)
    t = trace[:,j].copy()
    t[:,4] = (flags[:,j]&12) | (flags[:,0]&flags[:,1]&3)
    result = score(t,item,hits[j],PHASE)
    lo,hi = np.array(LIMITS).T
    q = trace[:,:,11:17]
    result.peak_joint_excursion = max(0.,float((q-hi).max()),float((lo-q).max()))
    row = result.result(SIDES[j],item,0,0,d.xpos[bodies[j]])
    return row['outcome'],row['sustained_lift'],row['bilateral_fraction'],row['peak_rise_m']


def case(key,lib,seed):
    p,i = key
    items,j = scenario(p,seed,i)
    item = items[j]
    m = model(items,j,p)
    obs = {'exact':Fit(np.array(item.xy),item.size[0],item.size[2],
                       p.sections[0][1]/1000,0,0)}
    for mode in ('720p','1080p'):
        rays = scan(m,j,mode)
        obs[mode] = fit(cloud(rays,mode,seed,i))
    obs['damaged'] = fit(cloud(rays,'1080p',seed,i,True))
    for label in MODES[4:]:
        obs[label] = obs['1080p']
    rows = []
    for mode in MODES:
        a = obs[mode]
        outcome,lift,pads,rise = run(lib,m,j,item,a,mode)
        row = dict(profile=p.name,scene=i,source=SIDES[j],mode=mode,outcome=outcome,
                   lift=int(lift),four_pad=pads,rise_mm=round(rise*1000,2))
        err = [] if a is None else [np.linalg.norm(a.xy-item.xy),a.diameter-item.size[0],
                                    a.height-item.size[2],a.height-a.floor-
                                    (p.height-p.sections[0][1])*.001]
        for n,col in enumerate(('center_mm','diameter_mm','rim_mm','relief_mm')):
            row[col] = round(float(err[n])*1000,3) if err else ''
        row.update(points=a.valid if a else 0,sectors=a.sectors if a else 0)
        rows.append(row)
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed',type=int,default=981209)
    ap.add_argument('--cases',type=int,default=32)
    ap.add_argument('--workers',type=int,default=4)
    ap.add_argument('--out',type=Path,default=Path('local/plate-report'))
    args = ap.parse_args()
    if min(args.workers,args.cases)<1:
        ap.error('cases and workers must be positive')
    args.out.mkdir(parents=True,exist_ok=True)
    rows = []
    with tempfile.TemporaryDirectory() as tmp, ProcessPoolExecutor(args.workers) as pool:
        job = partial(case,lib=compile_trace(tmp),seed=args.seed)
        keys = [(p,i) for i in range(args.cases) for p in PROFILES]
        for k,group in enumerate(pool.map(job,keys),1):
            rows.extend(group)
            if k%32==0:
                print(f'{k}/{len(keys)} scenes',flush=True)
    with (args.out/'trials.csv').open('w') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    from .report import report
    report(rows,args)
    if any(r['mode'].endswith('open') and (r['lift'] or r['outcome']=='success') for r in rows):
        raise RuntimeError('open control failed')


if __name__=='__main__':
    main()
