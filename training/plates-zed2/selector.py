"""Fresh-seed evaluation of an experimental rim-depth rule.

Run with PYTHONPATH=. from the repository root after copying this script there.
"""
import csv
import tempfile
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np
from train.plates.shapes import PROFILES, scenario, model
from train.plates.depth import scan, fit, cloud
from train.plates.bench import run
from warpbench.native import compile_trace

SEED = 981210
N = 32


def choose(xyz, observation):
    if observation is None:
        return '1080p',None
    inward = observation.diameter/2 - np.linalg.norm(xyz[:,:2]-observation.xy,axis=1)
    band = xyz[(inward>=.010)&(inward<=.014),2]
    if len(band)<20:
        return '1080p',None
    drop = observation.height - float(np.median(band))
    return ('1080p' if drop>=.010 else 'inset8'),drop


def test(key,lib):
    p,i = key
    items,j = scenario(p,SEED,i)
    m = model(items,j,p)
    xyz = cloud(scan(m,j,'1080p'),'1080p',SEED,i)
    obs = fit(xyz)
    choice,drop = choose(xyz,obs)
    rows = {}
    for mode in ('1080p','inset8','open' if choice=='1080p' else 'inset8_open'):
        rows[mode] = run(lib,m,j,items[j],obs,mode)
    control,lift,*_ = list(rows.values())[-1]
    if lift or control=='success':
        raise RuntimeError('unexpected lift with open grippers')
    a,b = rows['1080p'][0],rows['inset8'][0]
    return dict(profile=p.name,scene=i,drop_mm=None if drop is None else round(1000*drop,3),
                choice=choice,baseline=a,inset8=b,selected=rows[choice][0],
                lift=int(rows[choice][1]),control=control)


if __name__=='__main__':
    with tempfile.TemporaryDirectory() as tmp, ProcessPoolExecutor(7) as pool:
        job = partial(test,lib=compile_trace(tmp))
        results = list(pool.map(job,[(p,i) for i in range(N) for p in PROFILES]))
    with Path(__file__).with_name('selector.csv').open('w') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(results[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(results)
    for p in PROFILES:
        group = [r for r in results if r['profile']==p.name]
        print(p.name,*[sum(r[k]=='success' for r in group)
                       for k in ('baseline','inset8','selected','control')],
              'regressions',sum(r['baseline']=='success' and r['selected']!='success' for r in group))
