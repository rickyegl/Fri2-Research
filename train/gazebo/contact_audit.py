"""Paired contact sensitivity tests. Never modify the benchmark assets on disk."""
import argparse
from collections import Counter
import csv
from functools import lru_cache
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull

from .ggx_proposals import nominal, observe
from .oracle import run_jobs, SUITE, RESULTS
from .passive import HARD, rest
from .selector_report import read
from .side_policy import transfer
from .world import load, model, reset, scenario

BOTTLE = HARD[1]
FRESH = 985421
MODELS = HARD + ('ycb_012_strawberry','ycb_055_baseball','ycb_062_dice',
                 'ycb_070-b_colored_wood_blocks')


def footprint(asset):
    """Signed inward clearance from the projected COM to a near-base hull."""
    meta,_,_,parts = asset
    p = np.vstack(parts)
    depth = p[:,2]-p[:,2].min()
    rows = []
    for mm in (1,2,3,4,5):
        mask = depth<=mm/1000
        eq = ConvexHull(p[mask,:2]).equations
        margin = -1000*max(eq[:,:2]@meta['com'][:2]+eq[:,2])
        rows.append(dict(depth_mm=mm,vertices=int(mask.sum()),margin_mm=round(margin,4)))
    return rows


def support_variant(asset):
    """Project only the lowest 4 mm of the spray bottle hulls onto the base."""
    meta,v,f,parts = asset
    if meta['name']!=BOTTLE:
        raise ValueError('only the bottle has a tested support variant')
    low = min(p[:,2].min() for p in parts)
    copies = [p.copy() for p in parts]
    for p in copies:
        p[p[:,2]<=low+.004,2] = low
    return meta,v,f,copies


@lru_cache(maxsize=8)
def scene(name,j,legacy,flat):
    asset = load(name)
    if flat:
        asset = support_variant(asset)
    m = model(asset,*scenario(asset[0],SUITE,j))
    if legacy:
        m.opt.disableflags |= mj.mjtDisableBit.mjDSBL_NATIVECCD
    return asset[0],m


def variants(name):
    for flat in range(2 if name==BOTTLE else 1):
        for legacy in (0,1):
            yield legacy,flat


def trial(job,*,lib):
    seed,name,i = job
    meta,m = scene(name,i%2,0,0)
    item,j,xyz,obs,_ = observe(m,meta,seed,i)
    moves = nominal(obs,xyz,j)
    items,_ = scenario(meta,seed,i)
    rows = []
    for legacy,flat in variants(name):
        _,m = scene(name,j,legacy,flat)
        reset(m,items,j)
        row = rest(lib,m,items,j,i)
        row['rest_collision'] = row.pop('collision')
        result = transfer(lib,m,j,item,moves)
        row.update(seed=seed,legacy=legacy,flat=flat)
        for k in ('outcome','lift','collision','control'):
            row[k] = result[k]
        rows.append(row)
    return dict(seed=seed,name=name,scene=i,traces=rows)


def counts(rows):
    return dict(requests=len(rows),stable=sum(r['stable'] for r in rows),
                placed=sum(r['outcome']=='success' for r in rows),
                collisions=sum(bool(r['collision']) for r in rows),
                outcomes=Counter(r['outcome'] for r in rows))


def collect(work,out,jobs):
    refs = read(RESULTS/'graspgenx/selective')
    with (RESULTS/'lateral/passive.csv').open() as f:
        passive = {(r['name'],int(r['scene'])):r for r in csv.DictReader(f)}
    rows = []
    for seed,name,i in jobs:
        batch = json.loads((work/f'{seed}-{name}-{i}.json').read_text())['traces']
        if [(r['legacy'],r['flat']) for r in batch]!=list(variants(name)):
            raise ValueError('missing variant')
        for r in batch:
            if (r['seed'],r['name'],r['scene'])!=(seed,name,i):
                raise ValueError('stale request')
            if r['outcome']=='success' and (r['collision'] or not r['lift']
                                             or r['control'] not in ('no_lift','collision')):
                raise ValueError('unverified placement')
        if seed==SUITE:
            ref = refs[name,i,'grip']
            expected = 'rejected' if ref['strategy']=='blocked' else ref['outcome']
            if (batch[0]['outcome'],batch[0]['collision'],batch[0]['lift'])!=(
                    expected,ref['collision'],int(ref['lift'])):
                raise ValueError(f'reference mismatch {name} {i} {batch[0]} {expected}')
            if name in HARD and any(str(batch[0][k])!=passive[name,i][k]
                                    for k in ('stable','spin','speed','drift_mm','tilt_deg')):
                raise ValueError(f'passive mismatch {name} {i}')
        rows.extend(batch)
    out.mkdir(exist_ok=True,parents=True)
    with (out/'trials.csv').open('w') as f:
        w = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
    summary = dict(engine=mj.__version__,bottle=footprint(load(BOTTLE)),groups={})
    for seed,name in sorted({(r['seed'],r['name']) for r in rows}):
        group = summary['groups'][f'{seed}-{name}'] = {}
        for legacy,flat in variants(name):
            subset = [r for r in rows if (r['seed'],r['name'],r['legacy'],r['flat'])
                      ==(seed,name,legacy,flat)]
            label = ('legacy' if legacy else 'native')+('_flat' if flat else '')
            group[label] = counts(subset)
        print(seed,name,[(k,v['stable'],v['placed']) for k,v in group.items()])
    (out/'summary.json').write_text(json.dumps(summary,indent=2,sort_keys=True)+'\n')


if __name__=='__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--workers',type=int,default=5)
    p.add_argument('--work',type=Path,default=Path('local/contact-audit'))
    p.add_argument('--out',type=Path,default=Path('local/contact-report'))
    a = p.parse_args()
    jobs = [(seed,n,i) for seed,names in [(SUITE,MODELS),(FRESH,HARD[:3])]
            for n in names for i in range(16)]
    run_jobs(jobs,trial,a.work,a.workers)
    collect(a.work,a.out,jobs)
