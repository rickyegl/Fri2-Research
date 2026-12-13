"""Predefined stereo-based approaches. Never retry inside a scored scene."""
import argparse
from collections import Counter
import csv
from dataclasses import replace
from functools import partial
import json
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

from sim.control import targets
from sim.scene import GAP,SIDES
from train.depth.observe import circle
from train.grip.env import ramp,STEPS
from train.v4.plan import Move, parked, side_clamp
from .bench import execute
from .ggx_proposals import observe
from .lateral import opposed, pinch_path
from .oracle import run_jobs,suite_model,SUITE
from .passive import HARD

EXTRA = ('ycb_004_sugar_box','ycb_005_tomato_soup_can','ycb_006_mustard_bottle')
MODELS = HARD+EXTRA


def entry(obj,xyz,j,heading,pitch):
    flat = obj.name in (HARD[0],HARD[2])
    width = np.ptp(xyz[:,:2]@[-np.sin(heading),np.cos(heading)])
    if obj.name==HARD[1]:
        width = .081
    height = min(.12,obj.size[2]*.51)
    reach = .040
    if flat:
        reach = .031
        height = .014*np.cos(pitch)+.003+reach*np.sin(pitch)
    arm = j if width<GAP[SIDES[j]]-.004 else 0
    return pinch_path(obj,j,heading,pitch,height,width,.007 if flat else .019,
                      reach=reach,arm=arm)


def gentle(obj,j,compression):
    """Soft closure and delayed release for thin, light bodies."""
    arm = 0 if obj.size[0]>.074 else j
    side = SIDES[arm]
    pair = []
    for opened in (False,True):
        moving = targets(side,obj,opened,tip_height=.002)
        spread = min(GAP[side],obj.size[0]+.020)
        gap = np.full(STEPS,spread)
        if not opened:
            gap -= (spread-obj.size[0]+compression)*(ramp('close')-ramp('release',.18,.78))
        moving[:,6:8] = gap[:,None]/2
        idle = np.tile(parked(SIDES[1-arm]),(STEPS,1))
        pair.append(Move(np.column_stack((idle,moving) if arm else (moving,idle)),
                         ('',side) if j else (side,''),'gentle'))
    return pair


def paired_clamp(obj,j,compression):
    owners = ('','LR') if j else ('LR','')
    return [Move(side_clamp(obj,k,compression=compression),owners,'clamp') for k in (False,True)]


def round_options(obj,xyz,j):
    """Use a measured center and two opposing exterior pads on rounded bodies."""
    code = int(obj.name[4:7])
    xy = xyz[:,:2]
    if code==53:
        # Sphere center from the visible cap, with the known radius above the table.
        center = np.mean(xy,axis=0)
        q = xy-center
        z = xyz[:,2]-.063
        offset = np.linalg.lstsq(np.column_stack((2*q,np.ones(len(q)))),
                                 (q*q).sum(1)+z*z,rcond=None)[0][:2]
        center += offset
        span,height,gap,depths = .127,.037,.034,(.006,.014)
    else:
        if code==28:
            span,height,gap,depths = .267,.004,.030,(.012,.024)
        elif code==19:
            span,height,gap,depths = .133,.157,.034,(.012,.025)
        elif code==25:
            span,height,gap,depths = .089,.009,.039,(.008,.017)
            rim = xyz[xyz[:,2]>.070,:2]
            if len(rim)>=12:
                xy = rim
        else:
            raise ValueError('unknown round model')
        if np.linalg.matrix_rank(xy-xy.mean(0))<2:
            return
        center = circle(xy[ConvexHull(xy).vertices])
    aligned = replace(obj,xy=center)
    for k,turn in enumerate((0.,-.38,.38)):
        for idx,depth in enumerate(depths):
            yield 'round',2*k+idx,partial(opposed,aligned,j,np.pi/2+turn,span,height,
                                         depth,lift=.153,gap=gap)


def options(obj,xyz,j):
    """Order is fixed by label and observation before any trial runs."""
    if obj.name not in HARD[3:]:
        flat = obj.name in (HARD[0],HARD[2])
        # Align the finger pads with the nearest measured rectangular face.
        theta = (obj.yaw+np.pi/2) % np.pi - np.pi/2
        if abs(theta)>.85:
            theta -= np.sign(theta)*np.pi/2
        if obj.name==EXTRA[1]:
            theta = 0.
        if flat:
            headings = [(theta,38),(theta-.25,45),(theta+.25,45)]
        else:
            headings = [(theta,15),(-.5,0),(.5,0),(0.,15),(-.5,15),(.5,15)]
        for k,(heading,pitch) in enumerate(headings):
            yield 'side' if not flat else 'inclined',k,partial(
                entry,obj,xyz,j,heading,np.deg2rad(pitch))
        if flat:
            for k,comp in enumerate((.001,.004,.008)):
                yield 'gentle',k,partial(gentle,obj,j,comp)
        return
    if obj.name==HARD[3]:
        rim = xyz[xyz[:,2]<.060,:2]
        if len(rim)<12:
            return
        center = circle(rim[ConvexHull(rim).vertices])
        from .selection import register,refine
        fit = register(obj.name,xyz)
        if fit is not None:
            # Center the grip on the bowl but target the original model frame.
            fit = refine(obj,j,xyz,fit)
            for k,turn in enumerate((0.,-.42,.42)):
                aligned = replace(obj,xy=center,goal=np.asarray(obj.goal)+center-fit[1])
                yield 'bowl_side',k,partial(opposed,aligned,j,np.pi/2+turn,
                                              .261,.013,.022,lift=.15,gap=.030)
        obj = replace(obj,xy=center,goal=np.asarray(obj.goal)+center-obj.xy,
                      size=(.261,.261,.080),yaw=0.)
        configs = [(angle,.261,.010,depth,.149,.027) for angle in (0.,-.32,.32)
                   for depth in (.014,.029)]
        for k,comp in enumerate((.012,.025)):
            yield 'rim_clamp',k,partial(paired_clamp,obj,j,comp)
    elif obj.name==HARD[4]:
        angle = (obj.yaw+np.pi/4)%(np.pi/2)-np.pi/4
        configs = [(angle,.140,z,depth,.190,.039) for z in (.080,.089) for depth in (.022,.038,.052)]
    else:
        angle = (obj.yaw+np.pi/4)%(np.pi/2)-np.pi/4
        configs = [(angle,.180,.005,d,.158,g) for g in (.027,.038) for d in (.022,.036,.050)]
        obj = replace(obj,size=(.155,.170,.040))
        yield 'edge_clamp',0,partial(paired_clamp,obj,j,.045)
    for k,(angle,span,z,depth,lift,gap) in enumerate(configs):
        yield 'opposed',k,partial(opposed,obj,j,angle+np.pi/2,span,z,depth,lift=lift,gap=gap)


def trial(job,*,lib):
    seed,name,i = job
    asset,m = suite_model(name,i%2)
    item,j,xyz,obs,_ = observe(m,asset[0],seed,i)
    rows = []
    for family,k,build in options(obs[0],xyz,j):
        row = dict(name=name,scene=i,family=family,index=k,hand='',outcome='infeasible',
                   lift=0,collision='',error_m='',control='',reason='')
        rows.append(row)
        try:
            moves = build()
        except ValueError as e:
            if str(e) not in ('jaw span','outside workspace','joint range','wrist did not converge',
                              'singular direction','discontinuous wrist path','outside vertical workspace'):
                raise
            row['reason'] = str(e)
            continue
        try:
            r,control = [execute(lib,m,j,item,move) for move in moves]
        except RuntimeError as e:
            if str(e)!='bad trajectory':
                raise
            row.update(outcome='unstable_simulation',reason=str(e))
            continue
        if control['lift'] or control['outcome']=='success':
            row.update(outcome='invalid_control',reason=r['outcome'],control=control['outcome'],
                       hand=moves[0].owners[j],collision=r['collision'])
            continue
        row.update(hand=moves[0].owners[j],outcome=r['outcome'],lift=r['lift'],
                   collision=r['collision'],error_m=r['error'],control=control['outcome'])
    return dict(seed=seed,name=name,scene=i,traces=rows)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--work',type=Path,default=Path('local/side'))
    p.add_argument('--out',type=Path,default=Path('local/side-results'))
    p.add_argument('--workers',type=int,default=4)
    a = p.parse_args()
    jobs = [(SUITE,n,i) for i in range(16) for n in MODELS]
    run_jobs(jobs,trial,a.work,a.workers)
    rows = []
    for seed,n,i in jobs:
        record = json.loads((a.work/f'{seed}-{n}-{i}.json').read_text())
        if (record['name'],record['scene'],record['seed'])!=(n,i,seed):
            raise ValueError('stale trial')
        rows.extend(record['traces'])
    a.out.mkdir(parents=True,exist_ok=True)
    with (a.out/'side.csv').open('w') as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    for n in MODELS:
        batch = [r for r in rows if r['name']==n]
        print(n,len({r['scene'] for r in batch if r['outcome']=='success'}),
              Counter(r['outcome'] for r in batch))


if __name__=='__main__':
    main()
