"""Paired benchmark for a one-arm inclined entry under a plate rim."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import csv
from functools import partial
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from sim.scene import GAP, SIDES
from sim.trial import CYCLE
from train.gazebo.bench import EMPTY_CLOSURE, execute, perceive, plan_pair
from train.grip.env import ramp, STEPS
from train.v4.plan import Move, parked
from warpbench.native import compile_trace
from .depth import cloud, fit, scan
from .lateral import lateral_ik
from .shapes import PROFILES, model, scenario


def geometry(obs, thickness, heading, pitch):
    """Compute the plateside wrist geometry or reject insufficient clearance."""
    forward = np.array([np.cos(heading),np.sin(heading),0.])
    approach = np.cos(pitch)*forward - [0.,0.,np.sin(pitch)]
    closing = np.sin(pitch)*forward + [0.,0.,np.cos(pitch)]
    spread = thickness/np.cos(pitch)+.005
    edge = np.r_[obs.xy,obs.height-.5*thickness] - .5*obs.diameter*forward
    # Enter 12 mm along the tool axis with the jaws centered on the rim.
    tip = edge+.012*approach
    # Each finger has its center 6 mm outside its slide, and another
    # 6 mm of material outside that. The pad front ends at the tip site.
    if tip[2]-(spread/2+.012)*closing[2]<.001:
        raise ValueError('under-rim clearance')
    return tip, approach, closing, spread


def paths(obs, goal, side, thickness):
    """Select the first kinematically feasible side entry before contact."""
    if obs is None:
        raise ValueError('no fit')
    hand = SIDES[side]
    # Start facing forward, then try approaching from the near side.
    sign = 1-2*side
    pitches = np.deg2rad([40,52,60])
    headings = sign*np.deg2rad([0,30,-30,60,-60])
    feasible_clearance = False
    for pitch in pitches:
        for heading in headings:
            try:
                tip,approach,closing,spread = geometry(obs,thickness,heading,pitch)
            except ValueError:
                continue
            if spread>GAP[hand]:
                continue
            feasible_clearance = True
            xyz = tip + ramp('carry')[:,None]*np.r_[np.asarray(goal)-obs.xy,0.]
            xyz -= .035*(1-ramp('descend')+ramp('retreat'))[:,None]*approach
            xyz[:,2] += .14*(ramp('lift')-ramp('lower'))+.003*ramp('lower')
            try:
                q = lateral_ik(hand,xyz,approach,closing)
            except ValueError:
                continue
            idle = np.tile(parked(SIDES[1-side]),(STEPS,1))
            moves = []
            for opened in (False,True):
                gap = np.full(STEPS,spread)
                if not opened:
                    gap -= (spread-.001)*(ramp('close')-ramp('release'))
                moving = np.column_stack((q,gap/2,gap/2))
                path = np.column_stack((idle,moving) if side else (moving,idle))
                owners = ('',hand) if side else (hand,'')
                moves.append(Move(path,owners,'side_rim'))
            return moves
    raise ValueError('unreachable' if feasible_clearance else 'under-rim clearance')


def trial(key, *, lib, seed):
    profile,index = key
    items,side = scenario(profile,seed,index)
    item = items[side]
    world = model(items,side,profile)
    xyz = cloud(scan(world,side,'1080p'),'1080p',seed,index)
    obs = fit(xyz)
    reference = perceive('ycb_029_plate',item.goal,xyz)
    pairs = {}
    if reference is not None:
        try:
            pairs['reference'] = plan_pair(reference,xyz,side)
        except ValueError:
            pass
    problem = 'no fit' if reference is None else 'unreachable'
    rejected = {'reference':problem}
    try:
        pairs['side_rim'] = paths(obs,item.goal,side,.001*profile.sections[-1][2])
    except ValueError as exc:
        rejected['side_rim'] = str(exc)

    rows = []
    for mode in ('reference','side_rim'):
        row = dict(profile=profile.name,scene=index,source=SIDES[side],mode=mode,
                   outcome=rejected.get(mode,''),lift=0,collision='',open_lift=0,
                   open_success=0,arms=0,rise_m='',bilateral_fraction='',**EMPTY_CLOSURE)
        if mode in pairs:
            grip,control = pairs[mode]
            actual,opened = [execute(lib,world,side,item,move) for move in (grip,control)]
            row.update({key:actual[key] for key in EMPTY_CLOSURE})
            row.update(outcome=actual['outcome'],lift=actual['lift'],
                       collision=actual['collision'],open_lift=opened['lift'],
                       open_success=int(opened['outcome']=='success'),
                       arms=len(grip.owners[side]),rise_m=actual['rise'],
                       bilateral_fraction=actual['contact'])
        rows.append(row)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed',type=int,default=981209)
    parser.add_argument('--cases',type=int,default=16)
    parser.add_argument('--workers',type=int,default=4)
    parser.add_argument('--out',type=Path,default=Path('local/plate-side.csv'))
    args = parser.parse_args()
    if min(args.cases,args.workers)<1 or args.seed<0:
        parser.error('use positive cases and workers and a nonnegative seed')
    keys = [(profile,i) for profile in PROFILES for i in range(args.cases)]
    with TemporaryDirectory() as tmp, ProcessPoolExecutor(args.workers) as pool:
        run = partial(trial,lib=compile_trace(tmp),seed=args.seed)
        rows = [row for group in pool.map(run,keys) for row in group]
    args.out.parent.mkdir(parents=True,exist_ok=True)
    with args.out.open('w') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    for mode in ('reference','side_rim'):
        counts = Counter(row['outcome'] for row in rows if row['mode']==mode)
        rate = 60*counts['success']/(len(keys)*CYCLE)
        print(mode,dict(counts),f'{rate:.3f} transfers per simulated minute')
    if any(row['open_lift'] or row['open_success'] for row in rows):
        raise RuntimeError('no-squeeze control failed')


if __name__=='__main__':
    main()
