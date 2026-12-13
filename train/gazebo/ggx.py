"""Evaluate cached GraspGen-X grasps through the native vertical controller."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import replace
from functools import partial
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

from sim.control import targets
from sim.scene import GAP, SIDES
from train.v4.plan import Move, parked
from warpbench.native import compile_trace, PHASE
from .bench import execute, summarize, trials
from .assets import CACHE, PIN
from .ggx_proposals import assets, fingerprint, observe, N, OFFSET, TIP_Z
from .world import load, model, scenario


def vertical(obj, xyz, arm, pose):
    """Project a near-downward pose at the pad center and fit the local jaw gap."""
    axis = pose[:3, 2]
    if axis[2] > -np.cos(np.pi/6):
        return None
    yaw = np.arctan2(pose[1, 0], pose[0, 0])
    normal = np.array([np.cos(yaw), np.sin(yaw)])
    center = pose[:2, 3] + axis[:2]*OFFSET[2]
    tip = pose[2, 3] + axis[2]*TIP_Z
    # Only stereo points between the projected fingers can support this grasp.
    delta = xyz[:, :2] - center
    band = abs(delta @ [-normal[1], normal[0]]) <= .014
    if band.sum() < 12:
        return None
    z = xyz[band, 2]
    top = np.quantile(z, .98)
    bottom = max(.002, top-.09, float(tip))
    if bottom > top-.005:
        return None
    across = delta[band] @ normal
    visible = across[z >= bottom]
    if len(visible) < 12:
        return None
    lo, hi = np.quantile(visible, [.01, .99])
    width = hi-lo
    shift = (lo+hi)/2
    if not .004 < width < GAP[arm]-.004 or abs(shift) > .015:
        return None
    xy = center + normal*shift
    goal = np.asarray(obj.goal) + (xy-obj.xy)
    local = replace(obj, xy=tuple(xy), goal=tuple(goal), kind='box',
                    size=(width, .028, top), yaw=float(yaw))
    return local, bottom


def choose(obj, xyz, j, arm, poses, scores):
    """Take the highest-ranked feasible proposal before any simulation."""
    return next(feasible(obj,xyz,j,arm,poses,scores), ([], {}))


def feasible(obj, xyz, j, arm, poses, scores):
    """Yield every reachable projection in the original confidence order."""
    if (poses.shape != (N, 4, 4) or scores.shape != (N,)
            or not np.isfinite(poses).all() or not np.isfinite(scores).all()):
        raise ValueError('invalid proposals')
    for rank, k in enumerate(np.argsort(-scores, kind='stable'), 1):
        candidate = vertical(obj, xyz, arm, poses[k])
        if candidate is None:
            continue
        local, bottom = candidate
        try:
            paths = [targets(arm, local, opened, tip_height=bottom)
                     for opened in (False, True)]
        except ValueError as e:
            if str(e) not in ('joint range', 'outside vertical workspace'):
                raise
            continue
        owners = ('', arm) if j else (arm, '')
        moves = []
        for path in paths:
            joint = np.tile(np.r_[parked('L'), parked('R')], (len(PHASE), 1))
            start = 8*SIDES.index(arm)
            joint[:, start:start+8] = path
            moves.append(Move(joint, owners, 'graspgenx'))
        yield moves, dict(rank=rank, score=float(scores[k]), height_m=bottom,
                           yaw=float(local.yaw), width_m=local.size[0])


def compare(meta, lib, seed, cases, proposals, use_for=None):
    # Re-run the unmodified reference. Reuse its measured result only when the
    # pre-motion decision leaves its exact grip and control paths unchanged.
    ref = trials(meta, lib, seed, cases, CACHE)
    if use_for and meta['name'] not in use_for:
        return [dict(old, route='reference', hand='unchanged', inference_s=0.,
                     rank='', score='', height_m='', yaw='', width_m='',
                     ref_strategy=old['strategy'], ref_outcome=old['outcome'],
                     ref_lift=old['lift'], ref_collision=old['collision']) for old in ref]
    asset = load(meta['name'])
    rows = []
    for i in range(cases):
        world = model(asset, *scenario(meta, seed, i))
        item, j, xyz, obs, arm = observe(world, meta, seed, i)
        moves, details = [], {}
        seconds = 0.
        if not arm:
            route = 'blocked'
        elif arm not in SIDES:
            route = 'coordinated'
        elif len(xyz) < 100:
            route = 'sparse'
        else:
            path = proposals/f'{item.name}-{i}.npz'
            with np.load(path) as sample:
                if str(sample['key']) != fingerprint(xyz, arm):
                    raise ValueError(f'stereo input or gripper mismatch for {path}')
                moves, details = choose(obs[0], xyz, j, arm, sample['poses'], sample['scores'])
                seconds = float(sample['seconds'])
            route = 'graspgenx' if moves else 'no_vertical_fit'
        for k, mode in enumerate(('grip', 'open')):
            old, = [r for r in ref if r['scene']==i and r['mode']==mode]
            row = dict(old, route=route, hand=arm, inference_s=seconds,
                       rank='', score='', height_m='', yaw='', width_m='',
                       ref_strategy=old['strategy'], ref_outcome=old['outcome'],
                       ref_lift=old['lift'], ref_collision=old['collision'])
            if moves:
                row.update(strategy='graspgenx', **details)
                row.update(execute(lib, world, j, item, moves[k]))
            rows.append(row)
    return rows


def report(rows):
    ref = [dict(r, strategy=r['ref_strategy'], outcome=r['ref_outcome'],
                lift=r['ref_lift'], collision=r['ref_collision']) for r in rows]
    grip = [r for r in rows if r['mode']=='grip']
    def paired(batch):
        gains = losses = before = after = 0
        for r in batch:
            a, b = r['ref_outcome']=='success', r['outcome']=='success'
            before += a
            after += b
            gains += b and not a
            losses += a and not b
        return dict(requests=len(batch), reference=before, candidate=after,
                    gained=gains, lost=losses)
    def groups(field):
        return {k: paired([r for r in grip if r[field]==k])
                for k in sorted({r[field] for r in grip})}
    times = [r['inference_s'] for r in grip if r['inference_s'] > 0]
    return dict(reference=summarize(ref), candidate=summarize(rows), paired=paired(grip),
                routes=groups('route'), strategies=groups('ref_strategy'),
                arms=groups('hand'), model_calls=len(times),
                median_seconds=float(np.median(times)) if times else None,
                assets=groups('name'))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--use-for', nargs='+', help='use Fri2 unchanged outside these names')
    p.add_argument('--only', nargs='+', help='score only these names')
    p.add_argument('--proposals', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--seed', type=int, default=984211)
    p.add_argument('--cases', type=int, default=16)
    p.add_argument('--workers', type=int, default=4)
    a = p.parse_args()
    if min(a.workers, a.cases) < 1 or a.seed < 0:
        p.error('invalid workers, cases or seed')
    models = assets()
    if a.only:
        models = [m for m in models if m['name'] in a.only]
    valid = {m['name'] for m in models}
    if a.use_for:
        models.sort(key=lambda m: m["name"] in a.use_for)
    if (set(a.only or []) | set(a.use_for or [])) - valid:
        p.error('unknown or excluded object')
    a.out.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory() as tmp, ProcessPoolExecutor(a.workers) as pool:
        job = partial(compare, lib=compile_trace(tmp), seed=a.seed, cases=a.cases,
                      proposals=a.proposals, use_for=a.use_for)
        rows = [row for batch in pool.map(job, models) for row in batch]
    result = dict(seed=a.seed, cases=a.cases, source=PIN, engine=mj.__version__,
                  use_for=a.use_for, **report(rows))
    with (a.out/'trials.csv').open('w') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    (a.out/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    print(result['paired'], result['routes'])
    for key in ('reference', 'candidate'):
        if result[key]['open_lifts'] or result[key]['open_successes']:
            raise RuntimeError(f'{key} no-squeeze control failed')


if __name__ == '__main__':
    main()
