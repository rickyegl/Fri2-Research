"""Paired GraspGen-X test on the legacy 1080p simultaneous dual-arm scenes."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from functools import partial
import json
import multiprocessing
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

from sim.control import plan
from sim.scene import SIDES, build, sample
from train.depth.observe import clouds, estimate
from warpbench.native import compile_trace, score_path
from . import ggx_proposals as ggx
from .ggx import choose, report


def run(i, lib, seed, device):
    items = [sample(seed, i, s) for s in SIDES]
    m = build(items)
    points = clouds(m, seed, i, '1080p')
    obs = [estimate(o.name, o.goal, xyz) for o, xyz in zip(items, points)]
    paths = [] if None in obs else [plan(obs, opened) for opened in (False, True)]
    new = [p.copy() for p in paths]
    info = []
    for j, (arm, obj, xyz) in enumerate(zip(SIDES, obs, points)):
        details = dict(hand=arm, inference_s=0., rank='', score='', height_m='',
                       yaw='', width_m='', route='blocked', points=len(xyz))
        if paths:
            details['route'] = 'sparse'
            if len(xyz) >= 100:
                poses, scores, elapsed = ggx.infer(xyz, arm, seed, obj.name+'-'+arm, i, device)
                moves, fit = choose(obj, xyz, j, arm, poses, scores)
                details.update(fit, inference_s=elapsed,
                               route='graspgenx' if moves else 'no_vertical_fit')
                sl = slice(8*j, 8*j+8)
                for path, move in zip(new, moves):
                    path[:, sl] = move.path[:, sl]
        info.append(details)

    def evaluate(paths, k):
        if not paths:
            return [dict(outcome='no_fit', sustained_lift=False, collision='')]*2
        d = mj.MjData(m)
        d.qpos[:16] = d.ctrl[:] = paths[k][0]
        mj.mj_forward(m, d)
        result = score_path(lib, seed, i, items, m, d, paths[k])
        if any(r['outcome']=='unstable_simulation' for r in result):
            raise RuntimeError('unstable simulation')
        return result

    rows = []
    for k, mode in enumerate(('grip', 'open')):
        before, after = evaluate(paths, k), evaluate(new, k)
        for j, (a, b) in enumerate(zip(before, after)):
            strategy = 'parallel' if paths else 'blocked'
            rows.append(dict(name=items[j].name, scene=i, mode=mode,
                             strategy=strategy, ref_strategy=strategy,
                             outcome=b['outcome'], ref_outcome=a['outcome'],
                             lift=int(b['sustained_lift']), ref_lift=int(a['sustained_lift']),
                             collision=b['collision'], ref_collision=a['collision'], **info[j]))
    print(i, [r['route'] for r in info], flush=True)
    return rows


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--weights', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--seed', type=int, default=617034)
    p.add_argument('--scenes', type=int, default=500)
    p.add_argument('--workers', type=int, default=1)
    p.add_argument('--device', choices=('cpu', 'cuda'), default='cpu')
    a = p.parse_args()
    if min(a.workers, a.scenes) < 1 or (a.device == 'cuda' and a.workers != 1):
        p.error('use positive counts and a single process on CUDA')
    a.out.mkdir(parents=True, exist_ok=True)
    ggx._samplers = ggx.samplers(a.weights, a.device)
    with TemporaryDirectory() as tmp:
        job = partial(run, lib=compile_trace(tmp), seed=a.seed, device=a.device)
        if a.workers == 1:
            rows = [r for i in range(a.scenes) for r in job(i)]
        else:
            with ProcessPoolExecutor(a.workers, mp_context=multiprocessing.get_context('fork')) as pool:
                rows = [r for batch in pool.map(job, range(a.scenes)) for r in batch]
    result = dict(seed=a.seed, scenes=a.scenes, engine=mj.__version__, **report(rows))
    for key in ('candidate', 'reference'):
        # Each pair consumes one cycle in this suite.
        result[key]['correct_per_sim_min'] *= 2
        result[key]['simulated_cycle_seconds'] /= 2
    with (a.out/'trials.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    (a.out/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    print(result['paired'], result['routes'])
    for key in ('reference', 'candidate'):
        if result[key]['open_lifts'] or result[key]['open_successes']:
            raise RuntimeError(f'{key} no-squeeze control failed')


if __name__ == '__main__':
    main()
