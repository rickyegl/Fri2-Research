"""Generate reproducible GraspGen-X proposals for Fri2's single-hand transfers."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
import logging
import multiprocessing
import os
from pathlib import Path
import time

import numpy as np

from sim.scene import GAP, SIDES
from .assets import CACHE, PIN, PARENT
from .bench import scan, cloud, perceive, plan_pair
from .world import load, model, reset, scenario

# The origin is the palm center in sim/scene.py. The inner faces sweep a box.
OFFSET = (0., 0., .0825)
DEPTH = .095
TIP_Z = OFFSET[2] + DEPTH/2
N = 100
WEIGHTS = {
    'gen/config.yaml': '16aedbdc23441a1db818261b865f55bd71451d6224fc514615e0d1ab744b7dcb',
    'gen/epoch_736.pth': '8b55f31cdb8340a573b4df27b027c15cff326bd6debcb389bf631d2aaab7ac44',
    'dis/config.yaml': '43cf8ea0ade67d938040bde0df318b3f4c9c19e4f88d97052dc175df2c28c8e7',
    'dis/epoch_1056.pth': 'cbf3f3bdb2e4c03fca8486ed24de0e6a8a859e6bd22bce2f1434a610335abd3e',
}


def samplers(root, device):
    from hashlib import file_digest
    for path, digest in WEIGHTS.items():
        with (root/'release'/path).open('rb') as f:
            if file_digest(f, 'sha256').hexdigest() != digest:
                raise ValueError('checkpoint mismatch ' + path)
    os.environ['GRASPGENX_CHECKPOINT_DIR'] = str(root.resolve())
    # Custom boxes need no external URDF assets. Suppress upstream auto-clone.
    os.environ.setdefault('GRASPGENX_GRIPPER_CFG_DIR', str(root.resolve()))
    import torch
    from graspgenx.grasp_server import GraspGenXSampler, GraspGen
    from graspgenx.x_grippers import make_sweep_volume_gripper_info
    from graspgenx.utils.checkpoint_io import load_model_cfg
    torch.set_num_threads(1)
    logging.getLogger('graspgenx').setLevel(logging.WARNING)
    cfg = load_model_cfg(root/'release/gen', root/'release/dis',
                         'epoch_736.pth', 'epoch_1056.pth')
    net = GraspGen.from_config(cfg.diffusion, cfg.discriminator)
    net.load_state_dict(cfg.eval.gen_checkpoint, cfg.eval.dis_checkpoint)
    net.eval().to(device)
    result = {}
    for arm, width in GAP.items():
        hand = make_sweep_volume_gripper_info(
            (width, .028, DEPTH), OFFSET, (width/2, .028, DEPTH), OFFSET, name=arm)
        result[arm] = GraspGenXSampler(cfg, gripper_info=hand, model=net)
    return result


def nominal(obs, xyz, j):
    if obs is None:
        return []
    try:
        return plan_pair(obs, xyz, j)
    except ValueError as error:
        if str(error) not in ('outside vertical workspace', 'joint range'):
            raise
        return []


def observe(m, meta, seed, i):
    items, j = scenario(meta, seed, i)
    reset(m, items, j)
    points = scan(m, j, '1080p', half_zone=.405)
    xyz = cloud(points, '1080p', seed, i, stream=j)
    obs = perceive(items[j].name, items[j].goal, xyz)
    moves = nominal(obs, xyz, j)
    arm = moves[0].owners[j] if moves else ''
    return items[j], j, xyz, obs, arm


def fingerprint(xyz, arm):
    return sha256(xyz.tobytes()+arm.encode()).hexdigest()


def infer(xyz, arm, seed, name, i, device, *, models=None):
    import torch
    rng = int.from_bytes(sha256(f'{seed}/{name}/{i}'.encode()).digest()[:4], 'little')
    torch.manual_seed(rng)
    np.random.seed(rng)
    t = time.perf_counter()
    points = torch.as_tensor(xyz, device=device, dtype=torch.float32)
    if models is None:
        models = _samplers
    poses, scores, _ = models[arm].sample(points, num_grasps=N)
    poses, scores = poses.cpu().numpy(), scores.cpu().numpy()
    elapsed = time.perf_counter()-t
    if (poses.shape != (N, 4, 4) or scores.shape != (N,)
            or not np.isfinite(poses).all() or not np.isfinite(scores).all()):
        raise ValueError('invalid GraspGen-X output')
    return poses, scores, elapsed


def generate(job):
    from graspgenx._constants import MIN_OBJECT_POINT_COUNT
    meta, seed, start, stop, out, device, source_hand = job
    name = meta['name']
    asset = load(name)
    if asset[0] != meta:
        raise ValueError('asset mismatch')
    for i in range(start, stop):
        path = out/f'{name}-{i}.npz'
        world = model(asset, *scenario(meta, seed, i))
        _, _, xyz, _, arm = observe(world, meta, seed, i)
        if source_hand:
            arm = SIDES[i % 2]
        if arm not in SIDES or len(xyz) < MIN_OBJECT_POINT_COUNT:
            continue
        key = fingerprint(xyz, arm)
        if path.exists():
            with np.load(path) as saved:
                if str(saved['key']) != key or str(saved['device']) != device:
                    raise ValueError(f'stale proposals in {path}')
            continue
        poses, scores, elapsed = infer(xyz, arm, seed, name, i, device)
        tmp = path.with_suffix('.tmp.npz')
        np.savez(tmp, poses=poses, scores=scores, key=key, seconds=elapsed, device=device)
        tmp.replace(path)
        print(name, i, arm, round(elapsed, 3), flush=True)


def assets():
    data = json.loads((CACHE/'assets.json').read_text())
    if (data['source'] != PIN or data['parent'] != PARENT
            or len({m['name'] for m in data['assets']}) != 79):
        raise ValueError('rebuild the pinned Gazebo cache')
    return data['assets']


def main():
    global _samplers
    p = argparse.ArgumentParser()
    p.add_argument('--source-hand', action='store_true', help='propose single-hand grasps even if the original route was blocked or coordinated')
    p.add_argument('--only', nargs='+', help='limit to named assets')
    p.add_argument('--weights', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--seed', type=int, default=984211)
    p.add_argument('--cases', type=int, default=16)
    p.add_argument('--workers', type=int, default=1)
    p.add_argument('--device', choices=('cpu','cuda'), default='cpu')
    a = p.parse_args()
    if a.cases < 1 or a.workers < 1 or (a.device == 'cuda' and a.workers != 1):
        p.error('use positive counts and a single process on CUDA')
    a.out.mkdir(parents=True, exist_ok=True)
    models = assets()
    if a.only:
        models = [m for m in models if m['name'] in a.only]
        if len(models) != len(set(a.only)):
            p.error('unknown model name')
    _samplers = samplers(a.weights, a.device)
    jobs = [(meta, a.seed, i, min(i+2, a.cases), a.out, a.device, a.source_hand)
            for i in range(0, a.cases, 2) for meta in models]
    if a.workers == 1:
        for job in jobs:
            generate(job)
    else:
        # Linux CPU only. Share immutable parameters across single-threaded workers.
        with ProcessPoolExecutor(a.workers, mp_context=multiprocessing.get_context('fork')) as pool:
            list(pool.map(generate, jobs))


if __name__ == '__main__':
    main()
