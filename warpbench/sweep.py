"""Synchronized steady-state throughput. Replicas here never count as unique evaluation cases."""
import argparse
import json
from pathlib import Path
from statistics import median
import time
from sim.benchmark import source
from .batch import Batch, STEPS, groups, setup

SIZES = (256, 512, 1024, 2048, 4096, 8192, 16384)


def measure(device, worlds, repeats, seed=617034):
    dev = setup(device)
    # Use up to 32 different can/box pairs including the known-good scene 2.
    ids = groups(seed, 500)['can', 'box'][:min(32, worlds)]
    start = time.perf_counter()
    batch = Batch(seed, ids, worlds=worlds)
    warm = batch.run()
    setup_time = time.perf_counter() - start
    elapsed, details = [], []
    for _ in range(repeats):
        elapsed.append(batch.run())
        ok, lifts, collisions, drops = 0, 0, 0, 0
        for row in batch.rows():
            ok += row['success']
            lifts += row['sustained_lift']
            collisions += bool(row['collision'])
            drops += row['premature_release']
        details.append(dict(success=ok, lifts=lifts, collisions=collisions, drops=drops))
    return dict(source=source(), device=str(dev), gpu=dev.name if dev.is_cuda else None,
                seed=seed, scene_bank=ids, worlds=worlds, steps_per_world=STEPS,
                measured_seconds=elapsed, setup_with_warmup_seconds=setup_time,
                warmup_seconds=warm, attempts_per_repeat=2*worlds, results=details,
                median_replay_sps=worlds*STEPS/median(elapsed),
                scope='repeated can/box worlds, synchronized controller + dynamics + scoring kernels')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--device', choices=['cpu','cuda:0'], default='cuda:0')
    p.add_argument('--worlds', type=int, required=True)
    p.add_argument('--repeats', type=int, default=3)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    if min(a.worlds, a.repeats) < 1:
        p.error('positive world and repeat counts required')
    result = measure(a.device, a.worlds, a.repeats)
    with a.out.open('x') as f:
        json.dump(result, f, indent=2, allow_nan=False)
    print(a.worlds, result['median_replay_sps'], result['results'])


if __name__ == '__main__':
    main()
