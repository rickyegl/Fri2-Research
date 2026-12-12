"""Run fixed-denominator paired grasp and open-jaw evaluations on Warp."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import importlib.metadata
import json
import multiprocessing
from pathlib import Path
import time
import warp as wp
from sim.benchmark import summarize
from .batch import Batch, STEPS, groups, setup


def chunk(task):
    seed, ids, opened = task
    batch = Batch(seed, ids, opened)
    seconds = batch.run()
    return list(batch.rows()), seconds


def report(out, seed, attempts, workers, device, opened, pool):
    count = attempts
    name = 'open' if opened else 'baseline'
    folder = out/name
    folder.mkdir(parents=True)
    start = time.perf_counter()
    chunks = []
    for group in groups(seed, count//2).values():
        size = 16 if device == 'cpu' else len(group)
        chunks.extend(group[i:i+size] for i in range(0, len(group), size))
    tasks = [(seed, ids, opened) for ids in sorted(chunks, key=len, reverse=True)]
    rows, times = [], []
    results = map(chunk, tasks) if pool is None else pool.map(chunk, tasks)
    with (folder/'partial.jsonl').open('x') as log:
        for batch, seconds in results:
            rows.extend(batch)
            times.append(seconds)
            for r in batch:
                log.write(json.dumps(r, allow_nan=False) + '\n')
            log.flush()
            print(name, len(rows), '/', count, 'attempts', flush=True)
    rows.sort(key=lambda r: (r['scene'], r['arm']))
    stats = summarize(rows, seed, count, opened)
    raw = ''.join(json.dumps(r, sort_keys=True, allow_nan=False)+'\n' for r in rows).encode()
    (folder/'trials.jsonl').write_bytes(raw)
    elapsed = time.perf_counter() - start
    steps = count//2 * STEPS
    stats.update(engine='MuJoCo Warp', workers=workers, device=device,
                 solver_tolerance=1e-6, solver_iteration_limit=40,
                 device_name=wp.get_device().name, batches=len(tasks),
                 versions={k:importlib.metadata.version(k) for k in ('mujoco-warp','warp-lang')},
                 trials_sha256=sha256(raw).hexdigest(), wall_seconds=elapsed,
                 world_steps=steps, end_to_end_sps=steps/elapsed,
                 replay_sps=steps/sum(times) if workers == 1 else None)
    (folder/'summary.json').write_text(json.dumps(stats, indent=2, allow_nan=False)+'\n')
    (folder/'partial.jsonl').unlink()
    print(name, stats['overall'], stats['end_to_end_sps'], flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seed', type=int, default=617034)
    p.add_argument('--attempts', type=int, default=1000)
    p.add_argument('--workers', type=int, default=1)
    p.add_argument('--device', choices=['cpu','cuda:0'], default='cuda:0')
    p.add_argument('--out', type=Path, required=True)
    args = p.parse_args()
    if args.workers < 1 or args.attempts < 2 or args.attempts % 2 or args.seed < 0:
        p.error('use a positive worker count, even attempts and nonnegative seed')
    if args.device != 'cpu' and args.workers != 1:
        p.error('CUDA uses one process')
    setup(args.device)
    args.out.mkdir(parents=True, exist_ok=False)
    pool = None
    if args.workers > 1:
        pool = ProcessPoolExecutor(args.workers, initializer=setup, initargs=('cpu',),
                                   mp_context=multiprocessing.get_context('spawn'))
    try:
        for opened in (False, True):
            report(**vars(args), opened=opened, pool=pool)
    finally:
        if pool:
            pool.shutdown(cancel_futures=True)


if __name__ == '__main__':
    main()
