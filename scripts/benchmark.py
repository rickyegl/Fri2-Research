"""Reproducible synthetic workloads plus separately measured CPU latency."""
import argparse
from datetime import datetime, timezone
from hashlib import sha256
import json
from pathlib import Path
import platform
import subprocess
from time import perf_counter_ns

import numpy as np

from challenge.plan import ROOT, audit, solve
from challenge.run import Scripted, run
from homebot.control import transfer
from homebot.grasp import propose
from homebot.replay import Replay, fixture

SCHEMA = 1

def latency(fn, n):
    for _ in range(5):
        fn()
    samples = []
    for _ in range(n):
        start = perf_counter_ns()
        fn()
        samples.append((perf_counter_ns() - start) / 1e6)
    p50, p95 = np.percentile(samples, [50, 95])
    return dict(samples=n, p50_ms=round(float(p50), 4), p95_ms=round(float(p95), 4))


def benchmark(n=100):
    if n < 1:
        raise ValueError('sample count must be positive')
    raw = (ROOT / 'example.json').read_bytes()
    data = json.loads(raw)
    job, hands, cloud = fixture()

    def replay(fault='none'):
        io = Replay(job, cloud, fault)
        result = transfer(job, hands, io, clock=io.clock)
        return dict(ok=result['ok'], closed=result['closed'], halted=io.stopped,
                    last_stage=io.moves[-1] if io.moves else None, error=result['error'])

    cases = {k: replay(k) for k in ('none','stale','moved','blocked','slip','wrong')}
    courses = {}
    for limit in (1, 2):
        io = Scripted(data)
        log = run(data, io, demo=True, limit=limit, clock=lambda: io.t)
        courses[str(limit)] = dict(planned_s=log['estimated_s'], elapsed_s=log['elapsed_s'],
                                    stop=log.get('error'), **audit(log))
    times = {
        'propose': latency(lambda: propose(cloud, job.label, job.surface, hands, job.mass, .92), n),
        'replay': latency(replay, n),
        'plan_single': latency(lambda: solve(data, 1, True), n),
        'plan_paired': latency(lambda: solve(data, 2, True), n),
    }
    return dict(schema=SCHEMA, synthetic=True, workload_sha256=sha256(raw).hexdigest(),
                environment=dict(python=platform.python_version(),numpy=np.__version__,
                                 arch=platform.machine(),os=platform.system()),
                courses=courses, replay_cases=cases, cpu=times)


def render(r):
    source = r['source']
    lines = ['# Fri2 benchmark results', '',
             '**Synthetic fixtures only.** Course times come from a scripted clock. '
             'CPU latency is measured on the runner. No Xavier, physical robot or trained model was used.',
             '',f"Source [{source[:10]}](https://github.com/rickyegl/Fri2-Research/commit/{source}) · "
             + r['timestamp'] + ' · [JSON history](history)', '',
             '## Seven-minute course', '',
             '| Active arms per action | Planned seconds | Verified transfers | First-attempt transfers/min | Transfers/min | Clean transfers/min | Outcome |',
             '|---|---:|---:|---:|---:|---:|---|']
    for limit, c in r['courses'].items():
        outcome = 'Clean' if c['clean_complete'] else c['stop'] or 'Incomplete'
        lines.append(f"| {limit} | {c['planned_s']:.1f} | {c['correct_transfers']}/12 | "
                     f"{c['first_attempt_per_minute']:.3f} | {c['completed_per_minute']:.3f} | {c['clean_rate']:.3f} | {outcome} |")
    lines += ['', 'The single-arm limit allows either hand on the same rig. '
              'The first-attempt rate credits each verified transfer once and excludes recovered misses. '
              'A timeout or failed attempt makes the clean rate zero. The runner checks the deadline between actions.',
              '', '## CPU latency', '', '| Operation | Samples | Median (ms) | p95 (ms) |',
              '|---|---:|---:|---:|']
    for name, t in r['cpu'].items():
        lines.append(f"| {name} | {t['samples']} | {t['p50_ms']:.4f} | {t['p95_ms']:.4f} |")
    lines += ['', 'Repeated timings exclude five warmups. Shared runner speeds vary. '
              'Proposal timing starts with a point cloud. Replay includes scripted sensor and actuator responses.',
              '', '## Controller replay', '', '| Injected fault | Outcome | Last stage |',
              '|---|---|---|']
    for name, c in r['replay_cases'].items():
        outcome = 'Verified' if c['ok'] else c['error']
        lines.append(f"| {name} | {outcome} | {c['last_stage'] or 'Before motion'} |")
    return '\n'.join(lines)+'\n'


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--out',type=Path,default=Path('local/benchmark'))
    parser.add_argument('--samples',type=int,default=100)
    args=parser.parse_args()
    report=benchmark(args.samples)
    report['source']=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
    report['timestamp']=datetime.now(timezone.utc).isoformat(timespec='seconds')
    args.out.mkdir(exist_ok=True,parents=True)
    (args.out/'result.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    md=render(report)
    (args.out/'README.md').write_text(md)
    print(md)

if __name__=='__main__':
    main()
