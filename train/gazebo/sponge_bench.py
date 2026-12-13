"""Separate the contact backend from the effect of gentler closure on the sponge."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import csv
from functools import partial
from pathlib import Path
from tempfile import TemporaryDirectory

from warpbench.native import compile_trace
from .contact_audit import FRESH, HARD, SUITE, scene
from .ggx_proposals import observe
from .side_bench import gentle
from .side_policy import transfer
from .world import reset, scenario


def trial(job,lib):
    seed,i = job
    name = HARD[2]
    meta,m = scene(name,i%2,0,0)
    item,j,xyz,obs,_ = observe(m,meta,seed,i)
    moves = gentle(obs[0],j,.001) if obs else None
    items,_ = scenario(meta,seed,i)
    rows = []
    for legacy in (0,1):
        _,m = scene(name,j,legacy,0)
        reset(m,items,j)
        r = transfer(lib,m,j,item,moves)
        rows.append(dict(seed=seed,name=name,scene=i,legacy=legacy,outcome=r['outcome'],
                         collision=r['collision'],lift=r['lift'],control=r['control']))
    return rows


if __name__=='__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--out',type=Path,default=Path('local/contact-report'))
    a = p.parse_args()
    jobs = [(seed,i) for seed in (SUITE,FRESH) for i in range(16)]
    with TemporaryDirectory() as tmp, ProcessPoolExecutor(2) as pool:
        run = partial(trial,lib=compile_trace(tmp))
        rows = [r for batch in pool.map(run,jobs) for r in batch]
    a.out.mkdir(exist_ok=True,parents=True)
    with (a.out/'sponge.csv').open('w') as f:
        w = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
    print(Counter((r['seed'],r['legacy'],r['outcome']) for r in rows))
