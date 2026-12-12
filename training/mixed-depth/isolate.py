"""Diagnostic only. Replace one field on each missed V4 target with simulator truth."""
import csv
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

from sim.scene import SIDES, sample
from train.depth.bench import rollout
from train.depth.observe import observe
from train.v4.geometry import model
from warpbench.native import compile_trace

ROOT = Path(__file__).parent


def replay(lib,row):
    seed,i = int(row['seed']),int(row['scene'])
    j = SIDES.index(row['arm'])
    items = [sample(seed,i,s) for s in SIDES]
    m = model(items,True)
    obs = observe(m,items,seed,i,row['mode'])
    out = {k:row[k] for k in ('seed','scene','arm','name','mode','outcome')}
    for col,attrs in [('repeat',()),('center',('xy',)),('yaw',('yaw',)),
                      ('dimensions',('size',)),('all',('xy','yaw','size'))]:
        pair = obs.copy()
        pair[j] = replace(obs[j],**{k:getattr(items[j],k) for k in attrs})
        result = rollout(lib,m,items,pair,seed,i,'v4_revised',False)
        out[col] = result[j]['outcome']
    if out['repeat']!=out['outcome']:
        raise ValueError('replay diverged')
    return out


if __name__=='__main__':
    rows = []
    with TemporaryDirectory() as tmp:
        lib = compile_trace(tmp)
        for seed in (995000,996000):
            with (ROOT/f'{seed}.csv').open() as stream:
                for row in csv.DictReader(stream):
                    if (row['policy']=='v4_revised' and row['mode']!='prior'
                            and row['outcome']!='success'):
                        rows.append(replay(lib,row))
    with (ROOT/'isolate.csv').open('w') as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    for mode in ('1080p','720p'):
        selected = [r for r in rows if r['mode']==mode]
        print(mode,len(selected),{k:sum(r[k]=='success' for r in selected)
              for k in ('center','yaw','dimensions','all')})
