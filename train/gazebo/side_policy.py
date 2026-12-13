"""Choose once from top, lateral and opposed transfers on an estimated scene."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np

from .bench import execute
from .ggx_proposals import nominal,observe
from .oracle import run_jobs
from .selection import register, refine, forecast_scene, SIDE_MODELS, ROUND_MODELS
from .side_bench import options, round_options
from .world import load,model,scenario

FRESH = 985369


def transfer(lib,m,j,item,moves):
    """Disqualify numerical failures and motions that lift without squeezing."""
    if not moves:
        return dict(outcome='rejected',collision='',lift=0,control='')
    try:
        result,op = [execute(lib,m,j,item,move) for move in moves]
    except RuntimeError as exc:
        if str(exc)!='bad trajectory':
            raise
        return dict(outcome='unstable_simulation',collision='',lift=0,control='')
    if op['lift'] or op['outcome']=='success':
        result['outcome'] = 'invalid_control'
    return dict(result,control=op['outcome'])


def choose_transfer(lib,obj,xyz,j,reference,*,include_round=False):
    """Use the same three forecast perturbations for all candidate families."""
    if obj is None:
        return None,'rejected',0
    rounded = include_round and obj.name in ROUND_MODELS
    if not rounded and obj.name not in SIDE_MODELS:
        return reference,'reference',0
    fit = register(obj.name,xyz)
    if fit is None:
        return None,'rejected',0
    fit = refine(obj,j,xyz,fit)
    shift = np.array([0.,.002])
    scenes = [forecast_scene(obj,j,fit,delta,mu) for delta,mu in
              [(np.zeros(2),.72),(shift,.45),(-shift,1.05)]]
    paths = [('reference',reference)] if reference else []
    generate = round_options if rounded else options
    for family,k,build in generate(obj,xyz,j):
        try:
            moves = build()
        except ValueError as e:
            if str(e) not in ('jaw span','outside workspace','joint range','wrist did not converge',
                              'singular direction','discontinuous wrist path','outside vertical workspace'):
                raise
            continue
        paths.append((family+'_'+str(k),moves))
    best,chosen,label = None,None,'rejected'
    for name,pair in paths:
        estimates = []
        for scene,item in scenes:
            r = transfer(lib,scene,j,item,pair)
            if r['collision'] or r['outcome'] in ('invalid_control','unstable_simulation'):
                break
            estimates.append(r)
        wins = [r for r in estimates if r['outcome']=='success']
        if len(estimates)!=3 or len(wins)<2:
            continue
        score = (len(wins),name=='reference',-max(r['error'] for r in wins))
        if best is None or score>best:
            best,chosen,label = score,pair,name
    return chosen,label,len(paths)


def trial(job,*,lib,include_round=False):
    seed,name,i = job
    asset = load(name)
    m = model(asset,*scenario(asset[0],seed,i%2))
    item,j,xyz,obs,_ = observe(m,asset[0],seed,i)
    ref = nominal(obs,xyz,j)
    selected,policy,count = choose_transfer(lib,obs[0] if obs else None,xyz,j,ref,
                                          include_round=include_round)
    previous = transfer(lib,m,j,item,ref)
    scored = previous if selected is ref else transfer(lib,m,j,item,selected)
    row = dict(name=name,scene=i,before=previous['outcome'],before_collision=previous['collision'],
               selected=policy,choices=count,outcome=scored['outcome'],lift=scored['lift'],
               collision=scored['collision'],control=scored['control'])
    return dict(seed=seed,name=name,scene=i,traces=[row])


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--work',type=Path,default=Path('local/side-policy'))
    p.add_argument('--workers',type=int,default=4)
    p.add_argument('--out',type=Path,default=Path('local/side-results'))
    a = p.parse_args()
    jobs = [(FRESH,n,i) for i in range(8) for n in sorted(SIDE_MODELS)]
    run_jobs(jobs,trial,a.work,a.workers)
    rows = []
    for seed,n,i in jobs:
        row, = json.loads((a.work/f'{seed}-{n}-{i}.json').read_text())['traces']
        if (row['name'],row['scene'])!=(n,i):
            raise ValueError('wrong scene')
        rows.append(row)
    a.out.mkdir(parents=True,exist_ok=True)
    with (a.out/'first-attempt.csv').open('w') as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    print(Counter(r['before'] for r in rows),Counter(r['outcome'] for r in rows))


if __name__=='__main__':
    main()
