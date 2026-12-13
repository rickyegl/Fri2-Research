"""Check whether wider analytical shortlists add admissible tool grasps."""
import argparse
import csv
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from train.v4.timing import CLOCK
from warpbench.native import PHASE
from .ggx_proposals import observe
from .oracle import TOOLS_SEED, detail, record, run_jobs, simulate, tool_jobs
from .selection import candidate_pool, path_pair, refine, register, select
from .world import load, model, scenario

LIMIT = 12


def widen(job,*,lib):
    seed,name,i,ref = job
    asset = load(name)
    m = model(asset,*scenario(asset[0],seed,i))
    item,j,xyz,obs,_ = observe(m,asset[0],seed,i)
    fit = refine(obs[0],j,xyz,register(name,xyz))
    _,picks = candidate_pool(obs[0],xyz,j,fit,None,None,LIMIT)
    audit = []
    with ThreadPoolExecutor(1) as pool:
        select(lib,pool,obs[0],xyz,j,limit=LIMIT,forecast_log=audit)
    rows = []
    for a in audit:
        if a['wins']<2 or a['collision']:
            continue
        fast,rank = a['fast'],a['rank']
        moves = path_pair(obs[0],j,fit,picks[rank-1],fast)
        clock = CLOCK if fast else PHASE
        r,control = simulate(lib,m,j,item,moves,clock,tool=True,regulated=True,control_all=True)
        row = detail(name,i,'wide',rank,moves,j,clock,r,control)
        row['forecast_wins'] = a['wins']
        rows.append(row)
    return dict(seed=seed,name=name,scene=i,baseline=ref['outcome'],traces=rows)


def summary(jobs,rows):
    missed = {(j[1],j[2]) for j in jobs}
    if len(missed)!=14:
        raise ValueError('wrong tool split')
    wins = {}
    for r in rows:
        key = r['name'],r['scene']
        if (key not in missed or r['forecast_wins']<2 or not 1<=r['rank']<=LIMIT
                or r['control'] in ('','success')):
            raise ValueError('bad wide trial')
        if r['outcome']=='success':
            if not r['lift'] or r['collision']:
                raise ValueError('invalid wide win')
            wins[key] = min(wins.get(key,LIMIT),r['rank'])
    return dict(seed=TOOLS_SEED,slots=LIMIT,retained=114,misses=len(missed),
                trials=len(rows),recoverable=len(wins),combined=114+len(wins),
                missing=sorted(missed-set(wins)),
                recovered_by_rank={n:sum(r<=n for r in wins.values()) for n in range(1,LIMIT+1)})


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--work',type=Path,default=Path('local/oracle'))
    p.add_argument('--workers',type=int,default=2)
    p.add_argument('--out',type=Path,default=Path('local/oracle-results/tools'))
    a = p.parse_args()
    jobs = [x for x in tool_jobs() if x[0]==TOOLS_SEED and x[3]['outcome']!='success']
    run_jobs(jobs,widen,a.work/'wide',a.workers)
    rows = [r for job in jobs for r in record(a.work,'wide',job)['traces']]
    a.out.mkdir(exist_ok=True,parents=True)
    with (a.out/'wide.csv').open('w') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    result = summary(jobs,rows)
    (a.out/'wide.json').write_text(json.dumps(result,indent=2)+'\n')
    print(result)


if __name__=='__main__':
    main()
