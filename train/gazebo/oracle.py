"""Offline coverage only. Every counterfactual resets the same native scene."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
from functools import lru_cache, partial
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

from sim.scene import DT, SIDES
from train.v4.timing import CLOCK
from warpbench.native import PHASE, compile_trace
from .bench import execute
from .ggx_policy import TOOLS
from .ggx_proposals import N, fingerprint, observe
from .selection import candidate_pool, path_pair, refine, register, select
from .selector_report import read
from .world import load, model, scenario

RESULTS = Path('sim/results')
SUITE = 984211
TOOLS_SEED = 985073
IK_ERRORS = ('joint range','outside vertical workspace')


def proposals(cache,name,i,xyz,arm):
    with np.load(cache/f'{name}-{i}.npz') as z:
        poses,scores = z['poses'],z['scores']
        if (str(z['key'])!=fingerprint(xyz,arm) or poses.shape!=(N,4,4)
                or scores.shape!=(N,) or not np.isfinite(poses).all()
                or not np.isfinite(scores).all()):
            raise ValueError(f'wrong proposals {name} {i}')
        return poses,scores


def simulate(lib,m,j,item,moves,clock,*,tool=False,regulated=False,control_all=False):
    r = execute(lib,m,j,item,moves[0],feedback=tool,clock=clock,
                grip_mode='lift' if regulated else None)
    control = ''
    if control_all or r['outcome']=='success':
        op = execute(lib,m,j,item,moves[1],clock=clock)
        if op['lift'] or op['outcome']=='success':
            raise ValueError('invalid no-squeeze result')
        control = op['outcome']
    return r,control


def detail(name,i,stage,rank,moves,j,clock,r,control):
    return dict(name=name,scene=i,stage=stage,rank=rank,source=moves[0].strategy,
                hand=moves[0].owners[j],fast=int(clock is CLOCK),outcome=r['outcome'],
                lift=r['lift'],collision=r['collision'],control=control)


def tool_trial(job,*,lib,cache):
    seed,name,i,ref = job
    asset = load(name)
    m = model(asset,*scenario(asset[0],seed,i))
    item,j,xyz,obs,_ = observe(m,asset[0],seed,i)
    raw = proposals(cache,name,i,xyz,SIDES[j]) if seed==SUITE else (None,None)
    fit = refine(obs[0],j,xyz,register(name,xyz))
    pool,picks = candidate_pool(obs[0],xyz,j,fit,*raw)
    traces = []
    matched = ref['outcome']=='rejected'
    def test(p,rank,fast,stage):
        nonlocal matched
        try:
            moves = path_pair(obs[0],j,fit,p,fast)
        except ValueError as e:
            if str(e) in IK_ERRORS:
                return False
            raise
        clock = CLOCK if fast else PHASE
        r,control = simulate(lib,m,j,item,moves,clock,tool=True,regulated=seed==TOOLS_SEED,
                             control_all=stage=='shortlist')
        row = detail(name,i,stage,rank,moves,j,clock,r,control)
        traces.append(row)
        if stage=='shortlist' and all(str(row[k])==ref[k] for k in
                                      ('source','hand','outcome','lift','collision')):
            error = ref.get('error_m',ref.get('error'))
            if str(r['error'])==error and abs(float(ref['seconds'])-DT*(len(clock)+r['extra_steps']))<1e-7:
                matched = True
        return r['outcome']=='success'
    for fast in (True,False):
        for rank,p in enumerate(picks,1):
            test(p,rank,fast,'shortlist')
    if not matched:
        raise ValueError(f'cannot reproduce selected grasp {name} {i}')
    if not any(t['outcome']=='success' for t in traces):
        picked = {id(p) for p in picks}
        # A single verified placement settles coverage. Exhaust all paths on misses.
        for rank,p in enumerate(pool,1):
            if id(p) not in picked and any(test(p,rank,f,'unpruned') for f in (True,False)):
                break
    return dict(seed=seed,name=name,scene=i,baseline=ref['outcome'],
                pool=len(pool),traces=traces)


def run_jobs(jobs,fn,folder,workers):
    folder.mkdir(exist_ok=True,parents=True)
    with TemporaryDirectory() as tmp, ProcessPoolExecutor(workers) as pool:
        lib = compile_trace(tmp)
        futures = {}
        for job in jobs:
            seed,name,i = job[:3]
            path = folder/f'{seed}-{name}-{i}.json'
            if not path.exists():
                futures[pool.submit(fn,job,lib=lib)] = path
        errors = []
        for n,f in enumerate(as_completed(futures),1):
            if f.exception() is not None:
                errors.append(f.exception())
                print('Failed',futures[f],f.exception(),flush=True)
                continue
            result = f.result()
            path = futures[f]
            path.with_suffix('.part').write_text(json.dumps(result))
            path.with_suffix('.part').replace(path)
            rows = result['traces']
            print(n,len(futures),path.stem,len(rows),
                  sum(r['outcome']=='success' for r in rows),flush=True)
        if errors:
            raise ExceptionGroup('oracle failures',errors)


def tool_jobs():
    fresh = read(RESULTS/'grip-feedback/geonew')
    dev = read(RESULTS/'selector/seldev')
    return [(seed,name,i,refs[name,i,mode]) for seed,n,refs,mode in
            [(TOOLS_SEED,64,fresh,'lift'),(SUITE,16,dev,'grip')]
            for i in range(n) for name in sorted(TOOLS)]


def suite_jobs():
    base = read(RESULTS/'graspgenx/selective')
    return [(SUITE,n,i,r,base[n,i,'open']) for (n,i,mode),r in sorted(base.items())
            if n not in TOOLS and mode=='grip']


def alternatives(obs,xyz,j):
    """Existing Fri2 planner variants. No access to actual pose or friction."""
    from .bench import plan_pair, perceive, plan
    from train.v4.plan import Move, side_clamp
    obj = obs[0]
    for kind in ('fixed_angle','previous','baseline'):
        try:
            alt = perceive(obj.name,obj.goal,xyz,True) if kind=='baseline' and obj.name!='plate' else obs
            if alt is not None:
                yield kind,plan_pair(alt,xyz,j,**{kind:True})
        except ValueError as e:
            if str(e) not in IK_ERRORS:
                raise
    try:
        other = [plan(obs,1-j,k) for k in (False,True)]
        if other[0].owners[1-j] in SIDES:
            for move in other:
                move.owners = move.owners[::-1]
            yield 'cross',other
    except ValueError as e:
        if str(e) not in IK_ERRORS:
            raise
    owners = ('','LR') if j else ('LR','')
    variants = [(v,0.) for v in ('direct','extended','orthogonal','orthogonal_extended')]
    variants.extend(('extended',d) for d in (.012,-.012,.024,-.024))
    for variant,tangent in variants:
        try:
            yield f'{variant}_{tangent:g}',[
                Move(side_clamp(obj,k,variant=variant,tangent=tangent),owners,'clamp')
                for k in (False,True)]
        except ValueError as e:
            if str(e) not in IK_ERRORS:
                raise


@lru_cache(maxsize=2)
def suite_model(name,side):
    # Match bench.trials: compile once per side, then reset the scene before
    # every observation. Recompiling at a new pose can change contact settling.
    asset = load(name)
    return asset,model(asset,*scenario(asset[0],SUITE,side))


def other_trial(job,*,lib):
    from .ggx_proposals import nominal
    seed,name,i,ref,op = job
    asset,m = suite_model(name,i%2)
    item,j,xyz,obs,_ = observe(m,asset[0],seed,i)
    moves = nominal(obs,xyz,j)
    traces = []
    prior = []
    if moves:
        r,control = simulate(lib,m,j,item,moves,PHASE,control_all=True)
        if (any(str(r[k])!=ref[k] for k in ('outcome','lift','collision'))
                or control!=op['outcome'] or moves[0].strategy!=ref['strategy']):
            raise ValueError(f'reference mismatch {name} {i}')
        traces.append(detail(name,i,'reference',0,moves,j,PHASE,r,control))
        prior.append(moves[0].path)
    elif ref['strategy']!='blocked':
        raise ValueError(f'missing plan {name} {i}')
    if ref['outcome']!='success' and obs is not None:
        for rank,(variant,alt) in enumerate(alternatives(obs,xyz,j),1):
            if any(np.array_equal(alt[0].path,p) for p in prior):
                continue
            prior.append(alt[0].path)
            r,control = simulate(lib,m,j,item,alt,PHASE)
            row = detail(name,i,'alternate',rank,alt,j,PHASE,r,control)
            row['variant'] = variant
            traces.append(row)
    return dict(seed=seed,name=name,scene=i,baseline=ref['outcome'],traces=traces)


def neural_trial(job,*,lib,cache):
    from .ggx import feasible
    seed,name,i,ref,_ = job
    asset,m = suite_model(name,i%2)
    item,j,xyz,obs,_ = observe(m,asset[0],seed,i)
    traces = []
    if obs is not None and len(xyz)>=100:
        arm = SIDES[j]
        poses,scores = proposals(cache,name,i,xyz,arm)
        for moves,info in feasible(obs[0],xyz,j,arm,poses,scores):
            r,control = simulate(lib,m,j,item,moves,PHASE)
            traces.append(detail(name,i,'network',info['rank'],moves,j,PHASE,r,control))
            if r['outcome']=='success':
                break
    return dict(seed=seed,name=name,scene=i,baseline=ref['outcome'],traces=traces)


def forecast_trial(job,*,lib,cache):
    """Recover the admissible set before scoring. Only needed on prior misses."""
    from concurrent.futures import ThreadPoolExecutor
    seed,name,i,ref = job
    asset = load(name)
    m = model(asset,*scenario(asset[0],seed,i))
    item,j,xyz,obs,_ = observe(m,asset[0],seed,i)
    raw = proposals(cache,name,i,xyz,SIDES[j]) if seed==SUITE else ()
    audit = []
    with ThreadPoolExecutor(1) as pool:
        plan,_ = select(lib,pool,obs[0],xyz,j,*raw,forecast_log=audit)
    if plan:
        moves,clock = plan
        result,_ = simulate(lib,m,j,item,moves,clock,tool=True,regulated=seed==TOOLS_SEED)
        if (result['outcome']!=ref['outcome'] or str(result['error'])!=ref.get('error_m',ref.get('error'))
                or moves[0].owners[j]!=ref['hand']):
            raise ValueError(f'forecast replay mismatch {name} {i}')
    elif ref['outcome']!='rejected':
        raise ValueError('unexpected rejection')
    return dict(seed=seed,name=name,scene=i,baseline=ref['outcome'],forecasts=audit,traces=[])


def record(root,part,job):
    seed,name,i,ref = job[:4]
    data = json.loads((root/part/f'{seed}-{name}-{i}.json').read_text())
    if (data['seed'],data['name'],data['scene'],data['baseline'])!=(seed,name,i,ref['outcome']):
        raise ValueError(f'wrong checkpoint {seed} {name} {i}')
    return data


def coverage(baseline,traces,forecasts):
    """Nested ceilings. A baseline win already proves existence for every set."""
    won = baseline=='success'
    eligible = {(r['rank'],r['fast']) for r in forecasts if r['wins']>=2 and not r['collision']}
    successful = [t for t in traces if t['outcome']=='success']
    for t in successful:
        if t['collision'] or not t['lift'] or t['control'] in ('','success'):
            raise ValueError('invalid placement evidence')
    shortlist_wins = [t for t in successful if t['stage']=='shortlist']
    admitted = won or any((t['rank'],t['fast']) in eligible for t in shortlist_wins)
    short = won or bool(shortlist_wins)
    pool = short or any(t['stage']=='unpruned' for t in successful)
    alt = any(t['stage']=='alternate' for t in successful)
    neural = [t for t in successful if t['stage']=='network']
    if won and not successful:
        raise ValueError('missing baseline witness')
    return dict(placed=int(won),reranked=int(admitted),shortlist=int(short),
                pool=int(pool),alternate=int(alt),network=int(bool(neural)),
                expanded=int(pool or alt or bool(neural)),
                shortlist_trials=sum(t['stage']=='shortlist' for t in traces),
                shortlist_wins=len(shortlist_wins),
                neural_rank=neural[0]['rank'] if neural else '',
                trials=len(traces),controls=sum(bool(t['control']) for t in traces))


def collect(root,job):
    seed,name,i,ref = job[:4]
    tool = name in TOOLS
    data = record(root,'tools' if tool else 'reference',job)
    traces = data['traces']
    audit = []
    if ref['outcome']!='success':
        if tool:
            audit = record(root,'forecast',job)['forecasts']
        else:
            traces.extend(record(root,'projections',job)['traces'])
    by_key = {(a['rank'],a['fast']):a for a in audit}
    keys = set()
    for t in traces:
        key = t['stage'],t['rank'],t['fast']
        if key in keys or (t['name'],t['scene'])!=(name,i):
            raise ValueError(f'wrong or duplicate trial {name} {i} {key}')
        keys.add(key)
        if t['stage']=='shortlist' and key[1:] in by_key:
            info = by_key[key[1:]]
            t['forecast_wins'] = info['wins']
            t['forecast_collision'] = int(info['collision'])
    if any(('shortlist',*k) not in keys for k in by_key):
        raise ValueError('missing forecast path')
    return dict(name=name,scene=i,baseline=ref['outcome'],
                **coverage(ref['outcome'],traces,audit)),traces


def summarize(rows,expected,total):
    if len(rows)!=total or len({(r['name'],r['scene']) for r in rows})!=total:
        raise ValueError('incomplete suite')
    fields = ('placed','reranked','shortlist','pool','alternate','network',
              'expanded','shortlist_trials','shortlist_wins','trials','controls')
    counts = {k:sum(r[k] for r in rows) for k in fields}
    if counts['placed']!=expected:
        raise ValueError('wrong baseline')
    return dict(requests=len(rows),needed_95=(95*len(rows)+99)//100,**counts,
                both=sum(r['alternate'] and r['network'] for r in rows),
                unsolved=dict(sorted(Counter(r['name'] for r in rows if not r['expanded']).items())))


def export(root,out,seed):
    jobs = [j for j in tool_jobs() if j[0]==seed]
    if seed==SUITE:
        jobs.extend(suite_jobs())
    rows,log = [],[]
    for job in sorted(jobs):
        row,traces = collect(root,job)
        rows.append(row)
        log.extend(traces)
    summary = summarize(rows,963 if seed==SUITE else 114,1264 if seed==SUITE else 128)
    out.mkdir(exist_ok=True,parents=True)
    for name,values in [('requests',rows),('trials',log)]:
        with (out/(name+'.csv')).open('w') as stream:
            writer = csv.DictWriter(stream,fieldnames=list(dict.fromkeys(k for r in values for k in r)),
                                    lineterminator='\n')
            writer.writeheader()
            writer.writerows(values)
    result = dict(seed=seed,engine=mj.__version__,**summary)
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print(result,flush=True)


def generate(cache,weights,workers):
    """Seed-matched proposals only for tools and the remaining reference misses."""
    import multiprocessing
    from . import ggx_proposals as g
    cache.mkdir(parents=True,exist_ok=True)
    metadata = {m['name']:m for m in g.assets()}
    jobs = [(metadata[n],seed,i,i+1,cache,'cpu',True)
            for seed,n,i,ref,*_ in tool_jobs()+suite_jobs()
            if seed==SUITE and (n in TOOLS or ref['outcome']!='success')]
    g._samplers = g.samplers(weights,'cpu')
    with ProcessPoolExecutor(workers,mp_context=multiprocessing.get_context('fork')) as pool:
        list(pool.map(g.generate,jobs))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('stage',choices=['generate','tools','forecast','other','network','report'])
    p.add_argument('--weights',type=Path,default=Path('local/weights'))
    p.add_argument('--cache',type=Path,help='source-hand predictions for seed 984211')
    p.add_argument('--work',type=Path,default=Path('local/oracle'))
    p.add_argument('--workers',type=int,default=4)
    p.add_argument('--out',type=Path,default=Path('local/oracle-results'))
    a = p.parse_args()
    if a.workers<1 or (a.stage in ('generate','tools','forecast','network') and a.cache is None):
        p.error('use positive workers and supply proposal cache for neural inputs')
    if a.stage=='generate':
        generate(a.cache,a.weights,a.workers)
        return
    if a.stage=='report':
        export(a.work,a.out/'tools',TOOLS_SEED)
        export(a.work,a.out/'suite',SUITE)
        return
    jobs = tool_jobs() if a.stage in ('tools','forecast') else suite_jobs()
    if a.stage in ('network','forecast'):
        jobs = [job for job in jobs if job[3]['outcome']!='success']
    fn = dict(tools=tool_trial,forecast=forecast_trial,other=other_trial,network=neural_trial)[a.stage]
    folder = {'network':'projections','other':'reference'}.get(a.stage,a.stage)
    run_jobs(jobs,fn if a.stage=='other' else partial(fn,cache=a.cache),a.work/folder,a.workers)


if __name__=='__main__':
    main()
