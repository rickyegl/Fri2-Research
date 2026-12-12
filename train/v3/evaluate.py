"""Select by arm and item on validation, then isolate solver and planning effects."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time

import numpy as np
from sim.benchmark import summarize
from sim.scene import SIDES
from train.grip.env import state, N, NAMES, contexts
from train.grip.evaluate import compare, differences, load, prune
from train.grip.fit import write
from warpbench.native import compile_trace
from .planner import MODES, run

VALIDATION = 973000
TEST = 981000
ZERO = np.zeros(N,dtype=int)


def collect(pool,lib,folder,label,seed,worlds,base,selection,multiple=True,opened=False):
    modes = [MODES[k] for k in selection]
    task = partial(run,lib,seed,base=base,modes=modes,multiple=multiple,opened=opened)
    start = time.monotonic()
    rows = [r for pair in pool.map(task,range(worlds),chunksize=5) for r in pair]
    summary = summarize(rows,seed,worlds*2,opened)
    raw = ''.join(json.dumps(r,sort_keys=True,allow_nan=False)+'\n' for r in rows).encode()
    summary.update(mode=label,multiple_contacts=multiple,wall_seconds=time.monotonic()-start,
                   trials_sha256=sha256(raw).hexdigest())
    (folder/(label+'.jsonl')).write_bytes(raw)
    write(folder/(label+'.json'),summary)
    print(label,summary['overall'],flush=True)
    return rows,summary


def choose(states,ref,proposals):
    """At least two validation gains and no new negative event in a context."""
    choice = ZERO.copy()
    best = np.ones(N,int)
    for code,rows in enumerate(proposals,1):
        if len(rows)!=len(ref) or len(states)!=len(ref):
            raise ValueError('incomplete validation')
        gains = np.zeros(N,int)
        reject = np.zeros(N,bool)
        for k,a,b in zip(states,ref,rows):
            reject[k] |= bool(differences(a,b))
            gains[k] += int(b['success'] and not a['success'])
        take = ~reject & (gains>best)
        best[take],choice[take] = gains[take],code
    return choice


def validate(pool,lib,folder,base,worlds):
    states = contexts(VALIDATION,worlds)
    def assess(label,codes):
        return collect(pool,lib,folder,'validation_'+label,VALIDATION,worlds,base,codes)[0]
    ref = assess('reference',ZERO)
    proposals = [assess(n,np.full(N,k)) for k,n in enumerate(MODES) if k]
    chosen = choose(states,ref,proposals)
    for attempt in range(N+1):
        rows = assess('combined_'+str(attempt),chosen)
        if not any(differences(a,b) for a,b in zip(ref,rows)):
            break
        reduced = prune(states,chosen,ref,rows)
        if np.array_equal(chosen,reduced):
            raise RuntimeError('unexpected change on reference trajectory')
        chosen = reduced
    else:
        raise RuntimeError('validation did not converge')
    selected = [{'item':n,'arm':s,'mode':MODES[chosen[state(s,n)]]}
                for n in NAMES for s in SIDES if chosen[state(s,n)]]
    print('Selected',selected,flush=True)
    return chosen,dict(seed=VALIDATION,worlds=worlds,selected=selected,
         reference=sum(r['success'] for r in ref),combined=sum(r['success'] for r in rows),
         proposals={n:sum(r['success'] for r in q) for n,q in zip(MODES[1:],proposals)})


def evaluate(folder,base_file,workers,worlds,seed):
    if seed in (VALIDATION,972000,970000) or worlds<60 or worlds%30:
        raise ValueError('use independent scenes and complete validation blocks')
    folder.mkdir(parents=True,exist_ok=False)
    base = load(base_file) if base_file else ZERO
    with TemporaryDirectory() as tmp, ProcessPoolExecutor(workers) as pool:
        lib = compile_trace(tmp)
        selection,info = validate(pool,lib,folder,base,worlds)
        info['base_sha256'] = sha256(base_file.read_bytes()).hexdigest() if base_file else None
        write(folder/'selection.json',info)
        def test(name,choices,multi=True,opened=False):
            return collect(pool,lib,folder,name,seed,500,base,choices,multi,opened)
        old,a = test('legacy',ZERO,False)
        ref,b = test('contact',ZERO)
        candidate,c = test('candidate',selection)
        negative,d = test('open',selection,True,True)
        solver_negative,e = test('contact_open',ZERO,True,True)
    for cases in zip(old,ref,candidate,negative,solver_negative):
        for key in ('scene','arm','name','xy','goal','kg','mu','size','error','yaw','yaw_error'):
            if any(r[key]!=cases[0][key] for r in cases):
                raise ValueError('unpaired scene')
    for label,x,y,o,s,t in [('physics',old,ref,solver_negative,a,b),
                            ('controller',ref,candidate,negative,b,c),
                            ('combined',old,candidate,negative,a,c)]:
        comp = compare(x,y,o,s,t)
        comp.update(open_lifts=sum(r['sustained_lift'] for r in o),
                    events=dict(Counter(k for r in comp['regressions'] for k in r[3])),
                    source=t['source'],sim_sha256=t['sim_sha256'],mujoco=t['mujoco'],
                    selection_sha256=sha256((folder/'selection.json').read_bytes()).hexdigest())
        write(folder/(label+'.json'),comp)
        print(label,comp['gained'],comp['lost'],comp['events'],flush=True)
    return comp


if __name__=='__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--base',type=Path)
    p.add_argument('--workers',type=int,default=2)
    p.add_argument('--out',required=True,type=Path)
    p.add_argument('--validation-worlds',type=int,default=900)
    p.add_argument('--seed',type=int,default=TEST)
    p.add_argument('--strict',action='store_true')
    a = p.parse_args()
    result = evaluate(a.out,a.base,a.workers,a.validation_worlds,a.seed)
    if a.strict and not result['improvement_without_regression']:
        raise SystemExit('Keep the prior reference. Review the per-case regressions.')
