"""Re-evaluate all changed requests and retain the frozen unchanged decisions."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
from .oracle import SUITE,RESULTS,tool_jobs,run_jobs
from .selector_report import read
from .ggx_policy import TOOLS
from .selection import SIDE_MODELS
from .side_policy import trial as side_trial
from .wide_bench import trial as wide_trial


def run(job,*,lib):
    if job[1] in TOOLS:
        return wide_trial(job,lib=lib)
    return side_trial(job,lib=lib)


def merge(work,out):
    reference = read(RESULTS/'graspgenx/selective')
    tools = read(RESULTS/'selector/seldev')
    result = []
    for (name,i,mode),ref in sorted(reference.items()):
        if mode!='grip':
            continue
        if name in TOOLS:
            ref = tools[name,i,mode]
        new = dict(name=name,scene=i,before=ref['outcome'],before_collision=ref['collision'],
                   selected='unchanged',outcome=ref['outcome'],collision=ref['collision'],lift=ref['lift'])
        if name in SIDE_MODELS | TOOLS:
            row, = json.loads((work/f'{SUITE}-{name}-{i}.json').read_text())['traces']
            # The reference ledger preserves the planning failure reason.
            # transfer() records a missing reference path as a rejection.
            expected = ('rejected' if name in SIDE_MODELS and ref['strategy']=='blocked'
                        and ref['outcome'] in ('unreachable','no_fit') else ref['outcome'])
            if (row['name'],row['scene'],row['before'])!=(name,i,expected):
                raise ValueError(f'wrong baseline {name} {i}')
            if name in SIDE_MODELS and row['before_collision']!=ref['collision']:
                raise ValueError(f'collision mismatch {name} {i}')
            if row['outcome']=='success' and (not row['control'] or row['control']=='success'):
                raise ValueError('missing control')
            new.update(selected=row.get('selected','wide'),outcome=row['outcome'],
                       collision=row['collision'],lift=row['lift'])
        result.append(new)
    counts = Counter(r['outcome'] for r in result)
    if len(result)!=1264 or sum(r['before']=='success' for r in result)!=963:
        raise ValueError('wrong suite')
    out.mkdir(parents=True,exist_ok=True)
    with (out/'suite.csv').open('w') as f:
        writer = csv.DictWriter(f,fieldnames=list(result[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(result)
    print(counts)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--work',type=Path,default=Path('local/lateral-suite'))
    p.add_argument('--workers',type=int,default=5)
    p.add_argument('--out',type=Path,default=Path('local/side-results'))
    a = p.parse_args()
    jobs = [(SUITE,n,i) for i in range(16) for n in sorted(SIDE_MODELS)]
    jobs += [j for j in tool_jobs() if j[0]==SUITE]
    run_jobs(jobs,run,a.work,a.workers)
    merge(a.work,a.out)


if __name__=='__main__':
    main()
