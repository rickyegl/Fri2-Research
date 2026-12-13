"""Audit the paired tool benchmark against the frozen 1,264-request ledger."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

from sim.trial import CYCLE
from .ggx_policy import TOOLS


def read(folder):
    rows = {}
    with (folder/'trials.csv').open() as stream:
        for r in csv.DictReader(stream):
            key = r['name'], int(r['scene']), r['mode']
            if key in rows:
                raise ValueError(f'duplicate {key}')
            rows[key] = r
    return rows


def compare(ref, new, prefix):
    for field in ('outcome','lift','collision'):
        if ref[field]!=new[prefix+field]:
            raise ValueError(f"reference mismatch {ref['name']} {ref['scene']} {field}")


def audit(original, rerun, experiment):
    frozen = read(original)
    check = read(rerun)
    changed = read(experiment)
    summary = json.loads((experiment/'summary.json').read_text())
    if summary['seed']!=984211 or summary['cases']!=16 or summary['engine']!='3.3.7':
        raise ValueError('wrong evaluation split or engine')
    names = {k[0] for k in frozen}
    expected = {(n,i,mode) for n in names for i in range(16) for mode in ('grip','open')}
    if (len(names)!=79 or set(frozen)!=expected or set(check)!=expected
            or set(changed)!={k for k in expected if k[0] in TOOLS}):
        raise ValueError('incomplete ledger')
    rows = []
    for key,ref in frozen.items():
        if key in changed:
            row = changed[key]
            compare(ref,row,'ref_')
        else:
            row = check[key]
            compare(ref,row,'')
        if key[2]=='open' and (int(row['lift']) or row['outcome']=='success'):
            raise ValueError('no-squeeze failure')
        if key[2]=='grip':
            rows.append((ref,row))
    baseline = Counter(a['outcome'] for a,b in rows)
    outcomes = Counter(b['outcome'] for a,b in rows)
    if baseline['success']!=943:
        raise ValueError('unexpected baseline')
    planning = sum(float(r.get('planning_s',0)) for _,r in rows)
    inference = sum(float(r.get('inference_s',0)) for _,r in rows)
    motion = sum(float(r.get('seconds',CYCLE)) for _,r in rows)
    successes = outcomes['success']
    return dict(requests=len(rows),reference=dict(baseline),candidate=dict(outcomes),
                gained=sum(a['outcome']!='success' and b['outcome']=='success' for a,b in rows),
                lost=sum(a['outcome']=='success' and b['outcome']!='success' for a,b in rows),
                sustained_lifts=sum(int(r['lift']) for _,r in rows),
                open_lifts=0,open_placements=0,simulated_seconds=round(motion,5),
                planning_seconds=planning,model_seconds=inference,
                per_sim_min=60*successes/motion,
                estimated_serial_per_min=60*successes/(motion+planning+inference))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--original',type=Path,default=Path('sim/results/graspgenx/selective'))
    p.add_argument('--rerun',type=Path,required=True)
    p.add_argument('--experiment',type=Path,required=True)
    a = p.parse_args()
    summary = audit(a.original,a.rerun,a.experiment)
    (a.experiment/'suite.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(summary)


if __name__=='__main__':
    main()
