"""Audit the paired ledgers and combine coverage by request, never by attempt."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path


def read(path, count, *, candidates=False):
    with path.open() as f:
        rows = list(csv.DictReader(f))
    fields = ('name','scene','family','index') if candidates else ('name','scene')
    if len(rows)!=count or len({tuple(r[k] for k in fields) for r in rows})!=count:
        raise ValueError(f'incomplete or duplicate requests in {path}')
    for r in rows:
        if r.get('outcome')=='success':
            if r['collision'] or r['lift']!='1' or r.get('control','no_lift') not in ('no_lift','collision'):
                raise ValueError(f'invalid placement in {path}: {r}')
    return rows


def paired(rows):
    return dict(requests=len(rows),before=sum(r['before']=='success' for r in rows),
                placed=sum(r['outcome']=='success' for r in rows),
                gained=sum(r['before']!='success' and r['outcome']=='success' for r in rows),
                lost=sum(r['before']=='success' and r['outcome']!='success' for r in rows),
                before_collisions=sum(bool(r['before_collision']) for r in rows),
                collisions=sum(bool(r['collision']) for r in rows),
                outcomes=Counter(r['outcome'] for r in rows))


def key(r):
    return r['name'],int(r['scene'])


def report(out,oracle):
    suite = read(out/'suite.csv',1264)
    fresh = read(out/'first-attempt.csv',48)
    passive = read(out/'passive.csv',96)
    side = read(out/'side.csv',960,candidates=True)
    prior = {key(r):r for r in read(oracle,1264)}
    baseline = {key(r):r['before'] for r in suite}
    if baseline!={k:r['baseline'] for k,r in prior.items()}:
        raise ValueError('different reference requests')
    if not {key(r) for r in side}<=prior.keys():
        raise ValueError('unmatched candidate')
    old = {k for k,r in prior.items() if r['expanded']=='1'}
    added = {key(r) for r in side if r['outcome']=='success'}
    chosen = {key(r) for r in suite if r['outcome']=='success'}
    covered = old | added | chosen
    changed = [r for r in suite if r['selected']!='unchanged']
    if len(changed)!=128 or any(r['before']!=r['outcome'] or r['before_collision']!=r['collision']
                                for r in suite if r['selected']=='unchanged'):
        raise ValueError('changed request outside evaluation')
    summary = dict(suite=paired(suite),changed=paired(changed),fresh=paired(fresh),
                   changed_by_model={n:paired([r for r in changed if r['name']==n])
                                     for n in sorted({r['name'] for r in changed})},
                   diagnostic=Counter(r['outcome'] for r in side),
                   coverage=dict(before=len(old),after=len(covered),missing=len(prior)-len(covered),
                                 gained=Counter(n for n,i in covered-old)),
                   passive_stable={n:sum(int(r['stable']) for r in passive if r['name']==n)
                                   for n in sorted({r['name'] for r in passive})})
    for seed,n in [(985073,128),(985311,64)]:
        rows = read(out/f'wide-{seed}.csv',n)
        summary[str(seed)] = dict(paired(rows),mean_planning_s=round(sum(float(r['planning_s'])
                                                                    for r in rows)/n,3))
    with (out/'coverage.csv').open('w') as f:
        writer = csv.writer(f,lineterminator='\n')
        writer.writerow(['name','scene','previous','lateral_pool','first_attempt','combined'])
        for k in sorted(prior):
            writer.writerow([*k,int(k in old),int(k in added),int(k in chosen),int(k in covered)])
    (out/'summary.json').write_text(json.dumps(summary,indent=2,sort_keys=True)+'\n')
    return summary


if __name__=='__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--out',type=Path,default=Path('local/side-results'))
    p.add_argument('--oracle',type=Path,default=Path('sim/results/oracle/suite/requests.csv'))
    a = p.parse_args()
    print(report(a.out,a.oracle))
