"""Recompute counts and paired changes from the three trial ledgers."""
from collections import Counter, defaultdict
import csv
import json
import numpy as np
from sim.scene import DT

LABELS = {'legacy':'Original','v3':'V3 parallel','v4':'V4 original shapes',
          'v4_revised':'V4 revised shapes'}
EXPECTED = {617034:[678],995000:[786,899,1000],996000:[784,901,1000]}


def wins(r):
    return r['outcome']=='success'


def summarize(prior,rows):
    if not rows or len(prior)!=len(rows) or len(rows)%2:
        raise ValueError('unpaired data')
    keys = ('seed','scene','arm','name','policy')
    for a,b in zip(prior,rows):
        if any(a[k]!=b[k] for k in keys):
            raise ValueError('mismatched scene or target')
    pairs = list(zip(rows[::2],rows[1::2]))
    for a,b in pairs:
        if a['arm']!='L' or b['arm']!='R' or any(a[k]!=b[k] for k in ('seed','scene','ticks')):
            raise ValueError('invalid paired timing')
    seconds = sum(int(r['ticks']) for r,_ in pairs)*DT
    placed = sum(map(wins,rows))
    def count(k):
        return sum(int(r[k] or 0) for r in rows)
    s = dict(n=len(rows),placed=placed,lifts=count('lift'),collisions=count('hit'),
             both=sum(wins(a) and wins(b) for a,b in pairs),
             seconds=round(seconds,4),per_min=round(60*placed/seconds,3),
             gains=sum(wins(b) and not wins(a) for a,b in zip(prior,rows)),
             losses=sum(wins(a) and not wins(b) for a,b in zip(prior,rows)),
             outcomes=dict(Counter(r['outcome'] for r in rows)),
             open_placements=sum(r['open_outcome']=='success' for r in rows),open_lifts=count('open_lift'),
             controls=sum(bool(r['open_outcome']) for r in rows),
             suspect_successes=sum(wins(r) and r['open_lift']=='1' for r in rows))
    for col in ('center_mm','width_mm','height_mm'):
        errors = [abs(float(r[col])) for r in rows if r[col]]
        if errors:
            s[col] = np.round(np.percentile(errors,[50,95]),3).tolist()
    return s


def report(out):
    modes = ['prior','1080p','720p']
    groups = defaultdict(list)
    checks,summary,changes = {},{},[]
    for seed,expected in EXPECTED.items():
        with (out/f'{seed}.csv').open() as f:
            records = list(csv.DictReader(f))
        policies = ['legacy'] if seed==617034 else ['v3','v4','v4_revised']
        if not records or any(r['mode'] not in modes or r['policy'] not in policies
                              or int(r['seed'])!=seed for r in records):
            raise ValueError('wrong trial ledger')
        local = defaultdict(list)
        for r in records:
            key = r['policy'],r['mode']
            local[key].append(r)
            groups[key].append(r)
        checks[seed] = {}
        for policy,total in zip(policies,expected):
            prior = local[policy,'prior']
            if [int(r['scene']) for r in prior]!=[i//2 for i in range(len(prior))]:
                raise ValueError('missing or duplicate scene')
            checks[seed][policy] = {m:summarize(prior,local[policy,m]) for m in modes}
            if len(prior)==1000 and sum(map(wins,prior))!=total:
                raise ValueError('historical baseline mismatch')
    lines = ['# Mixed-object stereo sensitivity','',
             'Native MuJoCo simulations. Each depth run starts with one overhead frame, '
             'known object labels and perfect masks. The prior uses the historical pose noise '
             'and exact item dimensions. All rates exclude perception and planning latency.','',
             '| Controller | Observation | Placed | Held lift | Collision flags | Both placed | Placed/min | Gains | Losses |',
             '|---|---|---:|---:|---:|---:|---:|---:|---:|']
    objects = []
    for policy,label in LABELS.items():
        prior = groups[policy,'prior']
        summary[policy] = {}
        for mode in modes:
            rows = groups[policy,mode]
            s = summarize(prior,rows)
            summary[policy][mode] = s
            lines.append(f"| {label} | {mode} | {s['placed']}/{s['n']} | {s['lifts']} | {s['collisions']} | "
                         f"{s['both']}/{s['n']//2} | {s['per_min']:.2f} | {s['gains']} | {s['losses']} |")
            for a,b in zip(prior,rows):
                if wins(a)!=wins(b):
                    changes.append({**{k:b[k] for k in ('policy','mode','seed','scene','arm','name')},
                                    'prior':a['outcome'],'new':b['outcome']})
        for name in sorted({r['name'] for r in prior}):
            subset = [i for i,r in enumerate(prior) if r['name']==name]
            obj = dict(policy=policy,name=name,attempts=len(subset))
            for mode in modes:
                obj[mode] = sum(wins(groups[policy,mode][i]) for i in subset)
            objects.append(obj)
    lines += ['','Gains and losses compare the exact same targets against the prior for each controller. '
              'The original run uses seed 617034. V3 and both V4 runs pool seeds 995000 and 996000. '
              'Every scene contains two attempts. A shared carry counts once.','',
              '## V4 with revised shapes','',
              '| Object | Attempts | Prior | 1080p | 720p |','|---|---:|---:|---:|---:|']
    for obj in objects:
        if obj['policy']=='v4_revised':
            lines.append('| {name} | {attempts} | {prior} | {1080p} | {720p} |'.format(**obj))
    runs = [stats[m] for stats in summary.values() for m in modes[1:]]
    controls = sum(s['controls'] for s in runs)
    bad = sum(s['open_placements'] for s in runs)
    lifts = sum(s['open_lifts'] for s in runs)
    lines += ['',f'Grip disabled across {controls:,} attempts yielded {bad} placements and {lifts} sustained lifts.',
              '','## Open-jaw validation','',
              '| Controller | Mode | Controls | Open lifts | Open placements | Normal placements with open lift |',
              '|---|---|---:|---:|---:|---:|']
    for policy,label in LABELS.items():
        for mode in modes[1:]:
            s = summary[policy][mode]
            lines.append(f"| {label} | {mode} | {s['controls']} | {s['open_lifts']} | "
                         f"{s['open_placements']} | {s['suspect_successes']} |")
    if bad or lifts:
        lines += ['','**Validation failed.** The tables retain all raw outcomes. '
                  'An object can wedge between pads at maximum opening. '
                  'Check [the replay](control-replay.csv) before interpreting these as deliberate grasps.']
    lines += ['','[Methods](https://github.com/rickyegl/Fri2-Research/blob/main/docs/mixed-depth.md) · '
              '[Per-object scores](objects.csv) · [Changed outcomes](changes.csv) · [Summary](summary.json)','']
    (out/'README.md').write_text('\n'.join(lines))
    (out/'summary.json').write_text(json.dumps(dict(by_seed=checks,aggregate=summary),indent=2)+'\n')
    for name,data in [('objects',objects),('changes',changes)]:
        with (out/f'{name}.csv').open('w') as f:
            if data:
                writer = csv.DictWriter(f,fieldnames=list(data[0]),lineterminator='\n')
                writer.writeheader()
                writer.writerows(data)
    if bad or lifts or controls!=sum(s['n'] for s in runs):
        raise RuntimeError('open controls failed or incomplete')
