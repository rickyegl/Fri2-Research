"""Deterministic score tables from the exact trial CSV fields."""
from collections import Counter
import json
import numpy as np
from .shapes import PROFILES
from .depth import HEIGHT, BASE, MODES as CAMERAS


def stats(rows):
    out = dict(n=len(rows),placed=sum(r['outcome']=='success' for r in rows),
               lifted=sum(r['lift'] for r in rows),outcomes=dict(Counter(r['outcome'] for r in rows)))
    for key in ('center_mm','diameter_mm','rim_mm','relief_mm'):
        values = [abs(r[key]) for r in rows if r[key]!='']
        if values:
            med,p95 = np.percentile(values,[50,95])
            out[key] = dict(median_abs=round(float(med),3),p95_abs=round(float(p95),3))
    return out


def report(rows,args):
    modes = list(dict.fromkeys(r['mode'] for r in rows))
    groups = {m:[r for r in rows if r['mode']==m] for m in modes}
    def table(group):
        return {m:stats([r for r in rr if group(r)]) for m,rr in groups.items()}
    profiles = {p.name:table(lambda r:r['profile']==p.name) for p in PROFILES}
    real = table(lambda r:r['profile']!='proxy')
    out = dict(seed=args.seed,cases=args.cases,camera_height_m=HEIGHT,baseline_m=BASE,
               width_height_focal_px=CAMERAS,profiles=profiles,excluding_proxy=real,
               all_modes=table(lambda r:True))
    lines = ['# Plate and depth benchmark','',
             'Native MuJoCo 3.3.7 on CPU. Synthetic geometry and disparity errors. '
             'No physical ZED 2, learned detector, robot or Jetson measurement.','',
             f'Each cell counts successful transfers in {args.cases} matched trials. '
             f'Seed {args.seed}. The proxy is excluded from the aggregate below.','',
             '| Profile | '+' | '.join(modes)+' |','|---|'+'---:|'*len(modes)]
    for name,cells in profiles.items():
        lines.append('| '+name+' | '+' | '.join(str(cells[m]['placed']) for m in modes)+' |')
    lines += ['','## Seven new profiles','',
              '| Mode | Placed | Sustained lift | Outcomes |','|---|---:|---:|---|']
    for m,c in real.items():
        counts = ', '.join(f'{v} {k}' for k,v in sorted(c['outcomes'].items()))
        lines.append(f"| {m} | {c['placed']}/{c['n']} | {c['lifted']} | {counts} |")
    lines += ['','### Absolute error in mm, median / 95th percentile','',
              '| Depth | Center | Diameter | Rim above table | Rim above well |','|---|---:|---:|---:|---:|']
    for m in ('720p','1080p','damaged'):
        cells = [real[m].get(k) for k in ('center_mm','diameter_mm','rim_mm','relief_mm')]
        lines.append('| '+m+' | '+' | '.join(
            f"{c['median_abs']:.2f} / {c['p95_abs']:.2f}" if c else 'missing' for c in cells)+' |')
    lines += ['','### Paired placement changes on the seven new profiles','']
    out['pairs'] = {}
    for a,b in [('exact','1080p'),('720p','1080p'),('1080p','damaged'),('1080p','adaptive'),
                ('1080p','inset4'),('1080p','inset8')]:
        def wins(m):
            return {(r['profile'],r['scene']) for r in groups[m]
                    if r['outcome']=='success' and r['profile']!='proxy'}
        x,y = wins(a),wins(b)
        out['pairs'][a+'->'+b] = dict(gained=len(y-x),lost=len(x-y))
        lines.append(f'- {a} to {b} gained {len(y-x)} and lost {len(x-y)}.')
    lines += ['','Exact uses true center and diameter. The first four modes use a fixed tip height. '
              'Damaged removes edge data at 1080p. Adaptive sets tip height from the 1080p estimate. '
              'Inset4 and inset8 shift both pinches 4 or 8 mm inward at 1080p with the original tip height. '
              'Open controls keep both grippers commanded open. Errors include fitted scenes only.','',
              '[Methods and reproduction](https://github.com/rickyegl/Fri2-Research/blob/main/docs/plates.md) · '
              '[Summary](summary.json) · [Trial data](trials.csv)','']
    (args.out/'README.md').write_text('\n'.join(lines))
    (args.out/'summary.json').write_text(json.dumps(out,indent=2,sort_keys=True)+'\n')
