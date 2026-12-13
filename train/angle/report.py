"""Paired outcomes, angle errors and control audit for the revised V4 experiment."""
from collections import Counter
import csv
import json
import numpy as np
from sim.scene import DT
from .bench import SEEDS, SETTLE_SEEDS, MODES


def stats(rows):
    def count(k):
        return sum(int(r[k]) for r in rows)
    ok = sum(r['outcome']=='success' for r in rows)
    ticks = sum(int(r['ticks']) for r in rows[::2])
    angles = {}
    for name in ('lemon','red_bellpepper','yellow_bellpepper','peach','apple'):
        err = [float(r['yaw_deg']) for r in rows if r['name']==name and r['yaw_deg']]
        if err:
            angles[name] = np.round(np.percentile(err,[50,95]),3).tolist()
    return dict(n=len(rows),placed=ok,lift=count('lift'),collisions=count('hit'),
                early=count('touch'),drops=count('drop'),ticks=ticks,
                per_minute=60*ok/(ticks*DT),angle_median_p95=angles,
                open_lifts=count('open_lift'),open_placed=sum(r['open_outcome']=='success' for r in rows),
                outcomes=dict(Counter(r['outcome'] for r in rows)),
                routes=dict(Counter(r['strategy'] for r in rows)))


def compare(old,new):
    if len(old)!=len(new) or len(old)%2 or not old:
        raise ValueError('incomplete pair')
    events = []
    gains = []
    for i,(a,b) in enumerate(zip(old,new)):
        if any(a[k]!=b[k] for k in ('seed','scene','arm','name','mode')):
            raise ValueError('mismatched pair')
        if b['arm']!='LR'[i%2] or any(i%2 and r['ticks']!=s[i-1]['ticks']
                                      for r,s in ((a,old),(b,new))):
            raise ValueError('bad scene ordering or timing')
        key = [b['seed'],b['scene'],b['arm'],b['name']]
        if b['outcome']=='success' and a['outcome']!='success':
            gains.append(key)
        if a['outcome']=='success' and b['outcome']!='success':
            events.append(key+['lost placement'])
        if a['lift']=='1' and b['lift']=='0':
            events.append(key+['lost lift'])
        for k in ('hit','touch','drop'):
            if a[k]=='0' and b[k]=='1':
                events.append(key+[k])
    ref,fit = stats(old),stats(new)
    cleared = (fit['open_lifts']==fit['open_placed']==0 and not events
               and fit['per_minute']>=ref['per_minute'] and fit['placed']==len(new)
               and all(r['open_outcome'] and r['open_outcome']!='no_fit' for r in new))
    return dict(previous=ref,fitted=fit,gains=gains,regressions=events,passed=cleared)


def report(out,scenes,*,settle=False):
    seeds_used = SETTLE_SEEDS if settle else SEEDS
    runs = {}
    for seed in seeds_used:
        with (out/f'{seed}.csv').open() as stream:
            data = list(csv.DictReader(stream))
        if len(data)!=8*scenes:
            raise ValueError('missing data')
        for mode in MODES:
            groups = []
            for policy in ('previous','fitted'):
                rows = [r for r in data if r['policy']==policy and r['mode']==mode]
                if len(rows)!=2*scenes or any(int(r['seed'])!=seed or int(r['scene'])!=i//2
                                             for i,r in enumerate(rows)):
                    raise ValueError('incorrect scene or sample size')
                groups.append(rows)
            runs[seed,mode] = groups
    output = {}
    lines = ['# Stereo angle and jaw-clearance benchmark','',
             'Native CPU MuJoCo, revised V4 shapes and two xArm 6 proxies. '
             'Single simulated stereo frame per scene. Known labels and perfect masks. '
             'Rates use simulated movement time. Camera and planning latency are excluded.','',
             '| Scenes | Depth | Before | Fitted | Before/min | Fitted/min | Open lifts before → after | Open placements before → after | New adverse events | Pass |',
             '|---|---|---:|---:|---:|---:|---:|---:|---:|---|']
    if settle:
        lines[0] = '# Stereo fitting with standard final rest after serial fruit transfers'
    cohorts = [('Replay',seeds_used[:2]),('Development',seeds_used[2:-1]),('Fresh',seeds_used[-1:])]
    for key,seeds in cohorts+[(str(s),[s]) for s in seeds_used]:
        output[key] = {}
        for mode in MODES:
            a,b = [[r for seed in seeds for r in runs[seed,mode][j]] for j in (0,1)]
            c = compare(a,b)
            output[key][mode] = c
            x,y = c['previous'],c['fitted']
            lines.append(f"| {key} | {mode} | {x['placed']}/{len(a)} | {y['placed']}/{len(b)} | "
                         f"{x['per_minute']:.3f} | {y['per_minute']:.3f} | "
                         f"{x['open_lifts']} → {y['open_lifts']} | {x['open_placed']} → {y['open_placed']} | "
                         f"{len(c['regressions'])} | {'yes' if c['passed'] else 'no'} |")
    note = ('Seed 999000 informed the final rest change. ' if settle else '')
    lines += ['','The replay pools 995000 and 996000. 997000 and 998000 informed the follow-up changes. '
              +note+f'Fresh seed {seeds_used[-1]} uses the same catalog with new scene draws. '
              'Rows by seed repeat those totals in detail. The same scenes run at both resolutions.','',
              '## Median absolute yaw error in degrees','',
              '| Scenes | Depth | Object | Before | Fitted |','|---|---|---|---:|---:|']
    for key in ('Replay','Fresh'):
        for mode,c in output[key].items():
            for name,values in c['previous']['angle_median_p95'].items():
                after = c['fitted']['angle_median_p95'][name][0]
                lines.append(f'| {key} | {mode} | {name} | {values[0]:.2f} | {after:.2f} |')
    lines += ['','Yaw error uses the nearest equivalent parallel-jaw direction modulo 180°. '
              'A passing row requires all placements, no new adverse events, no open lifts or placements, '
              'and at least the previous simulated rate. The run checks each individual seed and mode.','',
              '[Methods](https://github.com/rickyegl/Fri2-Research/blob/main/docs/angle.md) · '
              '[Detailed counts and changed attempts](summary.json) · '
              ' · '.join(f'[{s}]({s}.csv)' for s in seeds_used),'']
    (out/'summary.json').write_text(json.dumps(output,indent=2)+'\n')
    (out/'README.md').write_text('\n'.join(lines))
    return all(result['passed'] for g in output.values() for result in g.values())
