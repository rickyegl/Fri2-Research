"""Audit a V4 report locally, using only the Python standard library."""
from hashlib import sha256
import json
import math
import sys
import zipfile


def check(condition, message):
    if not condition:
        raise ValueError(message)


def verify(read, revision, seed):
    report = json.loads(read('report.json'))
    check(report['source']==revision and report['seed']==seed and report['worlds']==500
          and report['mujoco']=='3.3.7' and report['dt']==.002 and report['multiple_contacts'],
          'unexpected job')
    cases = {}
    for label in ('reference','scheduled','shape_reference','integrated','open','shape_open'):
        raw = read(label+'.jsonl')
        stats = report['runs'][label]
        rows = list(map(json.loads,raw.splitlines()))
        check(len(rows)==1000 and sha256(raw).hexdigest()==stats['sha256'],'incomplete ledger')
        cases[label] = rows
        for i,r in enumerate(rows):
            check((r['seed'],r['scene'],r['arm'])==(seed,i//2,'LR'[i%2]),'wrong trial')
            check(r['world_steps']==rows[i^1]['world_steps'] and r['world_steps']>0,'invalid clock')
            if r['success']:
                check(r['outcome']=='success' and not r['collision'] and not r['premature_release']
                      and r['joint_violation_rad']<=.01 and r['stable_s']>=.25
                      and r['final_error_m']<=.035 and r['sustained_lift']
                      and r['min_carry_rise_m']>=.09 and r['bilateral_fraction']>=.9,'invalid placement')
        steps = sum(r['world_steps'] for r in rows[::2])
        ok = sum(r['success'] for r in rows)
        pairs = sum(x['success'] and y['success'] for x,y in zip(rows[::2],rows[1::2]))
        check(steps==stats['world_steps'] and stats['both']==pairs and ok==stats['overall']['successes']
              and math.isclose(60*ok/(.002*steps),stats['placements_per_sim_minute']),'incorrect score')
        print(label,ok,'/ 1000, both',pairs,'per minute',round(stats['placements_per_sim_minute'],3))
    for group in zip(*cases.values()):
        for key in ('name','size','kg','mu','xy','goal','error','yaw','yaw_error'):
            check(all(r[key]==group[0][key] for r in group),'unmatched case')
        for key in ('world_steps','grippers','strategy'):
            check(all(group[i][key]==group[1][key] for i in (3,4,5)),'unmatched grasp control')
    for label in ('open','shape_open'):
        check(not any(r['success'] or r['sustained_lift'] for r in cases[label]),
              'open-control placement or lift')
    for x,y in [('reference','scheduled'),('shape_reference','integrated'),('reference','integrated')]:
        diff = report['comparisons'][x+'_to_'+y]
        pairs = list(zip(cases[x],cases[y]))
        check(diff['gained']==sum(b['success'] and not a['success'] for a,b in pairs)
              and diff['lost']==sum(a['success'] and not b['success'] for a,b in pairs),
              'incorrect comparison')
        print(x,'to',y,diff['events'],'qualified',diff['qualified'])
    return report


if __name__=='__main__':
    path,revision,seed = sys.argv[1:]
    with zipfile.ZipFile(path) as archive:
        state = json.loads(archive.read('status.json'))
        check(state['complete'],state.get('error','job interrupted'))
        result = verify(archive.read,revision,int(seed))
        check(result['baseline_sha256'] is None and result['fast'],'expected the public V4 settings')
        if not all(c['qualified'] for c in result['comparisons'].values()):
            raise SystemExit('Audit completed. Strict regression gate failed. Keep diagnostics.')
