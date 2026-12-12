"""Compare all 1,000 paired decisions to the frozen v1 ledger, including misses."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

from sim.benchmark import summarize
from sim.scene import SIDES, sample
from sim.trial import SCORE, CYCLE
from sim.scene import DT

HERE = Path(__file__).parent
ORIGINAL = HERE.parent/'sim/results/617034'
KEYS = ['success', 'sustained_lift', 'collision', 'premature_release', 'early_touch']


def read(folder, mode):
    s = json.loads((folder/'summary.json').read_text())
    raw = (folder/'trials.jsonl').read_bytes()
    if s['trials_sha256'] != sha256(raw).hexdigest() or s['mode'] != mode:
        raise ValueError('incorrect ledger or mode')
    rows = [json.loads(line) for line in raw.splitlines()]
    computed = summarize(rows, 617034, 1000, mode == 'open_control')
    for key, value in computed.items():
        if key not in ('engine','source','mujoco','numpy') and value != s[key]:
            raise ValueError('mismatch in '+key)
    for i, r in enumerate(rows):
        expected = sample(617034, i//2, SIDES[i%2]).record()
        if any(r[k] != x for k,x in json.loads(json.dumps(expected)).items()):
            raise ValueError('changed input at attempt '+str(i))
        if r['success'] != (r['outcome']=='success'):
            raise ValueError('contradictory success')
        if r['success'] and (r['collision'] or r['premature_release'] or not r['sustained_lift']
                or r['min_carry_rise_m'] < SCORE['lift_m'] or r['bilateral_fraction'] < SCORE['min_bilateral']
                or r['final_error_m'] > SCORE['target_m'] or r['stable_s'] < SCORE['rest_s']
                or r['joint_violation_rad'] > 0.01):
            raise ValueError('invalid placement')
    return s, rows


def signature(rows):
    return {k: ''.join('1' if r[k] else '0' for r in rows) for k in KEYS}


def freeze(folder):
    """Rebuild the compact reference only from the originally published JSONL."""
    result = {}
    for file, mode, path in [('baseline','baseline','baseline'), ('open-control','open_control','open')]:
        info = json.loads((ORIGINAL/(file+'.json')).read_text())
        s, rows = read(folder/path, mode)
        if s['trials_sha256'] != info['trials_sha256']:
            raise ValueError('wrong source ledger')
        result[mode] = signature(rows)
    return result


def compare(folder):
    ref = json.loads((ORIGINAL/'baseline.json').read_text())
    frozen = json.loads((HERE/'decisions.json').read_text())
    s, rows = read(folder/'baseline', 'baseline')
    control, opened = read(folder/'open', 'open_control')
    if s['sim_sha256'] != ref['sim_sha256'] or s['thresholds'] != ref['thresholds']:
        raise ValueError('reference source or scoring rules changed')
    for field in ('source','engine','device','device_name','versions','mujoco','numpy','workers'):
        if s.get(field) != control.get(field):
            raise ValueError('inconsistent control ' + field)
    changes = {}
    for mode, records in [('baseline', rows), ('open_control', opened)]:
        flags = signature(records)
        for key in KEYS:
            old, new = frozen[mode][key], flags[key]
            if len(old) != len(new) or set(old)-set('01'):
                raise ValueError('bad frozen baseline')
            for direction, bit in [('added', '1'), ('lost', '0')]:
                changes[f'{mode}_{key}_{direction}'] = [
                    [r['scene'], r['arm'], r['name']] for r, a, b in zip(records, old, new)
                    if a != b and b == bit]
    bad = [k for k,v in changes.items() if v and (k.endswith(('_collision_added',
           '_premature_release_added', '_early_touch_added')) or k in (
           'baseline_success_lost','baseline_sustained_lift_lost','open_control_success_added',
           'open_control_sustained_lift_added'))]
    if any(r['outcome'] in ('unstable_simulation','joint_limit') for r in rows + opened):
        bad.append('unstable_or_joint_limit')
    # Keep gains separate from losses. Any changed success may be a false positive.
    if changes['baseline_success_added']:
        bad.append('new_success_needs_review')
    steps = 500 * round(CYCLE / DT)
    for info in (ref, s, control):
        if not 0 < info['wall_seconds'] < float('inf'):
            raise ValueError('invalid wall time')
    rate, old_rate = (steps/info['wall_seconds'] for info in (s, ref))
    return dict(reference_sps=old_rate, candidate_sps=rate, speedup=rate/old_rate,
                engine=s['engine'], device=s.get('device','cpu'), seed=s['seed'],
                reference=ref['overall'], baseline=s['overall'], open_control=control['overall'],
                both_success=s['both_success'], reference_both_success=ref['both_success'],
                changed_counts={k:len(v) for k,v in changes.items()}, changes=changes,
                blockers=bad, contact_parity_pass=not bad, speed_pass=rate >= old_rate,
                no_regression=not bad and rate >= old_rate,
                tenfold=not bad and rate >= 10*old_rate,
                object_changes={k: {metric:v[metric]-ref['by_object'][k][metric]
                                  for metric in ('successes','sustained_lifts','collisions')}
                                for k,v in s['by_object'].items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--strict', action='store_true')
    a = parser.parse_args()
    result = compare(a.folder)
    (a.folder/'comparison.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print({k:v for k,v in result.items() if k not in ('changes','object_changes')})
    if a.strict and not result['no_regression']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
