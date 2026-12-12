"""Freeze a policy on validation data, then compare paired, untouched evaluation scenes."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from sim.benchmark import summarize
from sim.scene import SIDES
from .env import ACTIONS, K, N, NAMES, contexts, simulator
from .fit import TEST, VALIDATION, fingerprint, write


def differences(a,b):
    if (a['scene'],a['arm'],a['seed'],a['name']) != (b['scene'],b['arm'],b['seed'],b['name']):
        raise ValueError('unpaired measurements')
    return [reason for reason,changed in (
        ('lost_placement',a['success'] and not b['success']),
        ('lost_lift',a['sustained_lift'] and not b['sustained_lift']),
        ('new_collision',b['collision'] and not a['collision']),
        ('new_drop',b['premature_release'] and not a['premature_release']),
        ('new_early_contact',b['early_touch'] and not a['early_touch']),
        ('invalid',b['joint_violation_rad']>.01 or b['outcome']=='unstable_simulation'))
        if changed]


def guard(states, proposed, ref, candidate):
    """Allow changes only where matched validation examples improve with no new misses."""
    selected = np.zeros(N,dtype=int)
    for s in range(N):
        if proposed[s] == 0:
            continue
        pairs = [(ref[i],candidate[i]) for i in np.flatnonzero(states==s)]
        if not pairs or any(differences(a,b) for a,b in pairs):
            continue
        if any((not a['success'] and b['success']) or
               (a['collision'] and not b['collision']) for a,b in pairs):
            selected[s] = proposed[s]
    return selected


def prune(states, selected, ref, candidate):
    """Remove both active choices in every pair that introduced a regression."""
    result = selected.copy()
    for i,(a,b) in enumerate(zip(ref,candidate)):
        if differences(a,b):
            result[states[i]] = 0
            result[states[i ^ 1]] = 0
    return result


def measure(run, folder, label, seed, states, table, opened=False):
    rows = run(seed, table[states], opened=opened)
    info = summarize(rows,seed,len(states),opened)
    raw = ''.join(json.dumps(r,sort_keys=True,allow_nan=False)+'\n' for r in rows).encode()
    (folder/(label+'.jsonl')).write_bytes(raw)
    info['trials_sha256'] = sha256(raw).hexdigest()
    info['policy'] = label
    write(folder/(label+'.json'), info)
    print(label,info['overall'],flush=True)
    return rows, info


def select(run, checkpoint, folder, worlds):
    data = json.loads(checkpoint.read_text())
    if data['config']['fingerprint'] != fingerprint() or data['config']['actions'] != list(ACTIONS):
        raise ValueError('model or simulator version mismatch')
    actor = np.asarray(data['actor'])
    if actor.shape != (N,K) or not np.isfinite(actor).all():
        raise ValueError('invalid actor')
    proposed = actor.argmax(axis=1)
    states = contexts(VALIDATION,worlds)
    zero = np.zeros(N,dtype=int)
    ref,_ = measure(run,folder,'validation_original',VALIDATION,states,zero)
    raw,_ = measure(run,folder,'validation_ppo',VALIDATION,states,proposed)
    selected = guard(states,proposed,ref,raw)
    # Both hands share the same world. Recheck the composed policy before freezing.
    removed = []
    while True:
        combined,_ = measure(run,folder,'validation_guarded',VALIDATION,states,selected)
        if not any(differences(a,b) for a,b in zip(ref,combined)):
            break
        reduced = prune(states,selected,ref,combined)
        if np.array_equal(selected,reduced):
            raise RuntimeError('unexplained regression on unchanged actions')
        removed.append(np.flatnonzero(reduced != selected).tolist())
        for ext in ('json','jsonl'):
            (folder/f'validation_guarded.{ext}').rename(folder/f'rejected-{len(removed)}.{ext}')
        selected = reduced
    policy = dict(schema=1,fingerprint=fingerprint(),objects=list(NAMES),arms=list(SIDES),
                  actions=list(ACTIONS),table=selected.tolist(),validation_seed=VALIDATION,
                  validation_worlds=worlds, removed_contexts=removed,
                  training_steps=data['history'][-1]['world_steps'],
                  checkpoint_sha256=sha256(checkpoint.read_bytes()).hexdigest())
    write(folder/'policy.json',policy)
    print('Frozen corrections',int(np.count_nonzero(selected)),'/',N,flush=True)
    return folder/'policy.json'


def load(path):
    p = json.loads(path.read_text())
    table = np.asarray(p['table'])
    if (p['schema']!=1 or p['fingerprint']!=fingerprint() or p['objects']!=list(NAMES)
            or p['arms']!=list(SIDES) or p['actions']!=list(ACTIONS)
            or table.shape!=(N,) or table.dtype.kind not in 'iu' or table.min()<0 or table.max()>=K):
        raise ValueError('invalid policy')
    return table


def compare(ref, new, control, a, b):
    if not len(ref)==len(new)==len(control) or not ref or len(ref)%2:
        raise ValueError('incomplete comparison')
    errors = []
    gains = 0
    for x,y in zip(ref,new):
        gains += int(y['success'] and not x['success'])
        diffs = differences(x,y)
        if diffs:
            errors.append([x['scene'],x['arm'],x['name'],diffs])
    # Keep each balanced 30-scene randomization block together.
    delta = np.array([int(y['success'])-int(x['success']) for x,y in zip(ref,new)])
    blocks = delta[:len(delta)//60*60].reshape(-1,60)
    interval = None
    if len(blocks)>1:
        rng = np.random.default_rng(4931)
        draws = rng.choice(blocks.mean(axis=1),size=(5000,len(blocks))).mean(axis=1)
        interval = np.percentile(100*draws,[2.5,97.5]).tolist()
    false = sum(r['success'] for r in control)
    losses = sum('lost_placement' in r[-1] for r in errors)
    return dict(seed=a['seed'],attempts=len(ref),gained=gains,lost=losses,
                delta_percentage_points=100*float(delta.mean()),block_interval_pp=interval,
                interval_attempts=60*len(blocks),regressions=errors,open_placements=false,
                no_regression=not errors and not false,
                improvement_without_regression=bool(gains and not errors and not false),
                zero_misses=all(r['success'] for r in new),
                reference=a['overall'],policy=b['overall'],
                paired_success=[a['both_success'],b['both_success']],
                placements_per_sim_minute=[a['placements_per_sim_minute'],b['placements_per_sim_minute']],
                by_arm={s:[a['by_arm'][s]['successes'],b['by_arm'][s]['successes']] for s in SIDES},
                by_object={n:[a['by_object'][n]['successes'],b['by_object'][n]['successes'],
                              a['by_object'][n]['attempts']] for n in NAMES})


def evaluate(run, policy_path, folder, seed, worlds):
    policy = load(policy_path)
    states = contexts(seed,worlds)
    ref,a = measure(run,folder,'original',seed,states,np.zeros(N,dtype=int))
    new,b = measure(run,folder,'policy_result',seed,states,policy)
    control,_ = measure(run,folder,'open_control',seed,states,policy,True)
    result = compare(ref,new,control,a,b)
    result['policy_sha256'] = sha256(policy_path.read_bytes()).hexdigest()
    write(folder/'comparison.json',result)
    print('Gain, loss, regression gate, perfect run:',result['gained'],result['lost'],
          result['no_regression'],result['zero_misses'],flush=True)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    model = p.add_mutually_exclusive_group(required=True)
    model.add_argument('--checkpoint',type=Path)
    model.add_argument('--policy',type=Path)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--validation-worlds',type=int,default=600)
    p.add_argument('--workers',type=int,default=2)
    p.add_argument('--seed',type=int,default=TEST,choices=[617034,617035,TEST,617037,617038])
    p.add_argument('--strict',action='store_true')
    args = p.parse_args()
    if args.validation_worlds < 30 or args.workers < 1:
        p.error('use at least 30 validation scenes and one worker')
    args.out.mkdir(parents=True,exist_ok=False)
    with simulator(args.workers) as run:
        path = args.policy or select(run,args.checkpoint,args.out,args.validation_worlds)
        result = evaluate(run,path,args.out,args.seed,500)
        if args.strict and not result['no_regression']:
            raise SystemExit(1)


if __name__=='__main__':
    main()
