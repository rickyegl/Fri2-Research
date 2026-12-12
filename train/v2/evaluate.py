"""Use a separate validation seed to gate corrections. Test a frozen actor and feedback ablation."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import time
import numpy as np

from sim.benchmark import summarize
from train.grip.env import contexts, N
from train.grip.evaluate import compare, differences, guard, prune
from train.grip.fit import write
from .fit import VALIDATE, fingerprint, restore
from .world import simulator
from . import net

TEST = 960000
ZERO = np.zeros(N,bool)
ALL = np.ones(N,bool)


def measure(run,folder,label,seed,worlds,base,mask,params,opened=False):
    start = time.perf_counter()
    rows,_ = run(seed,worlds,base,mask,params,opened=opened)
    elapsed = time.perf_counter()-start
    summary = summarize(rows,seed,worlds*2,opened)
    summary.update(label=label,controller_hz=50,wall_seconds=elapsed)
    raw = ''.join(json.dumps(r,sort_keys=True,allow_nan=False)+'\n' for r in rows).encode()
    (folder/(label+'.jsonl')).write_bytes(raw)
    summary['trials_sha256'] = sha256(raw).hexdigest()
    write(folder/(label+'.json'),summary)
    print(label,summary['overall'],flush=True)
    return rows,summary


def select(run,folder,checkpoint,worlds):
    p,_,base,meta = restore(checkpoint)
    states = contexts(VALIDATE,worlds)
    def validate(name, mask):
        return measure(run,folder,name,VALIDATE,worlds,base,mask,p)[0]
    ref = validate('validation_base',ZERO)
    raw = validate('validation_raw',ALL)
    selected = guard(states,ALL,ref,raw).astype(bool)
    # Avoid enabling a learned change on one lucky placement alone.
    gains = np.bincount(states,weights=[y['success'] and not x['success']
                                        for x,y in zip(ref,raw)],minlength=N)
    selected &= gains>=2
    history = []
    while True:
        pair = validate('validation_final',selected)
        if not any(differences(a,b) for a,b in zip(ref,pair)):
            break
        keep = prune(states,selected,ref,pair)
        if np.array_equal(keep,selected):
            raise RuntimeError('baseline mismatch on an unmodified pair')
        history.append(np.flatnonzero(keep!=selected).tolist())
        for ext in ('json','jsonl'):
            (folder/f'validation_final.{ext}').rename(folder/f'rejected-{len(history)}.{ext}')
        selected = keep
    actor = {k:v for k,v in p.items() if k.startswith('pi')}
    info = dict(schema=2,fingerprint=fingerprint(),training_steps=meta['history'][-1]['world_steps'],
                checkpoint_sha256=sha256(checkpoint.read_bytes()).hexdigest(),
                validation_seed=VALIDATE,worlds=worlds,pruned=history)
    path = folder/'policy.npz'
    np.savez_compressed(path,metadata=json.dumps(info),base=base,mask=selected,**actor)
    print('Enabled arm/object contexts',selected.sum(),'of',N,flush=True)
    return path


def load_policy(path):
    with np.load(path,allow_pickle=False) as z:
        meta = json.loads(str(z['metadata']))
        base,mask = z['base'],z['mask']
        if (meta['fingerprint']!=fingerprint() or meta['schema']!=2 or base.shape!=(N,)
                or base.dtype.kind not in 'iu' or base.min()<0 or base.max()>=8
                or mask.dtype!=bool or mask.shape!=(N,)):
            raise ValueError('invalid policy')
        actor = {}
        for k,w in net.init(np.random.default_rng(1)).items():
            if k.startswith('pi'):
                v = z[k]
                if v.shape!=w.shape or v.dtype!=w.dtype or not np.isfinite(v).all():
                    raise ValueError('invalid parameter '+k)
                actor[k] = v
    return base,mask,actor,meta


def evaluate(run,folder,path,seed,worlds=500):
    base,mask,actor,meta = load_policy(path)
    def trial(label,enable,p,opened=False):
        return measure(run,folder,label,seed,worlds,base,enable,p,opened)
    baseline,a = trial('base',ZERO,actor)
    tested,b = trial('closed',mask,actor)
    opened,_ = trial('open_control',mask,actor,True)
    reflex,c = trial('feedback_only',mask,{k:np.zeros_like(v) for k,v in actor.items()})
    comparison = compare(baseline,tested,opened,a,b)
    comparison.update(policy_sha256=sha256(path.read_bytes()).hexdigest(),active_contexts=int(mask.sum()),
                      training_steps=meta['training_steps'],feedback_only=c['overall'],
                      neural_gains=sum(y['success'] and not x['success'] for x,y in zip(reflex,tested)),
                      neural_losses=sum(x['success'] and not y['success'] for x,y in zip(reflex,tested)))
    write(folder/'comparison.json',comparison)
    print('Gained, lost, no regressions, perfect:',comparison['gained'],comparison['lost'],
          comparison['no_regression'],comparison['zero_misses'],flush=True)
    return comparison


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    group = p.add_mutually_exclusive_group(required=True)
    group.add_argument('--checkpoint',type=Path)
    group.add_argument('--policy',type=Path)
    p.add_argument('--workers',type=int,default=2)
    p.add_argument('--validation-worlds',type=int,default=900)
    p.add_argument('--seed',type=int,default=TEST,choices=[617034,617035,617037,960000,960001,960002])
    p.add_argument('--strict',action='store_true')
    args = p.parse_args()
    if args.validation_worlds<60 or args.validation_worlds%30:
        p.error('use complete 30-scene validation blocks, at least 60 scenes')
    args.out.mkdir(parents=True,exist_ok=False)
    with simulator(args.workers) as run:
        path = args.policy or select(run,args.out,args.checkpoint,args.validation_worlds)
        result = evaluate(run,args.out,path,args.seed)
        if args.strict and not result['improvement_without_regression']:
            raise SystemExit('No qualified gain. Keep the previous controller.')


if __name__=='__main__':
    main()
