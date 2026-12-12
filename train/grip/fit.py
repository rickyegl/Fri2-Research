"""Demonstration warm start and resumable on-policy updates on the native simulator."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import time

import numpy as np
from sim.benchmark import digest, source
from .agent import imitate, rewards, sample_actions, update
from .env import ACTIONS, K, N, STEPS, contexts, simulator

DEMO = 810000
VALIDATION = 820000
TEST = 617036


def fingerprint():
    h = sha256(digest().encode())
    for name in ['env.py','agent.py','fit.py','../../warpbench/native.py','../../warpbench/trace.c']:
        h.update(Path(__file__).with_name('env.py').parent.joinpath(name).read_bytes())
    return h.hexdigest()


def write(path, obj):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(obj,indent=2,allow_nan=False)+'\n')
    tmp.replace(path)


def collect(run, out, worlds):
    states = contexts(DEMO,worlds)
    returns, ok = [], []
    for a,name in enumerate(ACTIONS):
        path = out/f'demo-{a}.json'
        if not path.exists():
            rows = run(DEMO, np.full(len(states),a))
            write(path,dict(reward=rewards(rows).tolist(),success=[r['success'] for r in rows]))
        record = json.loads(path.read_text())
        returns.append(record['reward'])
        ok.append(record['success'])
        print('Demonstrations',name,sum(ok[-1]),'/',len(states),flush=True)
    return imitate(states,np.array(returns).T,np.array(ok).T)


def fit(run, out, iterations, worlds, demo_worlds, resume=False):
    config = dict(schema=1, fingerprint=fingerprint(), worlds=worlds, demo_worlds=demo_worlds,
                  demo_seed=DEMO, policy_seed=9214, actions=list(ACTIONS))
    if resume:
        if json.loads((out/'config.json').read_text()) != config:
            raise ValueError('changed code or training configuration')
    else:
        out.mkdir(parents=True,exist_ok=False)
        write(out/'config.json',config)
    saved = out/'checkpoint.json'
    if saved.exists():
        data = json.loads(saved.read_text())
        logits, values = np.asarray(data['actor']),np.asarray(data['critic'])
        history = data['history']
        if len(history)>iterations or logits.shape!=(N,K) or values.shape!=(N,):
            raise ValueError('incompatible checkpoint or update count')
    else:
        logits, values = collect(run,out,demo_worlds)
        history = []
        write(out/'imitation.json',logits.tolist())
    for step in range(len(history)+1,iterations+1):
        seed = DEMO + step
        states = contexts(seed,worlds)
        rng = np.random.default_rng([config['policy_seed'],step])
        actions, old_probs = sample_actions(logits,states,rng)
        # Absolute update number makes a resumed curriculum identical to an uninterrupted one.
        level = min(1.,.25+.15*step)
        start = time.perf_counter()
        rows = run(seed,actions,difficulty=level)
        reward = rewards(rows)
        metrics = update(logits,values,states,actions,old_probs,reward)
        metrics.update(update=step, seed=seed, pose_noise=level, mean_reward=float(reward.mean()),
                       placements=sum(r['success'] for r in rows),
                       collisions=sum(bool(r['collision']) for r in rows),
                       world_steps=(K*demo_worlds+step*worlds)*STEPS,
                       elapsed_s=round(time.perf_counter()-start,3))
        history.append(metrics)
        write(saved,dict(config=config,source=source(),actor=logits.tolist(),
                         critic=values.tolist(),history=history))
        print('PPO',step,metrics['placements'],'/',len(rows),'steps',metrics['world_steps'],flush=True)
    return logits


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--workers',type=int,default=2)
    p.add_argument('--updates',type=int,default=10)
    p.add_argument('--worlds',type=int,default=240)
    p.add_argument('--demo-worlds',type=int,default=240)
    p.add_argument('--resume',action='store_true')
    args = p.parse_args()
    if (args.worlds<30 or args.demo_worlds<30 or not 1<=args.updates<VALIDATION-DEMO or args.workers<1):
        p.error('need positive workers, 30 or more worlds, and 1 to 9999 updates')
    with simulator(args.workers) as run:
        fit(run,args.out,args.updates,args.worlds,args.demo_worlds,args.resume)


if __name__=='__main__':
    main()
