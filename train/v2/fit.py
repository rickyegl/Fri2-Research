"""Train neural residuals on native MuJoCo. Checkpoint every completed update."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import time

import numpy as np

from sim.benchmark import source
from train.grip.env import N, K, STEPS
from train.grip.fit import fingerprint as parent_digest, write
from train.grip.evaluate import load as load_base
from .world import simulator
from . import net

SEED = 930000
VALIDATE = 950000
INIT = 378
PILOT = 72
FULL = 716


def fingerprint():
    h = sha256(parent_digest().encode())
    for name in ('control.py','world.py','net.py','fit.py'):
        h.update(Path(__file__).with_name(name).read_bytes())
    return h.hexdigest()


def save(path, params, opt, base, history, config):
    tmp = path.with_suffix('.tmp')
    meta = dict(config=config,history=history,source=source())
    with tmp.open('wb') as f:
        np.savez_compressed(f,metadata=json.dumps(meta,allow_nan=False),base=base,
                            **params,**{'opt_'+k:v for k,v in opt.items()})
    tmp.replace(path)


def restore(path):
    shapes = net.init(np.random.default_rng(INIT))
    with np.load(path,allow_pickle=False) as z:
        meta = json.loads(str(z['metadata']))
        base = z['base']
        if (meta['config']['fingerprint']!=fingerprint() or base.shape!=(N,)
                or base.dtype.kind not in 'iu' or base.min()<0 or base.max()>=K):
            raise ValueError('checkpoint and simulator do not match')
        params = {k:z[k] for k in shapes}
        opt = {k[4:]:z[k] for k in z.files if k.startswith('opt_')}
    for k,x in params.items():
        if x.dtype!=np.float32 or x.shape!=shapes[k].shape or not np.isfinite(x).all():
            raise ValueError('invalid weights')
    if not meta['history'] or meta['history'][-1]['update']!=len(meta['history']):
        raise ValueError('invalid update count')
    return params,opt,base,meta


def fit(run, out, updates, worlds, base_file=None, resume=None):
    if not 1<=updates<VALIDATE-SEED or worlds<1:
        raise ValueError('invalid update or scene count')
    checkpoint = out/'checkpoint.npz'
    if resume:
        if base_file is not None:
            raise ValueError('a resumed run uses the base in its checkpoint')
        p,opt,base,meta = restore(resume)
        config,history = meta['config'],meta['history']
        if worlds!=config['worlds'] or updates<len(history):
            raise ValueError('world count changed or requested an earlier update')
        if checkpoint.resolve()!=resume.resolve():
            out.mkdir(parents=True,exist_ok=False)
            save(checkpoint,p,opt,base,history,config)
    else:
        out.mkdir(parents=True,exist_ok=False)
        base = load_base(base_file) if base_file else np.zeros(N,dtype=int)
        p = net.init(np.random.default_rng(INIT))
        config = dict(fingerprint=fingerprint(),worlds=worlds,init=INIT,seed=SEED,
                      parameters=sum(v.size for v in p.values()),
                      baseline_sha256=sha256(base_file.read_bytes()).hexdigest() if base_file else None)
        opt,history = {},[]
    for update in range(len(history)+1,updates+1):
        start = time.monotonic()
        seed = SEED+update
        rows,batches = run(seed,worlds,base,np.ones(N,bool),p,training=True)
        metrics = net.update(p,opt,batches,np.random.default_rng([INIT,update]))
        metrics.update(update=update,seed=seed,world_steps=update*worlds*STEPS,
                       placements=sum(r['success'] for r in rows), attempts=len(rows),
                       sustained_lifts=sum(r['sustained_lift'] for r in rows),
                       collisions=sum(bool(r['collision']) for r in rows),
                       mean_return=float(np.mean([b[3].sum(axis=0) for b in batches])),
                       seconds=round(time.monotonic()-start,3))
        history.append(metrics)
        save(checkpoint,p,opt,base,history,config)
        write(out/'progress.json',dict(config=config,updates=history))
        print('PPO',update,'world steps',metrics['world_steps'],'placements',
              metrics['placements'],'/',len(rows),'seconds',metrics['seconds'],flush=True)
    return checkpoint


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    group = p.add_mutually_exclusive_group()
    group.add_argument('--resume',type=Path)
    group.add_argument('--base',type=Path)
    p.add_argument('--workers',type=int,default=2)
    p.add_argument('--updates',type=int,default=PILOT)
    p.add_argument('--worlds',type=int,default=60)
    args = p.parse_args()
    with simulator(args.workers) as run:
        fit(run,args.out,args.updates,args.worlds,args.base,args.resume)


if __name__=='__main__':
    main()
