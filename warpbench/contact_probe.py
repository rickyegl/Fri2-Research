"""Diagnostic only. Toggle multiple contact points on isolated native CPU versions."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import partial
import hashlib
import json
from pathlib import Path
import mujoco as mj

from sim import trial
from sim.benchmark import summarize


def probe(mode, i):
    seed = 617034
    # Keep the tested code path and scheduler intact. Change only the option at build.
    orig = trial.build
    def build(xs):
        model = orig(xs)
        if mj.__version__ == '3.3.7':
            if mode=='on':
                model.opt.enableflags |= mj.mjtEnableBit.mjENBL_MULTICCD
        elif mj.__version__ == '3.13.0':
            if mode=='off':
                model.opt.disableflags |= mj.mjtDisableBit.mjDSBL_MULTICCD
        else:
            raise ValueError('use the pinned native or Warp environment')
        return model
    try:
        trial.build = build
        return trial.episode(seed,i)
    finally:
        trial.build = orig


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--multiple',choices=['on','off'],required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--workers',type=int,default=2)
    opts = p.parse_args()
    opts.out.mkdir(parents=True,exist_ok=False)
    with ProcessPoolExecutor(opts.workers) as pool:
        pairs = pool.map(partial(probe,opts.multiple),range(500))
        rows = [r for pair in pairs for r in pair]
    data = ''.join(json.dumps(r,sort_keys=True,allow_nan=False)+'\n' for r in rows).encode()
    (opts.out/'trials.jsonl').write_bytes(data)
    report = summarize(rows,617034,1000,False)
    report.update(mode='diagnostic',multiple_contacts=opts.multiple,
                  trials_sha256=hashlib.sha256(data).hexdigest())
    (opts.out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(mj.__version__,opts.multiple,report['overall'])


if __name__=='__main__':
    main()
