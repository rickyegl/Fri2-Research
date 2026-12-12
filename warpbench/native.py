"""Optional exact native reference with compiled stepping and vectorized trace reduction."""
import argparse
import ctypes as ct
from functools import lru_cache, partial
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
import math
from pathlib import Path
import subprocess
import tempfile
import time
import mujoco as mj
import numpy as np
from sim.benchmark import summarize
from sim.scene import DT, SIDES, LIMITS, sample
from sim.trial import CYCLE, PHASES, SCORE, Score, contact_map, initial

PHASE = np.repeat([p for p,s in PHASES], [round(s/DT) for p,s in PHASES])
CARRY = np.isin(PHASE, ('hold','carry'))
LOWER = np.isin(PHASE, ('lower','release'))
REST = PHASE == 'rest'


def compile_trace(folder):
    root = Path(mj.__file__).parent
    lib = root/'libmujoco.so.3.3.7'
    if mj.mj_version() != 337 or not lib.is_file():
        raise RuntimeError('install sim/requirements.txt on Linux for native mode')
    out = Path(folder)/'trace.so'
    subprocess.run(['cc','-std=c11','-O3','-fPIC','-shared','-I',str(root/'include'),
                    str(Path(__file__).with_name('trace.c')),str(lib),'-o',str(out)],check=True)
    return str(out)


@lru_cache(maxsize=1)
def recorder(path):
    fn = ct.CDLL(path).record_rollout
    fn.argtypes = [ct.c_void_p,ct.c_void_p,ct.c_int] + [ct.c_void_p]*5
    fn.restype = ct.c_int
    return fn


def reduce_trace(t, item, pair, bad):
    rise = t[:,2] - item.size[2]/2
    flags = t[:,4].astype(np.uint8)
    both = (flags & 3) == 3
    missing = ((rise > SCORE['max_release_height_m']) & ~both)[LOWER]
    # A run of missing samples lies between two consecutive good samples.
    good = np.flatnonzero(np.r_[True, ~missing, True])
    dropped = (np.diff(good).max()-1)*DT > SCORE['max_unsupported_s']
    rest = t[REST]
    stable = ((flags[REST] == 4)
              & (np.linalg.norm(rest[:,:2]-item.goal,axis=1) <= SCORE['target_m'])
              & (rest[:,3] >= math.cos(math.radians(SCORE['max_tilt_deg'])))
              & (np.linalg.norm(rest[:,5:8],axis=1) <= SCORE['max_speed_m_s'])
              & (np.linalg.norm(rest[:,8:11],axis=1) <= SCORE['max_spin_rad_s']))
    suffix = len(stable) - int(np.flatnonzero(np.r_[True, ~stable])[-1])
    lo, hi = np.asarray(LIMITS).T
    angles = t[:,11:17]
    return Score(rise=max(0.,float(rise.max())), hold_min=float(rise[CARRY].min()),
                 both=int((CARRY & both & ((flags&4)==0)).sum()), frames=int(CARRY.sum()),
                 stable=suffix, collision=pair, min_gap=float((t[:,17]+t[:,18]).min()),
                 early_touch=bool((flags[PHASE=='descend']&3).any()), dropped=bool(dropped),
                 peak_speed=float(np.abs(t[:,19:25]).max()), bad=bool(bad),
                 peak_joint_excursion=max(0.,float((angles-hi).max()),float((lo-angles).max())))


def episode_fast(lib, seed, opened, index):
    items = [sample(seed,index,s) for s in SIDES]
    m,d,path = initial(items,opened)
    return score_path(lib, seed, index, items, m, d, path)


def score_path(lib, seed, index, items, m, d, path):
    """Score a full fixed-cycle path on the initialized dual-arm model."""
    ctrl = np.ascontiguousarray(path, dtype=np.float64)
    body = np.array([m.body(s+'item').id for s in SIDES],np.int32)
    lookup = np.ascontiguousarray(contact_map(m),dtype=np.uint8)
    hit = np.full((2,2),-1,np.int32)
    if ctrl.shape != (len(PHASE),16) or lookup.shape != (m.ngeom,m.ngeom,2):
        raise ValueError('incompatible trace layout')
    t = np.empty((len(PHASE),2,25),np.float64)
    rc = recorder(lib)(m._address,d._address,len(t),ctrl.ctypes.data,lookup.ctypes.data,
                       body.ctypes.data,hit.ctypes.data,t.ctypes.data)
    if rc:
        raise RuntimeError(f'trace layout failure {rc}')
    mj.mj_forward(m,d)
    bad = d.warning.number.any() or not np.isfinite(t).all() or abs(d.time-CYCLE)>1e-6
    results = []
    for j,s in enumerate(SIDES):
        pair = '' if hit[j,0]<0 else '/'.join(m.geom(g).name or m.body(m.geom_bodyid[g]).name for g in hit[j])
        score = reduce_trace(t[:,j],items[j],pair,bad)
        results.append(score.result(s,items[j],index,seed,d.xpos[body[j]]))
    return results


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--workers',type=int,default=7)
    a = p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    start = time.perf_counter()
    with tempfile.TemporaryDirectory() as tmp:
        lib = compile_trace(tmp)
        for opened in (False,True):
            folder = a.out/('open' if opened else 'baseline')
            folder.mkdir()
            with ProcessPoolExecutor(a.workers) as pool:
                run = partial(episode_fast,lib,617034,opened)
                rows = [r for pair in pool.map(run,range(500)) for r in pair]
            raw = ''.join(json.dumps(r,sort_keys=True,allow_nan=False)+'\n' for r in rows).encode()
            (folder/'trials.jsonl').write_bytes(raw)
            stats = summarize(rows,617034,1000,opened)
            elapsed = time.perf_counter()-start
            stats.update(device='cpu', workers=a.workers,wall_seconds=elapsed,
                         end_to_end_sps=500*len(PHASE)/elapsed, runner='native-trace',
                         trials_sha256=sha256(raw).hexdigest())
            (folder/'summary.json').write_text(json.dumps(stats,indent=2)+'\n')
            print(folder, stats['overall'], stats['end_to_end_sps'], stats['trials_sha256'],flush=True)
            start = time.perf_counter()


if __name__=='__main__':
    main()
