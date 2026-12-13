"""Measure stability on the source table without attempting a grasp."""
import csv
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

from sim.scene import SIDES,DT
from sim.trial import SCORE
from train.v4.plan import Move, parked
from train.v4.world import step
from warpbench.native import compile_trace,PHASE
from .oracle import SUITE,suite_model
from .world import scenario,reset

HARD = tuple('ycb_'+n for n in ('009_gelatin_box','022_windex_bottle','026_sponge',
                               '027_skillet','070-a_colored_wood_blocks','071_nine_hole_peg_test'))


def passive(job,lib):
    name,i = job
    asset,m = suite_model(name,i%2)
    items,j = scenario(asset[0],SUITE,i)
    reset(m,items,j)
    return rest(lib,m,items,j,i)


def rest(lib,m,items,j,i):
    """Score a reset scene at the source with both arms parked."""
    name = items[j].name
    path = np.tile(np.r_[parked('L'),parked('R')],(len(PHASE),1))
    d = mj.MjData(m)
    d.qpos[:16] = d.ctrl[:] = path[0]
    mj.mj_forward(m,d)
    bodies = np.array([m.body(s+'item').id for s in SIDES],np.int32)
    trace,hits = step(lib,m,d,path,Move(path,('',''),'passive'),bodies)
    final = trace[-round(SCORE['rest_s']/DT):,j]
    spin = np.linalg.norm(final[:,8:11],axis=1).max()
    speed = np.linalg.norm(final[:,5:8],axis=1).max()
    drift = np.linalg.norm(final[:,:2]-items[j].xy,axis=1).max()
    tilt = np.rad2deg(np.arccos(final[:,3].clip(-1,1))).max()
    stable = (spin<=SCORE['max_spin_rad_s'] and speed<=SCORE['max_speed_m_s']
              and drift<=SCORE['target_m'] and tilt<=SCORE['max_tilt_deg']
              and (final[:,4]==4).all() and not hits[j])
    return dict(name=name,scene=i,stable=int(stable),collision=hits[j],spin=round(spin,6),
                speed=round(speed,6),drift_mm=round(1000*drift,4),tilt_deg=round(tilt,4))


if __name__=='__main__':
    with TemporaryDirectory() as tmp, ProcessPoolExecutor(3) as pool:
        run = partial(passive,lib=compile_trace(tmp))
        rows = list(pool.map(run,[(name,i) for name in HARD for i in range(16)]))
    out = Path('local/passive.csv')
    with out.open('w') as f:
        w = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
    for name in HARD:
        group = [r for r in rows if r['name']==name]
        print(name,sum(r['stable'] for r in group),set(r['collision'] for r in group),
              max(r['spin'] for r in group),max(r['tilt_deg'] for r in group))
