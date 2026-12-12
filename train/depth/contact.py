"""Replay unexpected open-jaw lifts and measure the active hand during transport."""
import csv
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

from sim.scene import SIDES, sample, build
from sim.control import plan
from train.v4.geometry import model
from train.v4.plan import schedule
from train.v4.timing import CLOCK, retime
from train.v4.world import approach, mapping
from warpbench.native import PHASE
from .bench import BASE
from .observe import observe


def diagnosis(row):
    seed,i = int(row['seed']),int(row['scene'])
    j = SIDES.index(row['arm'])
    name = row['policy']
    items = [sample(seed,i,s) for s in SIDES]
    m = build(items) if name=='legacy' else model(items,name=='v4_revised')
    obs = observe(m,items,seed,i,row['mode'])
    out = {k:row[k] for k in ('policy','seed','scene','arm','mode','name','strategy',
                             'outcome','open_outcome','open_lift')}
    if row['strategy']!='parallel':
        # Serial episodes include a bridge and may involve the other hand.
        return out
    v4 = name.startswith('v4')
    move = schedule(items,seed,i,BASE,True,v4,observations=obs)[0]
    path = move.path if name!='legacy' else plan(obs,True)
    clock = PHASE
    if v4:
        if items[1].kind!='fruit':
            clock,path = CLOCK,retime(path)
        path = approach(m,path,clock,move,items)
    d = mj.MjData(m)
    d.qpos[:16] = d.ctrl[:] = path[0]
    mj.mj_forward(m,d)
    bits = mapping(m,move)[:,:,j]
    body = m.body(row['arm']+'item').id
    gap = slice(j*8+6,j*8+8)
    records = []
    for q,phase in zip(path,clock):
        d.ctrl[:] = q
        mj.mj_step(m,d)
        if phase not in ('hold','carry'):
            continue
        a,b = d.contact.geom.T
        flags = int(np.bitwise_or.reduce(bits[a,b],initial=0))
        records.append((d.qpos[gap].sum(),d.xpos[body,2]-items[j].size[2]/2,(flags&7)==3))
    actual,rise,both = np.array(records).T
    command = path[:,gap].sum(1)
    out.update(min_command_mm=round(1000*command.min(),3),max_command_mm=round(1000*command.max(),3),
               median_actual_gap_mm=round(1000*np.median(actual),3),
               min_rise_mm=round(1000*rise.min(),3),two_pad_fraction=round(both.mean(),4))
    return out


def audit(folder):
    diagnostics = []
    for filename in sorted(folder.glob('[0-9]*.csv')):
        with filename.open() as f:
            for row in csv.DictReader(f):
                if row.get('open_lift')=='1' or row.get('open_outcome')=='success':
                    diagnostics.append(diagnosis(row))
    if diagnostics:
        fields = list(dict.fromkeys(k for r in diagnostics for k in r))
        with (folder/'control-replay.csv').open('w') as f:
            writer = csv.DictWriter(f,fieldnames=fields,lineterminator='\n')
            writer.writeheader()
            writer.writerows(diagnostics)


if __name__=='__main__':
    audit(Path(sys.argv[1]))
