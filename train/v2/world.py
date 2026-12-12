"""Native 500 Hz physics with a 50 Hz two-arm feedback loop."""
from concurrent.futures import ProcessPoolExecutor
from contextlib import contextmanager
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

from sim.scene import sample, SIDES
from sim.trial import initial, contact_map, CYCLE
from train.grip.env import adjust, state, STEPS, N
from warpbench.native import recorder, compile_trace, reduce_trace
from . import net, control as ctl


def scores(seed,index,items,m,d,hit,trace):
    mj.mj_forward(m,d)
    if d.warning.number.any() or abs(d.time-CYCLE)>1.e-6 or not np.isfinite(trace).all():
        raise RuntimeError(f'bad trajectory {seed}/{index}')
    rows = []
    for j,arm in enumerate(SIDES):
        pair = '' if hit[j,0]<0 else '/'.join(m.geom(g).name or m.body(m.geom_bodyid[g]).name
                                               for g in hit[j])
        score = reduce_trace(trace[:,j],items[j],pair,False)
        rows.append(score.result(arm,items[j],index,seed,d.xpos[m.body(arm+'item').id]))
    return rows


def reward(rows,trace,actions):
    end = trace[ctl.STRIDE-1::ctl.STRIDE]
    flags = end[:,:,4].astype(int)
    both = (flags&3)==3
    earned = np.zeros_like(flags,dtype='f')
    transit = (ctl.PHASE>=3)&(ctl.PHASE<=6)
    earned[transit] += .004*both[transit]
    earned -= .03*((flags&8)!=0)
    earned -= .0005*(np.tanh(actions)**2).sum(axis=-1)
    settle = (ctl.PHASE>=6)
    spin = np.linalg.norm(end[:,:,8:11],axis=-1)
    earned[settle] -= .004*np.minimum(spin[settle],2.)
    # Penalize uncontrolled motion and give terminal credit at the end of the active interval.
    for j,r in enumerate(rows):
        earned[np.flatnonzero(ctl.ACTIVE)[-1],j] += (
            4.*r['success'] + .5*r['sustained_lift'] - 1.5*bool(r['collision'])
            - r['premature_release'] - (r['joint_violation_rad']>.01)
            - .5*min(1.,r['final_error_m']/.035))
    return earned


def episode(lib,seed,index,base,mask,actor,training=False,opened=False,inspect=False):
    items = [sample(seed,index,s) for s in SIDES]
    m,d,path = initial(items,opened)
    enabled = np.zeros(2,bool)
    for j,(arm,item) in enumerate(zip(SIDES,items)):
        s = state(arm,item.name)
        adjust(arm,path[:,8*j:8*j+8],int(base[s]),opened)
        enabled[j] = mask[s]
    maps = ctl.prepare(path,items)
    body = np.array([m.body(s+'item').id for s in SIDES],np.int32)
    tips = [m.site(s+'tip').id for s in SIDES]
    lookup = np.ascontiguousarray(contact_map(m),np.uint8)
    hit = np.full((2,2),-1,np.int32)
    trace = np.empty((STEPS,2,25))
    if (path.shape!=(STEPS,16) or path.dtype!=np.float64 or lookup.shape!=(m.ngeom,m.ngeom,2)
            or (m.nbody,m.nq,m.nu,m.nv)!=(23,30,16,28)):
        raise ValueError('unsupported trace layout')
    step = recorder(lib)
    args = [lookup.ctypes.data,body.ctypes.data,hit.ctypes.data]
    rng = np.random.default_rng([seed,index,118])
    noise = rng.normal(0.,[.0006,.0006,.00015],size=(ctl.TICKS,2,3))
    explore = rng.normal(0.,net.STD,size=(ctl.TICKS,2,net.ACT)).astype('f')
    obs = np.empty((ctl.TICKS,2,net.FEATURES),'f')
    means = np.zeros((ctl.TICKS,2,net.ACT),'f')
    actions = np.zeros_like(means)
    previous = np.zeros((2,net.ACT))
    rel = np.zeros(2)
    x = ctl.sensors(items)
    clearance = np.array([9. if x.kind=='can' and x.size[2]>.125 else 0. for x in items])
    moves = np.empty_like(path) if inspect else None
    for t in range(ctl.TICKS):
        i = t*ctl.STRIDE
        ctl.observe(x,t,trace[i-1] if t else None,d.site_xpos[tips,2],
                    d.actuator_force.reshape(2,8)[:,6:],maps[2][max(0,i-1)],noise[t],rel,previous)
        obs[t] = x
        means[t] = net.forward(actor,'pi',x)
        actions[t] = means[t]+explore[t] if training else means[t]
        if ctl.ACTIVE[t]:
            wanted = ctl.feedback(x,int(ctl.PHASE[t]),actions[t],clearance)
            change = np.clip(.17*(wanted-previous),-ctl.SLEW,ctl.SLEW)
            current = (previous+change)*enabled[:,None]
        else:
            current = previous
        u = ctl.commands(path,maps,i,previous,current,opened,enabled)
        if inspect:
            moves[i:i+ctl.STRIDE] = u
        if not np.isfinite(u).all() or not u.flags.c_contiguous:
            raise ValueError('bad feedback command')
        if step(m._address,d._address,ctl.STRIDE,u.ctypes.data,*args,trace[i].ctypes.data):
            raise RuntimeError('native step failed')
        previous = current
    rows = scores(seed,index,items,m,d,hit,trace)
    batch = None
    if training:
        batch = (obs,actions,means,reward(rows,trace,actions),ctl.ACTIVE[:,None]&enabled)
    if inspect:
        return rows,(obs,moves,path)
    return rows,batch


def _chunk(args):
    lib,seed,ids,base,mask,actor,training,opened = args
    return [episode(lib,seed,i,base,mask,actor,training,opened) for i in ids]


@contextmanager
def simulator(workers):
    with TemporaryDirectory() as tmp:
        lib = compile_trace(tmp)
        with ProcessPoolExecutor(workers) as pool:
            def run(seed,worlds,base,mask,actor,training=False,opened=False):
                if base.shape!=(N,) or mask.shape!=(N,) or mask.dtype!=np.bool_:
                    raise ValueError('invalid base or mask')
                actor = {k:v for k,v in actor.items() if k.startswith('pi')}
                size = min(20,max(1,(worlds+workers-1)//workers))
                jobs = [(lib,seed,range(i,min(worlds,i+size)),base,mask,actor,training,opened)
                        for i in range(0,worlds,size)]
                rows,batches = [],[]
                for result in pool.map(_chunk,jobs):
                    for pair,batch in result:
                        rows.extend(pair)
                        if training:
                            batches.append(batch)
                return rows,batches
            yield run
