"""Continuous dual-arm scoring, with one persistent free body per requested item."""
import numpy as np
import mujoco as mj

from sim.scene import SIDES, DT, LIMITS, sample
from sim.trial import contact_map
from .timing import CLOCK, retime, score as measure
from warpbench.native import recorder, PHASE
from .geometry import model
from .plan import schedule, bridge


def mapping(m,move):
    if move is not None and move.strategy in ('parallel','blocked'):
        return contact_map(m)
    # Table support always stays on the object's channel. During a two-arm rim
    # transfer use the low two bits of each channel for that hand's pad contacts.
    lookup = np.zeros((m.ngeom,m.ngeom,2),np.uint8)
    ids = m.geom_bodyid
    hands = {m.body(s+n).id:j for j,s in enumerate(SIDES)
             for n in ('base','1','2','3','4','5','6','palm','pad0','pad1')}
    pads = {m.geom(s+'pad'+str(i)).id:(j,i) for j,s in enumerate(SIDES) for i in range(2)}
    body = {m.body(s+'item').id:j for j,s in enumerate(SIDES)}
    table = m.geom('table').id
    for a in range(m.ngeom):
        for b in range(a+1,m.ngeom):
            if ids[a] in body or ids[b] in body:
                obj,other = (a,b) if ids[a] in body else (b,a)
                j = body[ids[obj]]
                if other==table:
                    lookup[a,b,j] = 4
                elif other in pads and move is not None and SIDES[pads[other][0]] in move.owners[j]:
                    arm,pad = pads[other]
                    if move.strategy=='rim':
                        lookup[a,b,arm] = 1<<pad
                    elif move.strategy=='clamp':
                        if pad==arm:
                            lookup[a,b,j] = 1<<arm
                        else:
                            lookup[a,b] = 8
                    else:
                        lookup[a,b,j] = 1<<pad
                else:
                    lookup[a,b] = 8
            elif ids[a] in hands or ids[b] in hands:
                lookup[a,b] = 8
            lookup[b,a] = lookup[a,b]
    return lookup


def step(lib,m,d,ctrl,move,body,*,lookup=None):
    if lookup is None:
        lookup = np.ascontiguousarray(mapping(m,move),dtype=np.uint8)
    elif (lookup.shape != (m.ngeom,m.ngeom,2) or lookup.dtype != np.uint8
          or not lookup.flags.c_contiguous):
        raise ValueError('invalid contact lookup')
    path = np.ascontiguousarray(ctrl,dtype=np.float64)
    if path.shape!=(len(path),16) or not np.isfinite(path).all() or not len(path):
        raise ValueError('invalid path')
    trace = np.empty((len(path),2,25))
    hit = np.full((2,2),-1,np.int32)
    rc = recorder(lib)(m._address,d._address,len(path),path.ctypes.data,lookup.ctypes.data,
                       body.ctypes.data,hit.ctypes.data,trace.ctypes.data)
    if rc or d.warning.number.any() or not np.isfinite(trace).all():
        raise RuntimeError('bad trajectory')
    collisions = ['' if h[0]<0 else '/'.join(m.geom(g).name or m.body(m.geom_bodyid[g]).name
                                             for g in h) for h in hit]
    return trace,collisions


def approach(m,path,clock,move,items):
    """Cancel joint-dependent servo lag during unloaded vertical motions."""
    if move.strategy not in ('parallel','single'):
        return path
    out = path.copy()
    for j,arm in enumerate(move.owners):
        if items[j].kind not in ('can','fold','fruit','cup','box'):
            continue
        sl = slice(8*j,8*j+6)
        tau = -m.actuator_biasprm[sl,2]/m.actuator_gainprm[sl,0]
        active = np.isin(clock,['descend','retreat'])
        vel = np.gradient(path[:,sl],DT,axis=0)
        out[active,sl] += vel[active]*tau
        out[:,sl] = np.clip(out[:,sl],*np.array(LIMITS).T)
    return out


def execute(lib,m,items,moves,seed,index,fast=False,compensate=True,*,overlap=False,full_final_rest=False):
    clock = CLOCK if fast else PHASE
    if any(sum(bool(move.owners[j]) for move in moves)!=1 for j in range(2)):
        raise ValueError('expected one assignment per item')
    body = np.array([m.body(s+'item').id for s in SIDES],np.int32)
    d = mj.MjData(m)
    d.qpos[:16] = d.ctrl[:] = moves[0].path[0]
    mj.mj_forward(m,d)
    scores,owners,labels = [None]*2,['']*2,['']*2
    hits = ['','']
    frames = 0
    excursion = 0.
    peak = 0.
    lo,hi = np.array(LIMITS).T

    def apply(path,move):
        nonlocal frames,excursion,peak
        t,hit = step(lib,m,d,path,move,body)
        frames += len(t)
        for j in range(2):
            hits[j] = hits[j] or hit[j]
        excursion = max(excursion,float((lo-t[:,:,11:17]).max()),float((t[:,:,11:17]-hi).max()))
        peak = max(peak,float(abs(t[:,:,19:25]).max()))
        return t

    for k,move in enumerate(moves):
        path = retime(move.path) if fast else move.path
        if compensate:
            path = approach(m,path,clock,move,items)
        if full_final_rest and fast and k and k==len(moves)-1:
            # Only extend the final observation, after the second retreat.
            # Keep all previous motions and both stability checks unchanged.
            extra = int((PHASE=='rest').sum()-(clock=='rest').sum())
            if extra>0:
                path = np.concatenate((path,np.repeat(path[-1:],extra,axis=0)))
                clock = np.concatenate((clock,np.repeat('rest',extra)))
        if k+1<len(moves):
            transition = bridge(move.path[-1],moves[k+1].path[0])
            # After retreat, observe the object during the first 200 ms of
            # unloaded travel. All bridge contacts use the stricter empty-hand
            # mapping. Keep the entire scoring window and the full bridge.
            n = round(.20/DT) if overlap else 0
            if n and (n>len(transition) or not (clock[-n:]=='rest').all()):
                raise ValueError('overlap outside rest or bridge')
            trace = apply(path[:len(path)-n],move)
            travel = apply(transition,None)
            if n:
                trace = np.concatenate((trace,travel[:n]))
        else:
            trace = apply(path,move)
        flags = trace[:,:,4].astype(int)
        for j,who in enumerate(move.owners):
            if not who:
                continue
            t = trace[:,j].copy()
            if move.strategy=='rim':
                t[:,4] = (flags[:,j]&12) | (flags[:,0]&flags[:,1]&3)
            if who in SIDES and who!=SIDES[j]:
                t[:,11:] = trace[:,1-j,11:]
            score = measure(t,items[j],hits[j],clock)
            if move.strategy=='rim':
                score.early_touch = bool(np.any(flags[clock=='descend']&3))
            scores[j],owners[j],labels[j] = score,who,move.strategy
    mj.mj_forward(m,d)
    if abs(d.time-frames*DT)>1e-6:
        raise RuntimeError('unexpected simulation clock')
    rows = []
    for j,score in enumerate(scores):
        if len(moves)>1:
            # The first item must remain placed when the second transfer is over.
            # Use the actual final rest window, including any later displacement.
            terminal = measure(trace[:,j],items[j],hits[j],clock)
            score.stable = min(score.stable,terminal.stable)
            score.collision = hits[j]
            score.peak_joint_excursion = excursion
            score.peak_speed = peak
        row = score.result(SIDES[j],items[j],index,seed,d.xpos[body[j]])
        row.update(grippers=owners[j],strategy=labels[j],world_steps=frames)
        rows.append(row)
    return rows


def episode(lib,seed,index,base,detailed=False,dispatch=True,opened=False,fast=False):
    items = [sample(seed,index,s) for s in SIDES]
    moves = schedule(items,seed,index,base,opened,dispatch)
    if fast and items[1].kind=='fruit':
        fast = False
    return execute(lib,model(items,detailed),items,moves,seed,index,fast,dispatch)
