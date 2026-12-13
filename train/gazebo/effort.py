"""Simulation-only pre-lift check and optional two-finger force regulation."""
import numpy as np

from sim.scene import DT, GAP, SIDES
from train.grip.env import smooth
from train.v4.world import mapping, step
from warpbench.native import PHASE

LIFT = int(np.flatnonzero(PHASE=='lift')[0])
SAMPLE = round(.010/DT)
# Simulation parameters in newtons and metres. No motor-current calibration.
MIN_LOAD = 2.
MAX_TRAVEL = .006
MAX_CHECKS = 8
INCREMENT = .0015


def remaining_closure(clock, lift):
    releasing = clock[lift:] == 'release'
    return 1-smooth(np.cumsum(releasing)/releasing.sum())


def signals(data,arms,direction,*,bilateral=False):
    """Aggregate the two independent simulated slides into one drive."""
    effort = data.actuator_force.reshape(2,8)[arms,6:8]
    gap = data.qpos[:16].reshape(2,8)[arms,6:8].sum(axis=1)
    speed = data.qvel[:16].reshape(2,8)[arms,6:8].sum(axis=1)
    if bilateral:
        return 2*np.min(direction*effort,axis=1),gap,speed
    return direction*effort.sum(axis=1),gap,speed


def loaded(sample):
    load,gap,speed = sample
    return (load>=MIN_LOAD)&(gap>.001)&(abs(speed)<.035)


def adjustment(samples,remaining):
    """Require concurrent sustained resistance, advance only unloaded hands."""
    if any(not np.isfinite(np.asarray(s)).all() for s in samples):
        return 'invalid',np.zeros_like(remaining)
    stable = loaded(samples[0]) & loaded(samples[1])
    if stable.all():
        return 'ready',np.zeros_like(remaining)
    # Let ambiguous readings settle before applying further correction.
    free = (samples[1][0]<MIN_LOAD)&(abs(samples[1][2])<.015)
    delta = np.where(free,np.minimum(INCREMENT,remaining),0.)
    if np.any(free & (remaining<=1e-9)):
        return 'unconfirmed',np.zeros_like(remaining)
    return 'checking',delta


# MuJoCo slide force target, below the simulated 32 N actuator limit.
TARGET_N = 30.
RATE = .0005  # maximum command change per finger per 10 ms
GAIN = .00018  # metres per newton per sample


def correction(load,offset,limit):
    """Common inward adjustment, bounded relative to the confirmed pickup."""
    if not np.isfinite(load):
        raise ValueError('nonfinite simulated finger load')
    if load < MIN_LOAD/2:
        # Never chase a lost object by continuing to close on empty space.
        return offset
    delta = min(RATE,max(-RATE,(TARGET_N-load)*GAIN))
    return min(limit,max(0.,offset+delta))


def regulate(advance,d,carry,phases,arm,travel,start):
    """Read only the active slide actuators. Keep wrist motion and clock fixed."""
    ix = slice(8*arm+6,8*arm+8)
    fixed = start == 'fixed'
    begin = int(np.flatnonzero(phases==('lift' if fixed else start))[0])
    release = int(np.flatnonzero(phases=='release')[0])
    if begin:
        advance(carry[:begin])
    limit = max(0.,min(MAX_TRAVEL-travel,float(carry[begin:release,ix].min())-.0015))
    offset = peak = 0.
    low = samples = 0
    fraction = np.arange(1,SAMPLE+1)[:,None]/SAMPLE
    for i in range(begin,release,SAMPLE):
        block = carry[i:min(i+SAMPLE,release)]
        if fixed:
            # Comparison only. Roughly 5 N extra at the nominal 2200 N/m stiffness.
            updated = min(limit,.00225,offset+RATE)
        else:
            load = -float(d.actuator_force[ix].max())
            low += int(load < MIN_LOAD/2)
            updated = correction(load,offset,limit)
        block[:,ix] -= offset+(updated-offset)*fraction[:len(block)]
        offset = min(limit,offset+(updated-offset)*len(block)/SAMPLE)
        peak = max(peak,offset)
        samples += int(not fixed)
        advance(block)
    # Smoothly unwind the final correction during commanded release.
    carry[release:,ix] -= offset*remaining_closure(phases,release)[:,None]
    advance(carry[release:])
    return dict(regulation_samples=samples,low_samples=low,
                peak_correction_mm=round(peak*1000,4))


def run(lib,m,d,move,bodies,*,clock=PHASE,grip_mode=None):
    """Pause at pickup, then carry only after every assigned hand is loaded."""
    path = move.path
    lift = int(np.flatnonzero(clock=="lift")[0])
    bilateral = move.strategy in ("analytical","ggx")
    arms = [i for i,s in enumerate(SIDES) if s in ''.join(move.owners)]
    # Exterior clamps use the outer pad surfaces. Increasing the finger
    # spread moves those surfaces toward the object between the hands.
    direction = 1 if move.strategy=='clamp' else -1
    indices = np.array([[8*i+6,8*i+7] for i in arms])
    nominal = path[lift-1,indices]
    limit = np.array([GAP[SIDES[i]]/2 for i in arms]) if direction>0 else (.0015 if bilateral else .00025)
    remaining = np.clip(direction*(limit-nominal[:,0]),0.,MAX_TRAVEL)
    travel = np.zeros(len(arms))
    if grip_mode is not None and (not bilateral or len(arms)!=1 or
                                      grip_mode not in ('lift','lower','fixed')):
        raise ValueError('expected a selector grasp and lift, lower or fixed mode')
    if grip_mode and np.allclose(nominal,path[0,indices]):
        raise ValueError('cannot regulate a no-squeeze trajectory')
    lookup = mapping(m,move)
    hits = ['','']
    chunks = []

    def advance(ctrl):
        trace,contact = step(lib,m,d,ctrl,move,bodies,lookup=lookup)
        chunks.append(trace)
        for j in range(2):
            hits[j] = hits[j] or contact[j]

    advance(path[:lift-2*SAMPLE])
    block = path[lift-2*SAMPLE:lift]
    for attempt in range(MAX_CHECKS+1):
        samples = []
        for ctrl in np.split(block,2):
            advance(ctrl)
            samples.append(signals(d,arms,direction,bilateral=bilateral))
        state,delta = adjustment(samples,remaining)
        if state!='checking' or attempt==MAX_CHECKS:
            break
        # Ramp for 20 ms and check two successive 10 ms settling windows.
        block = np.tile(path[lift-1],(4*SAMPLE,1))
        fraction = np.linspace(0.,1.,2*SAMPLE+1)[1:,None]
        block[:2*SAMPLE,indices] = nominal+direction*(travel+fraction*delta)[:,:,None]
        travel += delta
        remaining -= delta
        block[2*SAMPLE:,indices] = nominal+direction*travel[:,None]
        advance(block[:2*SAMPLE])
        block = block[2*SAMPLE:]
    if state=='checking':
        state = 'unconfirmed'
    extra = attempt*4*SAMPLE
    diagnostics = {}
    if state=='ready':
        carry = path[lift:].copy()
        if travel.any():
            carry[:,indices] += direction*(remaining_closure(clock,lift)[:,None]*travel)[:,:,None]
        if grip_mode is None:
            advance(carry)
        else:
            diagnostics = regulate(advance,d,carry,clock[lift:],arms[0],travel[0],grip_mode)
    info = dict(effort_state=state,extra_steps=extra,**diagnostics,
                max_adjustment_mm=round(float(travel.max()*1000),3))
    return np.concatenate(chunks),hits,info
