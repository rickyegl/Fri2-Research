"""Simulation-only pre-lift check using one motor-effort proxy per gripper."""
import numpy as np

from sim.scene import DT, GAP, SIDES
from train.grip.env import smooth
from train.v4.world import step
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


def run(lib,m,d,move,bodies,*,clock=PHASE):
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
    hits = ['','']
    chunks = []

    def advance(ctrl):
        trace,contact = step(lib,m,d,ctrl,move,bodies)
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
    if state=='ready':
        carry = path[lift:].copy()
        if travel.any():
            carry[:,indices] += direction*(remaining_closure(clock,lift)[:,None]*travel)[:,:,None]
        advance(carry)
    info = dict(effort_state=state,extra_steps=extra,
                max_adjustment_mm=round(float(travel.max()*1000),3))
    return np.concatenate(chunks),hits,info
