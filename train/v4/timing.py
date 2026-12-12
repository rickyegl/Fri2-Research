"""Optional retiming in real 2 ms steps. Same lift, hold, release and rest criteria."""
import math
import numpy as np
from sim.control import PHASES
from sim.scene import LIMITS, DT
from sim.trial import SCORE, Score
from warpbench.native import PHASE, reduce_trace

# Keep contact closure, hold, release and the whole final stability window.
FAST = dict(settle=.12, descend=.50, lift=.48, carry=.60, lower=.50, retreat=.37, rest=.32)
CLOCK = np.concatenate([np.repeat(s,round(FAST.get(s,sec)/DT)) for s,sec in PHASES])


def retime(path):
    # Each stage keeps both boundary poses. Moving stage starts interpolate
    # from the last command of the preceding stage.
    parts=[]
    for name,_ in PHASES:
        ix = np.flatnonzero(PHASE==name)
        if name not in FAST:
            parts.append(path[ix])
            continue
        n = round(FAST[name]/DT)
        pos = ix[0]-1+np.arange(1,n+1)*len(ix)/n
        lo = np.floor(pos).astype(int)
        hi = np.ceil(pos).astype(int)
        parts.append(path[lo]+(pos-lo)[:,None]*(path[hi]-path[lo]))
    return np.concatenate(parts)


def score(t,item,pair,clock):
    if clock is PHASE:
        return reduce_trace(t,item,pair,False)
    # Do not stretch samples or extend the contact interval for scoring.
    rise = t[:,2]-item.size[2]/2
    f = t[:,4].astype(int)
    carry = np.isin(clock,['hold','carry'])
    both = f&3==3
    gaps = ((rise>SCORE['max_release_height_m']) & ~both)[np.isin(clock,['lower','release'])]
    good = np.flatnonzero(np.r_[True,~gaps,True])
    lo,hi=np.array(LIMITS).T
    angles=t[:,11:17]
    final=t[clock=='rest']
    ok=((final[:,4]==4)&(np.linalg.norm(final[:,:2]-item.goal,axis=1)<=SCORE['target_m'])
        &(final[:,3]>=math.cos(math.radians(SCORE['max_tilt_deg'])))
        &(np.linalg.norm(final[:,5:8],axis=1)<=SCORE['max_speed_m_s'])
        &(np.linalg.norm(final[:,8:11],axis=1)<=SCORE['max_spin_rad_s']))
    return Score(rise=max(0.,float(rise.max())),hold_min=float(rise[carry].min()),
                 both=int((carry&both&((f&4)==0)).sum()),frames=int(carry.sum()),
                 stable=len(ok)-int(np.flatnonzero(np.r_[True,~ok])[-1]),collision=pair,
                 min_gap=float(t[:,17:19].sum(1).min()),early_touch=bool((f[clock=='descend']&3).any()),
                 dropped=bool((np.diff(good).max()-1)*DT>SCORE['max_unsupported_s']),
                 peak_joint_excursion=max(0.,float((angles-hi).max()),float((lo-angles).max())),
                 peak_speed=float(abs(t[:,19:25]).max()))
