"""Physics-derived measurements. Both arms act at once, one free object per arm."""
from dataclasses import dataclass
import math
import numpy as np
import mujoco as mj
from .scene import build, sample, SIDES, DT, LIMITS
from .control import PHASES, plan

SCORE = dict(lift_m=.09, target_m=.035, min_bilateral=.9, max_tilt_deg=15.,
             rest_s=.25, max_speed_m_s=.03, max_spin_rad_s=.4, max_release_height_m=.02, max_unsupported_s=.02)
CYCLE = round(sum(d for _,d in PHASES),6)

def initial(items,disable=False):
    m=build(items)
    d=mj.MjData(m)
    ctrl=plan(items,disable)
    # Only robot initial conditions are set. Object states thereafter are solely MuJoCo's.
    d.qpos[:m.nu]=d.ctrl[:]=ctrl[0]
    mj.mj_forward(m,d)
    return m,d,ctrl

def contact_map(m):
    """Precompute pad masks (1,2), table support (4) and disallowed contact (8)."""
    codes=np.zeros((m.ngeom,m.ngeom,2),dtype=np.uint8)
    names=[m.body(i).name for i in m.geom_bodyid]
    for i,a in enumerate(names):
        for j,b in enumerate(names):
            for k,s in enumerate(SIDES):
                if not (a.startswith(s) or b.startswith(s)):continue
                if s+'item' in (a,b):
                    other=j if a==s+'item' else i
                    codes[i,j,k]={s+'pad0':1,s+'pad1':2}.get(names[other],
                                      4 if m.geom(other).name=='table' else 8)
                else:codes[i,j,k]=8
    return codes

@dataclass
class Score:
    rise: float=0.
    hold_min: float=math.inf
    both: int=0
    frames: int=0
    stable: int=0
    collision: str=''
    min_gap: float=math.inf
    early_touch: bool=False
    unsupported: int=0
    dropped: bool=False
    peak_speed: float=0.
    peak_joint_excursion: float=0.
    bad: bool=False

    def result(self,s,item,index,seed,pos):
        bilateral=self.both/max(1,self.frames)
        lifted=self.hold_min>=SCORE['lift_m'] and bilateral>=SCORE['min_bilateral']
        distance=math.dist(pos[:2],item.goal)
        settled=self.stable>=round(SCORE['rest_s']/DT)
        reason=('unstable_simulation' if self.bad else
                'collision' if self.collision else
                'joint_limit' if self.peak_joint_excursion>.01 else
                'no_lift' if self.rise<SCORE['lift_m'] else
                'lost_grip' if not lifted else
                'premature_release' if self.dropped else
                'outside_target' if distance>SCORE['target_m'] else
                'unstable_placement' if not settled else 'success')
        return dict(seed=seed,scene=index,arm=s,**item.record(),success=reason=='success',
                    outcome=reason,collision=self.collision,early_touch=self.early_touch,
                    premature_release=self.dropped,
                    sustained_lift=bool(lifted),bilateral_fraction=round(bilateral,5),
                    peak_rise_m=round(self.rise,6),min_carry_rise_m=round(self.hold_min,6),
                    final_error_m=round(distance,6),final_xyz=pos.tolist(),
                    stable_s=round(self.stable*DT,5),min_gap_m=round(self.min_gap,6),
                    peak_joint_rad_s=round(self.peak_speed,5),
                    joint_violation_rad=round(self.peak_joint_excursion,6))

def episode(seed,index,disable=False,callback=None):
    items=[sample(seed,index,s) for s in SIDES]
    m,d,ctrl=initial(items,disable)
    lookup=contact_map(m)
    scores=[Score(),Score()]
    ids=[m.body(s+'item').id for s in SIDES]
    positions=[d.xpos[i] for i in ids]
    qvel=[d.qvel[m.joint(s+'free').dofadr[0]:][:6] for s in SIDES]
    start_z=[item.size[2]/2 for item in items]
    n=0
    bounds=np.array(LIMITS)
    for phase,seconds in PHASES:
        for _ in range(round(seconds/DT)):
            d.ctrl[:]=ctrl[n]
            mj.mj_step(m,d)
            if callback:callback(m,d,n,phase)
            n+=1
            # The contact array and xpos describe the same solved configuration.
            flags=[0,0]
            for ci,(a,b) in enumerate(d.contact.geom):
                l,r=lookup[a,b]
                flags[0]|=int(l)
                flags[1]|=int(r)
                if l==8 or r==8:
                    for k,flag in enumerate((l,r)):
                        if flag==8 and not scores[k].collision:
                            scores[k].collision='/'.join(m.geom(g).name or
                                m.body(m.geom_bodyid[g]).name for g in (a,b))
            for j,(score,flag,p,item) in enumerate(zip(scores,flags,positions,items)):
                dh=float(p[2]-start_z[j])
                score.rise=max(score.rise,dh)
                if phase=='descend' and flag&3:score.early_touch=True
                if phase in ('hold','carry'):
                    score.frames+=1
                    score.both+=int((flag&3)==3 and not (flag&4))
                    score.hold_min=min(score.hold_min,dh)
                if phase in ('lower','release'):
                    if dh>SCORE['max_release_height_m'] and flag&3!=3:
                        score.unsupported+=1
                        if score.unsupported*DT>SCORE['max_unsupported_s']:score.dropped=True
                    else:score.unsupported=0
                if phase=='rest':
                    v=qvel[j]
                    stable=(flag==4 and math.dist(p[:2],item.goal)<=SCORE['target_m']
                            and d.xmat[ids[j],8]>=math.cos(math.radians(SCORE['max_tilt_deg']))
                            and np.linalg.norm(v[:3])<=SCORE['max_speed_m_s']
                            and np.linalg.norm(v[3:])<=SCORE['max_spin_rad_s'])
                    score.stable=score.stable+1 if stable else 0
                score.min_gap=min(score.min_gap,float(d.qpos[8*j+6]+d.qpos[8*j+7]))
                q=d.qpos[8*j:8*j+6]
                score.peak_joint_excursion=max(score.peak_joint_excursion,
                    float(np.max(q-bounds[:,1])),float(np.max(bounds[:,0]-q)))
                score.peak_speed=max(score.peak_speed,float(np.max(abs(d.qvel[8*j:8*j+6]))))
    mj.mj_forward(m,d)
    if d.warning.number.any() or not np.isfinite(d.qpos).all() or abs(d.time-CYCLE)>1e-6:
        for score in scores:score.bad=True
    return [sc.result(s,item,index,seed,p) for sc,s,item,p in zip(scores,SIDES,items,positions)]
