"""Stationary pick/place controller shared by replay and MoveIt."""
from dataclasses import dataclass
from time import monotonic
from math import isfinite
import itertools
import numpy as np
from .grasp import require, Reject, propose, fit

@dataclass(frozen=True)
class Job:
    label: str
    surface: float
    destination: tuple  # target footprint center xyz at supporting plane
    mass: float         # conservative upper bound including contents
    clearance: float
    max_age: float
    pad_limit: float
    slip_limit: float
    tolerance: float

    def __post_init__(self):
        require(len(self.destination)==3 and np.isfinite(self.destination).all()
                and isfinite(self.surface) and all(isfinite(x) and x>0 for x in (
                self.mass,self.clearance,self.max_age,self.pad_limit,self.slip_limit,
                self.tolerance)), 'invalid job')

@dataclass
class Observation:
    cloud: np.ndarray
    confidence: float
    stamp: float
    patch: object = None

@dataclass(frozen=True)
class Waypoint:
    stage: str
    xyz: tuple
    yaw: float
    loaded: bool

def fresh(stamp,now,age):
    require(0<=now-stamp<=age,'stale or future observation')

def path(job,obs,g):
    c,_,size,height=fit(obs.cloud,job.surface)
    source=np.array([*c,job.surface])
    delta=np.asarray(job.destination)-source
    pick=np.array(g.contact)
    place=pick+delta
    # Tool yaw is unchanged throughout. Keep the grasp offset when placing.
    above=max(pick[2],place[2])+job.clearance
    def up(p):return (*p[:2],above)
    stages=[('approach',up(pick),False),('grasp',pick,False),
            ('probe',pick+[0,0,min(.012,job.clearance*.5)],True),
            ('lift',up(pick),True),('carry',up(place),True),
            ('place',place,True),('retreat',up(place),False)]
    # Cylinder enclosing the observed horizontal footprint, offset relative to TCP.
    payload=dict(offset=tuple(source+[0,0,height/2]-pick),
                 height=float(height),radius=float(np.linalg.norm(size)/2))
    return [Waypoint(s,tuple(p),g.yaw,loaded) for s,p,loaded in stages],payload

def contact(sample,job,grasp,now):
    fresh(sample['stamp'],now,job.max_age)
    values=[sample[k] for k in ('left_n','right_n','slip','gap')]
    require(np.isfinite(values).all() and min(values[:2])>0 and max(values[:2])<=job.pad_limit
            and 0<=sample['slip']<=job.slip_limit and 0<sample['gap']<=grasp.opening
            and abs(sample['gap']-grasp.width)<=job.tolerance,
            'unstable grasp')

def transfer(job,hands,io,ranker=None,clock=monotonic):
    """io.plan must validate the complete approach/carry/release path before execution."""
    events=[]
    chosen=None
    started=clock()
    closed=False
    try:
        obs=io.scan()
        fresh(obs.stamp,clock(),job.max_age)
        candidates=propose(obs.cloud,job.label,job.surface,hands,job.mass,obs.confidence,
                           part=obs.patch,ranker=ranker)
        for g in itertools.islice(candidates,8):
            poses,body=path(job,obs,g)
            traj=io.plan(g,poses,body)
            if traj is None:continue
            require(len(traj)==len(poses),'partial plan')
            chosen=g
            break
        require(chosen is not None,'no feasible complete path')
        io.jaw(g.arm,g.opening)
        for p,t in zip(poses,traj):
            if p.stage in ('approach','grasp'):
                # Reobserve the target before descending. Reject changes instead of
                # using a stale cached plan or counting a blind retry as a success.
                current=io.scan()
                fresh(current.stamp,clock(),job.max_age)
                new=propose(current.cloud,job.label,job.surface,{g.arm:hands[g.arm]},
                            job.mass,current.confidence,part=current.patch)
                require(any(np.linalg.norm(np.subtract(n.contact,g.contact))<=job.tolerance
                    and abs(np.sin(n.yaw-g.yaw))<=.1
                    and abs(n.width-g.width)<=job.tolerance for n in new),'target moved')
            if p.loaded: contact(io.contact(g.arm),job,g,clock())
            io.move(t)
            events.append(p.stage)
            if p.stage=='grasp':
                closed=True
                io.jaw(g.arm,0.)
            if p.loaded: contact(io.contact(g.arm),job,g,clock())
            if p.stage=='place': io.jaw(g.arm,g.opening)
        result=io.verify()
        fresh(result['stamp'],clock(),job.max_age)
        require(np.shape(result['xyz'])==(3,) and result['label']==job.label and result['stable'] is True and
                np.linalg.norm(np.subtract(result['xyz'],job.destination))<=job.tolerance,
                'unverified destination')
        error=None
    except Exception as exc:
        io.halt()
        error=str(exc) or type(exc).__name__
    return dict(ok=error is None,destination_verified=error is None,label=job.label,
                error=error,closed=closed,events=events,elapsed_s=clock()-started,
                arm=chosen.arm if chosen else None,features=chosen.features if chosen else None)
