"""Select a feasible parallel, single-arm or shared transfer from noisy detections."""
from dataclasses import dataclass, replace
import numpy as np
from sim.scene import GAP, SIDES, DT
from sim.control import ik
from train.grip.env import state, smooth, ramp, STEPS
from train.v3 import planner, plate
from .clearance import clear

# Frozen V3 choices from validation seed 973000.
ALIGN = {('R','pringles'),('L','apple'),('L','peach'),('R','peach'),('L','mangostane')}


@dataclass
class Move:
    path: np.ndarray
    # Each entry identifies the gripper(s) assigned to the corresponding scene object.
    owners: tuple
    strategy: str


def local_path(arm,item,estimate,base,opened,refine=False):
    if refine and item.kind in ('fruit','fold','can','cup','box'):
        item = estimate
    mode = 'align' if (arm,item.name) in ALIGN else 'reference'
    return planner.plan(arm,item,estimate,int(base[state(arm,item.name)]),mode,opened)


def side_clamp(estimate,opened,compression=.0045,variant='direct',tangent=0.):
    """Use the exterior of one pad per hand, with the jaws held at constant width."""
    x,y,h = estimate.size
    yaw = estimate.yaw+estimate.yaw_error
    if estimate.kind=='can':
        angle = np.pi/2
        width = x
    else:
        k = int(np.rint((np.pi/2-yaw)/(np.pi/2)))
        angle = yaw+k*np.pi/2
        # At an oblique approach the wrists converge. Prefer the longer
        # span if it can provide a wider lateral corridor for both arms.
        if variant in ('orthogonal','orthogonal_extended'):
            step = 1 if angle<np.pi/2 else -1
            angle += step*np.pi/2
            k += step
        elif k%2==0 and angle>2.04 and variant=='direct':
            angle -= np.pi/2
            k -= 1
        width = y if k%2 else x
    axis = np.array([np.cos(angle),np.sin(angle)])
    start = np.asarray(estimate.xy)+estimate.error
    xy = start+(np.asarray(estimate.goal)-start)*ramp('carry')[:,None]
    # Slide the two contacts together along the same parallel edges.
    # Retain opposing normals and compensate the offset at the destination.
    xy += tangent*np.array([-axis[1],axis[0]])
    z = max(.006,h-.075)+.145*planner.LIFT+.001*planner.LAND
    half_gap = .039 if variant in ('extended','orthogonal_extended') else .027
    edge = width/2+half_gap+.012
    squeeze = np.zeros(STEPS) if opened else ramp('close')-ramp('release')
    reach = edge+.012-(.012+compression)*squeeze
    result = np.empty((STEPS,16))
    for j,s in enumerate(SIDES):
        offset = (1-2*j)*reach[:,None]*axis
        result[:,8*j:8*j+6] = ik(s,np.column_stack((xy+offset,z)),angle)
        result[:,8*j+6:8*j+8] = half_gap
    return result


def parked(s):
    sign = 1 if s=='L' else -1
    return np.r_[ik(s,(.26,sign*.48,.23),0.),GAP[s]/2,GAP[s]/2]


def transfer(i,item,estimate,base,opened,shared,variant,tangent):
    owner = SIDES[i]
    def move(path,who,label):
        return Move(path,(who,'') if i==0 else ('',who),label)
    if item.name=='plate':
        try:
            return move(plate.commands(estimate,opened),'LR','rim')
        except ValueError:
            pass
    if shared and variant!='single':
        if variant=='cross':
            path = local_path('L',item,estimate,base,opened,True)
            return move(np.column_stack((path,np.tile(parked('R'),(STEPS,1)))),'L','cross')
        return move(side_clamp(estimate,opened,variant=variant,tangent=tangent),'LR','clamp')
    path = local_path(owner,item,estimate,base,opened,True)
    rest = np.tile(parked(SIDES[1-i]),(STEPS,1))
    return move(np.column_stack((path,rest) if not i else (rest,path)),owner,'single')


def palm_clearance(it):
    """Raise the planned contact height 3 mm for tall, narrow cans."""
    w,l,h = it.size
    if it.kind=='can' and w<.06 and h>2.3*w:
        return replace(it,size=(w,l,h+.003))
    return it


def schedule(items,seed,index,base,opened=False,dispatch=True,*,observations=None,guard=False):
    if observations is None:
        estimates = [planner.observation(it,seed,index,i) for i,it in enumerate(items)]
    else:
        # Use the same external frame throughout, including routing and hover.
        items = estimates = observations
    if guard and (not dispatch or observations is None):
        raise ValueError('clearance guard needs measured poses and dispatch')
    if guard:
        items = estimates = [palm_clearance(it) for it in estimates]
    r = items[1]
    # Check spare jaw travel along the estimated closing axis.
    direct = r.kind in ('fruit','box','fold','can')
    spare = GAP['R']-r.size[0]
    # On nearly round fruit the minor axis is weakly constrained. Reserve
    # 3 mm on each side before preferring the narrower hand.
    round_fruit = r.kind=='fruit' and r.size[1]/r.size[0]<1.03
    cross_first = guard and direct and spare<(.006 if round_fruit else .004)
    wide = r.kind in ('fold','can') and r.size[0] > GAP['R']-.009
    can_parallel = not wide and all(it.name!='plate' for it in items)
    def parallel():
        paths = [local_path(s,it,estimates[i],base,opened,dispatch) for i,(s,it) in enumerate(zip(SIDES,items))]
        return [Move(np.column_stack(paths),('L','R'),'parallel')]
    if not dispatch or (can_parallel and not cross_first):
        return parallel()
    # Take the less stable object first. In a tie clear the simple transfer first.
    order = sorted(range(2),key=lambda i:(items[i].kind!='fruit',items[i].size[2]>.145,
                                         items[i].name=='plate',i))
    options = []
    if wide:
        options.extend([('direct',0.),('extended',0.)])
        if r.kind=='fold':
            options.append(('orthogonal',0.))
            options.extend(('extended',t) for t in (.012,-.012,.024,-.024))
        options.append(('cross',0.))
    if guard and wide and r.kind=='fold' and spare<.003:
        # Maintain the same opposed contacts but give the wrists more room.
        options.append(('orthogonal_extended',0.))
    if cross_first and not wide and r.size[0]<=GAP['L']-.003:
        options.append(('cross',0.))
    if not guard or not direct or spare>=.003:
        options.append(('single',0.))
    for variant,tangent in options:
        if variant=='single' and can_parallel:
            return parallel()
        try:
            pair = [[transfer(i,items[i],estimates[i],base,control,(wide or cross_first) and i==1,variant,tangent)
                     for i in order] for control in (False,True)]
        except ValueError as e:
            if str(e) not in ('outside vertical workspace','joint range'):
                raise
            continue
        first,second = pair[0]
        transition = bridge(first.path[-1],second.path[0])
        if clear(first.path,transition,second.path,pair[1][0].path,pair[1][1].path):
            return pair[int(opened)]
    # A blocked scene consumes a cycle and both attempts. No retry or substitution.
    rest = np.tile(np.r_[parked('L'),parked('R')],(STEPS,1))
    return [Move(rest,('L','R'),'blocked')]


def bridge(start,end):
    # Minimum-jerk joint interpolation, peak target velocity <= 3 rad/s for each joint.
    delta = (end-start).reshape(2,8)
    duration = max(.70,1.875*np.max(abs(delta[:,:6]))/3,1.875*np.max(abs(delta[:,6:]))/.14)
    n = int(np.ceil(duration/DT))
    return start+smooth(np.arange(1,n+1)/n)[:,None]*(end-start)
