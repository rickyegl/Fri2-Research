"""Constant-orientation xArm paths with arbitrary lateral or inclined approach."""
import numpy as np
from scipy.interpolate import CubicSpline

from sim.scene import LIMITS, TIP, Y


def unit(v):
    length = np.linalg.norm(v,axis=-1,keepdims=True)
    if np.any(length<1e-8):
        raise ValueError('singular direction')
    return v/length


def angles(side,xyz,approach,closing):
    """Solve the offset wrist by iterating its link-5 X axis at each knot."""
    z = unit(np.asarray(approach,float))
    y = unit(np.cross(z,closing))
    x = np.cross(y,z)
    wrist = xyz-np.array([0,Y[side],.267])-(TIP+.097)*z
    first = unit(np.cross(z,np.cross([0.,0.,-1.],z)))
    direction = np.broadcast_to(first,wrist.shape)
    a,b = np.hypot(.0535,.2845),np.hypot(.0775,.3425)
    for _ in range(36):
        joint = wrist-.076*direction
        radius = np.linalg.norm(joint[:,:2],axis=1)
        h = joint[:,2]
        c = (radius**2+h**2-a*a-b*b)/(2*a*b)
        if (np.abs(c)>1).any():
            raise ValueError('outside workspace')
        delta = -np.arccos(c)
        alpha = np.arctan2(h,radius)-np.arctan2(b*np.sin(delta),a+b*c)
        shoulder = np.arctan2(.2845,.0535)-alpha
        t = np.arctan2(-.3425,.0775)-alpha-delta
        base = np.arctan2(joint[:,1],joint[:,0])
        radial = np.column_stack((np.cos(base),np.sin(base),0*base))
        vertical = np.array([0.,0.,1.])
        z4 = -np.sin(t)[:,None]*radial-np.cos(t)[:,None]*vertical
        projected = unit(z4-(z4@z)[:,None]*z)
        if np.max(abs(projected-direction))<1.e-6:
            break
        direction = .6*projected+.4*direction
    else:
        raise ValueError('wrist did not converge')
    x4 = np.cos(t)[:,None]*radial-np.sin(t)[:,None]*vertical
    y4 = np.cross(radial,vertical)
    roll = np.arctan2(-y4@z,-x4@z)
    pitch = np.arccos(np.clip(z4@z,-1.,1.))
    yaw = np.arctan2(np.cross(z,projected)@x,projected@x)
    q = np.unwrap(np.column_stack((base,shoulder,t-shoulder,roll,pitch,yaw)),axis=0)
    for k in (0,3,5):
        q[:,k] -= 2*np.pi*np.rint(np.mean(q[:,k])/(2*np.pi))
    return q


def lateral_ik(side,xyz,approach,closing):
    """Solve every 20 ms, interpolate at the native 2 ms control period."""
    knots = np.unique(np.r_[np.arange(0,len(xyz),10),len(xyz)-1])
    path = CubicSpline(knots,angles(side,xyz[knots],approach,closing),axis=0)(np.arange(len(xyz)))
    lo,hi = np.asarray(LIMITS).T
    if not np.isfinite(path).all() or (path<lo).any() or (path>hi).any():
        raise ValueError('joint range')
    if np.abs(np.diff(path,axis=0)).max()>.018:
        raise ValueError('discontinuous wrist path')
    return path


def pinch_path(obj,j,heading,pitch,height,width,compression,*,reach=.04,center=None,arm=None):
    """Slide around the body along a fixed approach, then lift vertically."""
    from train.grip.env import ramp, STEPS
    from train.v4.plan import Move, parked
    from sim.scene import SIDES,GAP
    arm = j if arm is None else arm
    side = SIDES[arm]
    x = np.array([-np.sin(heading),np.cos(heading),0.])
    z = np.array([np.cos(heading)*np.cos(pitch),np.sin(heading)*np.cos(pitch),-np.sin(pitch)])
    center = np.asarray(obj.xy if center is None else center)
    delta = np.r_[np.asarray(obj.goal)-obj.xy,0.]
    tips = np.r_[center,height]+reach*z
    retreat = 1-ramp('descend')+ramp('retreat')
    xyz = tips + ramp('carry')[:,None]*delta - .106*retreat[:,None]*z
    xyz[:,2] += .14*(ramp('lift')-ramp('lower'))+.001*ramp('lower')
    q = lateral_ik(side,xyz,z,x)
    spread = min(GAP[side],width+.024)
    if spread<width+.002:
        raise ValueError('jaw span')
    pair = []
    for opened in (False,True):
        gap = np.full(STEPS,spread)
        if not opened:
            gap -= (spread-max(.003,width-compression))*(ramp('close')-ramp('release',.1,.8))
        moving = np.column_stack((q,gap/2,gap/2))
        idle = np.tile(parked(SIDES[1-arm]),(STEPS,1))
        path = np.column_stack((idle,moving) if arm else (moving,idle))
        pair.append(Move(path,('',side) if j else (side,''),'lateral'))
    return pair


def opposed(obj,j,yaw,span,height,squeeze,*,lift=.149,gap=.027,lead=.035):
    """Opposing exterior pads. Move in from both sides at the pickup height."""
    from sim.control import ik
    from train.grip.env import ramp,STEPS
    from train.v4.plan import Move
    axis = np.array([np.cos(yaw),np.sin(yaw)])
    sign = 1 if axis[1]>=0 else -1
    if sign<0:
        yaw += np.pi
        axis *= -1
    start = np.asarray(obj.xy)
    xy = start+(np.asarray(obj.goal)-start)*ramp('carry')[:,None]
    z = height+lift*(ramp('lift')-ramp('lower'))+.002*ramp('lower')
    entry = 1-ramp('descend')+ramp('retreat')
    pair = []
    for opened in (False,True):
        reach = span/2+gap+.012+.012+lead*entry
        if not opened:
            reach -= (.012+squeeze)*(ramp('close')-ramp('release',.12,.78))
        path = np.empty((STEPS,16))
        for k,s in enumerate(('L','R')):
            p = np.column_stack((xy+(1-2*k)*reach[:,None]*axis,z))
            path[:,8*k:8*k+6] = ik(s,p,yaw)
            path[:,8*k+6:8*k+8] = gap
        pair.append(Move(path,('', 'LR') if j else ('LR',''),'clamp'))
    return pair
