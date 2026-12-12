"""50 Hz sensor feedback and bounded, filtered command corrections in SI units."""
import numpy as np
from sim.scene import SIDES, LIMITS, TIP
from train.grip.env import NAMES, END, STEPS, ramp
from .net import ACT, FEATURES

STRIDE = 10
TICKS = STEPS//STRIDE
assert TICKS*STRIDE == STEPS
PHASE = np.searchsorted(list(END.values()),np.arange(TICKS)*STRIDE,side='right')
ACTIVE = (PHASE>=1) & (PHASE<=7)
BLEND = (np.arange(STRIDE)+1.)[:,None,None]/STRIDE
CLOSE = ramp('close')-ramp('release')
APPROACH = ramp('descend')-ramp('retreat')
BOUNDS = np.array(LIMITS)
# Millimetres. Components are horizontal X/Y, vertical Z and total jaw gap.
SCALE = np.array([3.,3.,5.,6.])
CAP = np.array([6.,6.,14.,16.])
SLEW = np.array([.32,.32,.48,.90])


def cartesian_map(q):
    """First-order IK in the fixed-downward-wrist branch, evaluated along the nominal path."""
    a,b,c = q[:,0],q[:,1],q[:,2]
    alpha = np.arctan2(.2845,.0535)-b
    beta = np.arctan2(-.3425,.0775)-b-c
    l1,l2 = np.hypot(.0535,.2845),np.hypot(.0775,.3425)
    r2,z2 = l2*np.cos(beta),l2*np.sin(beta)
    r,z = l1*np.cos(alpha)+r2,l1*np.sin(alpha)+z2
    det = r*z2-r2*z
    if np.any(np.abs(det)<1e-5):
        raise ValueError('singular nominal path')
    jac = np.zeros((len(q),6,3))
    jac[:,0,0],jac[:,0,1] = -np.sin(a)/(r+.076),np.cos(a)/(r+.076)
    jac[:,1] = np.column_stack([-r2*np.cos(a),-r2*np.sin(a),-z2])/det[:,None]
    jac[:,2] = np.column_stack([r*np.cos(a),r*np.sin(a),z])/det[:,None]
    jac[:,4] = -jac[:,1]-jac[:,2]
    jac[:,5] = jac[:,0]
    return jac,z+.267-TIP-.097


def prepare(path,items):
    motion = path.reshape(STEPS,2,8)
    jac,height = zip(*(cartesian_map(motion[:,j]) for j in range(2)))
    # Camera observations are relative to the noisy detection and assigned target.
    start = np.array([np.add(x.xy,x.error) for x in items])
    goal = np.array([x.goal for x in items])
    expected = start+(goal-start)*ramp('carry')[:,None,None]
    return (np.stack(jac,axis=1),np.stack(height,axis=1),expected,
            motion[0,:,6:8].copy())


def sensors(items):
    x = np.zeros((2,FEATURES),np.float32)
    for j,item in enumerate(items):
        x[j,NAMES.index(item.name)] = 1.
        x[j,30] = 1.-2*j
        x[j,31:34] = np.array(item.size)*8
    return x


def observe(x,t,previous,tip_z,effort,expected,noise,rel,correction):
    """Only the last completed sample is available. No spawn error, mass or friction input."""
    x[:,34:44] = 0
    x[:,34+PHASE[t]] = 1.
    x[:,44] = t/TICKS
    x[:,45:49] = correction/CAP
    if previous is None:
        return
    mask = previous[:,4].astype(int)
    x[:,49] = mask&1
    x[:,50] = (mask>>1)&1
    x[:,51] = (mask>>2)&1
    x[:,52] = previous[:,17:19].sum(axis=1)*10
    x[:,53:55] = np.clip(-effort/32.,-1,1)
    x[:,55:57] = np.clip((previous[:,:2]+noise[:,:2]-expected)*100,-2.,2.)
    dz = previous[:,2]+noise[:,2]-tip_z
    x[:,57] = np.clip((dz-rel)*200,-2.,2.) if t>1 else 0.
    rel[:] = dz
    x[:,58:61] = np.clip(previous[:,5:8]*3,-2.,2.)
    x[:,61:63] = np.clip(previous[:,8:10]*.5,-2.,2.)
    x[:,63] = np.clip((1-previous[:,3])*10,0.,2.)


def feedback(x, phase, latent, clearance):
    """Squeeze on incipient slip, soften excess effort and ease down for release."""
    delta = np.tanh(latent)*SCALE
    both = x[:,49]*x[:,50]
    # During pickup, refine the original camera estimate. Avoid chasing dropped objects.
    if phase==1:
        delta[:,:2] += np.clip(x[:,55:57]*9.,-5.,5.)
    if phase in (5,6):
        delta[:,:2] -= both[:,None]*np.clip(x[:,55:57]*3.,-2.,2.)
    delta[:,2] += clearance
    if phase in (6,7):
        delta[:,2] -= 1.7
    if 2 <= phase <= 6:
        slip = np.clip(-x[:,57]-.06,0.,1.)
        squeeze = np.clip((x[:,53]+x[:,54])*16.-13.,-5.,12.)
        delta[:,3] += both*(squeeze-9.*slip)
    if 3 <= phase <= 6:
        single = np.abs(x[:,49]-x[:,50])
        delta[:,3] -= single*6.
    if phase == 7:
        delta[:,3] += x[:,51]*6.
    return np.clip(delta,-CAP,CAP)


def commands(plan, maps, start, last, new, opened, enabled):
    sl = slice(start,start+STRIDE)
    ctrl = plan[sl].copy().reshape(STRIDE,2,8)
    jac,height,_,pre = maps
    dz = (last+(new-last)*BLEND)*.001
    dz[:,:,:3] *= APPROACH[sl,None,None]
    dz[:,:,2] = np.maximum(dz[:,:,2],.0015-height[sl])
    ctrl[:,:,:6] += np.einsum('twij,twj->twi',jac[sl],dz[:,:,:3])
    ctrl[:,:,:6] = np.clip(ctrl[:,:,:6],BOUNDS[:,0],BOUNDS[:,1])
    if not opened:
        ctrl[:,:,6:] += dz[:,:,3,None]*CLOSE[sl,None,None]*.5
        ctrl[:,:,6:] = np.clip(ctrl[:,:,6:],.00025,pre)
    ctrl[:,~enabled] = plan[sl].reshape(STRIDE,2,8)[:,~enabled]
    return ctrl.reshape(STRIDE,16)
