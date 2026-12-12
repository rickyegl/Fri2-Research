"""One shared plate, two opposing rim grasps, one placement per cycle."""
import numpy as np
import mujoco as mj
from sim.scene import SIDES, sample
from sim.trial import initial, CYCLE
from sim.control import ik
from train.grip.env import ramp, STEPS
from warpbench.native import recorder, reduce_trace, PHASE


def commands(item, opened=False, *, tip_height=.008, inset=.003):
    """Pick a diametrically opposed pair of facets closest to the line of the bases."""
    if item.name != 'plate':
        raise ValueError('expected a plate')
    yaw = item.yaw + item.yaw_error
    angle = yaw + np.rint((np.pi/2-yaw)/(np.pi/6))*(np.pi/6)
    reach = (item.size[0]/2-inset)*np.array([np.cos(angle), np.sin(angle)])
    start = np.asarray(item.xy)+item.error
    xy = start + (np.asarray(item.goal)-start)*ramp('carry')[:,None]
    z = (tip_height + .145*(1-ramp('descend')+ramp('lift')-ramp('lower')+ramp('retreat'))
         +.001*(ramp('lower')-ramp('retreat')))
    gap = np.full(STEPS,.029)
    if not opened:
        gap -= .0285*(ramp('close')-ramp('release',.10,.76))
    path = np.empty((STEPS,16))
    for j,s in enumerate(SIDES):
        q = ik(s,np.column_stack((xy+(1-2*j)*reach,z)),angle)
        path[:,8*j:8*j+6] = q
        path[:,8*j+6:8*j+8] = gap[:,None]/2
    return path


def shared_map(m, owner):
    """Both channels score the same free body. Non-target contacts with either arm fail."""
    lookup = np.zeros((m.ngeom,m.ngeom,2),np.uint8)
    ids = m.geom_bodyid
    arm = {m.body(s+n).id:j for j,s in enumerate(SIDES)
           for n in ('base','1','2','3','4','5','6','palm','pad0','pad1')}
    pads = {m.geom(s+'pad'+str(i)).id:(j,1<<i) for j,s in enumerate(SIDES) for i in range(2)}
    target = m.body(owner+'item').id
    table = m.geom('table').id
    for a in range(m.ngeom):
        for b in range(a+1,m.ngeom):
            if target in (ids[a],ids[b]):
                other = b if ids[a]==target else a
                if other in pads:
                    j,bit = pads[other]
                    lookup[a,b,j] = bit
                else:
                    lookup[a,b] = 4 if other==table else 8
            elif ids[a] in arm or ids[b] in arm:
                lookup[a,b] = 8
            lookup[b,a] = lookup[a,b]
    return lookup


def trial(lib,seed,index,owner,opened=False,solo=False):
    j = SIDES.index(owner)
    items = [sample(seed,index,s) for s in SIDES]
    item = items[j]
    m,d,path = initial(items)
    m.opt.enableflags |= mj.mjtEnableBit.mjENBL_MULTICCD
    try:
        if solo:
            if opened:
                raise ValueError('use the shared open control')
            other = slice(8,16) if owner=='L' else slice(0,8)
            path[:,other] = path[0,other]
        else:
            path = commands(item,opened)
    except ValueError as error:
        if str(error) not in ('outside vertical workspace','joint range'):
            raise
        return dict(seed=seed,scene=index,arm=owner,name='plate',success=False,
                    outcome='unreachable',sustained_lift=False,collision='',four_pad_fraction=0.)
    d.qpos[:16] = d.ctrl[:] = path[0]
    mj.mj_forward(m,d)
    lookup = shared_map(m,owner)
    body = np.full(2,m.body(owner+'item').id,np.int32)
    hit = np.full((2,2),-1,np.int32)
    trace = np.empty((STEPS,2,25))
    if recorder(lib)(m._address,d._address,STEPS,path.ctypes.data,lookup.ctypes.data,
                     body.ctypes.data,hit.ctypes.data,trace.ctypes.data):
        raise RuntimeError('invalid MuJoCo layout')
    mj.mj_forward(m,d)
    if d.warning.number.any() or not np.isfinite(trace).all() or abs(d.time-CYCLE)>1e-6:
        raise RuntimeError('unstable simulation')
    # The original recorder splits qvel by object index, even with a repeated body id.
    # Fold both contact masks into the owner's trace and audit both arms' joint limits.
    f = trace[:,:,4].astype(int)
    pads = f[:,j] if solo else f[:,0]&f[:,1]
    flags = (pads&3) | ((f[:,0]|f[:,1])&12)
    pair = '' if hit[0,0]<0 else '/'.join(m.geom(g).name or m.body(m.geom_bodyid[g]).name for g in hit[0])
    trace[:,:,4] = flags[:,None]
    scores = [reduce_trace(trace[:,k],item,pair,False) for k in (0,1)]
    score = scores[j]
    score.peak_joint_excursion = max(x.peak_joint_excursion for x in scores)
    score.peak_speed = max(x.peak_speed for x in scores)
    score.early_touch = bool(np.any(f[PHASE=='descend']&3))
    row = score.result(owner,item,index,seed,d.xpos[body[j]])
    if not solo:
        row['four_pad_fraction'] = row.pop('bilateral_fraction')
    return row
