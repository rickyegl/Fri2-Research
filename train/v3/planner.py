"""Grasp candidates for native MuJoCo. No score thresholds or object states are changed."""
from dataclasses import replace
from xml.etree import ElementTree as ET
import mujoco as mj
import numpy as np

from sim.scene import SIDES, GAP, sample, scene, build
from sim.control import targets, ik
from train.grip.env import adjust, ramp, state, STEPS
from warpbench.native import score_path

APPROACH = ramp('descend')
TRANSIT = ramp('carry')
LIFT = 1-APPROACH+ramp('lift')-ramp('lower')+ramp('retreat')
LAND = ramp('lower')-ramp('retreat')
PINCH = ramp('close')-ramp('release',.18,.80)
REFINE = ramp('descend',0.,.60)
MODES = ('reference','align','gentle')
ROLLING = (0.,.00012,.0006,.0015)


def model(items,multiple,rolling=0.):
    if rolling not in ROLLING:
        raise ValueError('unknown rolling resistance')
    if not rolling:
        m = build(items)
    else:
        # Sensitivity study only. Explicit fruit/table pairs keep fingers untouched.
        root = ET.fromstring(scene(items))
        for s,it in zip(SIDES,items):
            if it.kind!='fruit':
                continue
            name = s+'skin'
            root.find(f".//body[@name='{s}item']/geom").set('name',name)
            ET.SubElement(root.find('contact'),'pair',geom1='table',geom2=name,condim='6',
                          friction=f'{it.mu} {it.mu} .002 {rolling} {rolling}',
                          solref='.006 1',solimp='.94 .98 .001')
        m = mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    if multiple:
        m.opt.enableflags |= mj.mjtEnableBit.mjENBL_MULTICCD
    return m


def observation(item,seed,index,j):
    # Sixteen independent synthetic detections, including the original noisy pose.
    # All refinements have the same sensor noise as sim.scene.sample.
    rng = np.random.default_rng([seed,index,j,3701])
    noise = rng.normal(0.,[.0025,.0025,.055],(15,3))
    error = (np.array([*item.error,item.yaw_error])+noise.sum(0))/16
    return replace(item,error=tuple(error[:2]),yaw_error=error[2])


def choice_allowed(item,arm,mode):
    if mode=='reference':
        return True
    if mode=='gentle':
        return item.kind=='fruit'
    if mode=='align':
        return (item.kind=='fruit' or
                (arm=='R' and item.kind in ('can','fold') and item.size[0] <= GAP[arm]))
    raise ValueError('unknown proposal')


def plan(arm,item,estimate,action,mode,opened):
    # Both candidates start at exactly the old hover pose. Blend to the refined
    # estimate high above the object, before either jaw can touch it.
    path = targets(arm,item,opened)
    adjust(arm,path,action,opened)
    if mode=='reference' or not choice_allowed(item,arm,mode):
        return path
    if mode=='align':
        new = targets(arm,estimate,opened)
        adjust(arm,new,action,opened)
    else:
        w,_,h = estimate.size
        start = np.array(estimate.xy)+estimate.error
        xy = start+(np.asarray(estimate.goal)-start)*TRANSIT[:,None]
        # Cover the equator, keep the pad tips off the table and seat the fruit
        # before unloading the fingers. Limit gap compression to 10 mm.
        z = .004+.145*LIFT-.0004*LAND
        q = ik(arm,np.column_stack((xy,z)),estimate.yaw+estimate.yaw_error)
        pre = min(GAP[arm],w+.023)
        gap = np.full(STEPS,pre)
        if not opened:
            gap += (w-.010-pre)*PINCH
        new = np.column_stack((q,gap*.5,gap*.5))
    if opened:
        new[:,6:] = path[:,6:]  # Preserve even the reference interpolation roundoff.
    return path+(new-path)*REFINE[:,None]


def run(lib,seed,index,base,modes,multiple=True,rolling=0.,opened=False,idle=False):
    items = [sample(seed,index,s) for s in SIDES]
    paths = []
    for j,(s,item) in enumerate(zip(SIDES,items)):
        k = state(s,item.name)
        estimate = observation(item,seed,index,j)
        paths.append(plan(s,item,estimate,int(base[k]),modes[k],opened))
    path = np.column_stack(paths)
    if idle:
        path[:] = path[0]
    m = model(items,multiple,rolling)
    d = mj.MjData(m)
    d.qpos[:16] = d.ctrl[:] = path[0]
    mj.mj_forward(m,d)
    return score_path(lib,seed,index,items,m,d,path)
