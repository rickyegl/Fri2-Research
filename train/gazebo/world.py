"""Import pinned world objects, preserving their rigid-body frame and inertia."""
from dataclasses import replace
import json
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from sim.scene import Item, SIDES, add, scene
from .assets import CACHE


def load(name,cache=CACHE):
    with np.load(cache/(name+'.npz')) as data:
        meta = json.loads(str(data['meta']))
        parts = [data[f'part{i}'] for i in range(meta['parts'])]
        return meta,data['v'],data['f'],parts


def scenario(meta,seed,i):
    j = i%2
    rng = np.random.default_rng([seed,i,243])
    sign = 1-2*j
    start = (rng.uniform(.386,.425),sign*rng.uniform(.260,.300))
    goal = (rng.uniform(.395,.46),sign*rng.uniform(.035,.090))
    item = Item(meta['name'],'box',tuple(meta['size']),meta['kg'],rng.uniform(.42,1.12),
                start,goal,rng.uniform(-np.pi,np.pi),(0.,0.),0.)
    other = replace(item,name='distractor',size=(.04,.04,.05),kg=.08,
                    xy=(.48,-sign*.42),goal=(.48,-sign*.42))
    return ([item,other] if not j else [other,item]),j


def model(asset,items,j):
    meta,v,f,parts = asset
    root = ET.fromstring(scene(items))
    s = SIDES[j]
    body = root.find(f".//body[@name='{s}item']")
    for g in body.findall('geom'):
        body.remove(g)
    add(body,'inertial',mass=meta['kg'],pos=meta['com'],fullinertia=meta['inertia'])
    # Group 5 is the original triangle surface for stereo. It never participates
    # in collisions. Only the pieces below touch the pads or table.
    add(root.find('asset'),'mesh',name='surface',vertex=v.ravel(),face=f.ravel(),inertia='shell')
    add(body,'geom',type='mesh',mesh='surface',group=5,contype=0,conaffinity=0,
        rgba=(.22,.56,.78,1),mass=0)
    for k,verts in enumerate(parts):
        add(root.find('asset'),'mesh',name=f'shape{k}',vertex=verts.ravel())
        add(body,'geom',type='mesh',mesh=f'shape{k}',group=4,priority=1,condim=4,
            friction=(items[j].mu,.002,.00012),rgba=(.5,.5,.5,.01),mass=0)
    m = mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    m.opt.enableflags |= mj.mjtEnableBit.mjENBL_MULTICCD
    return m


def reset(m,items,j):
    item = items[j]
    a = item.yaw/2
    start = 16+7*j
    m.qpos0[start:start+7] = (*item.xy,item.size[2]/2+.001,np.cos(a),0,0,np.sin(a))
    m.geom_friction[m.geom_group==4,0] = item.mu
    m.site(SIDES[j]+'goal').pos[:2] = item.goal


def cavity(m,j):
    """Distance from top to center floor in view and contact models."""
    d = mj.MjData(m)
    mj.mj_forward(m,d)
    center = d.xpos[m.body(SIDES[j]+'item').id]
    heights = []
    for group in (5,4):
        ids = np.full(1,-1,np.int32)
        mask = np.zeros(6,np.uint8)
        mask[group] = 1
        height = mj.mj_ray(m,d,np.array([*center[:2],.6]),np.array([0.,0.,-1.]),
                           mask,1,-1,ids)
        heights.append(None if height<0 else round(1000*(2*center[2]-.001-(.6-height)),2))
    return heights
