"""Rigid, hollow plate scenarios. All profile dimensions below are millimetres."""
from dataclasses import dataclass, replace
from math import pi, tan
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from sim.scene import SIDES, add, sample, scene


@dataclass(frozen=True)
class Profile:
    name: str
    diameter: int
    grams: int
    mu: float
    # (distance inward from outer edge, top height, vertical section thickness)
    # The first sample is also the edge of the flat central disk.
    sections: tuple

    @property
    def height(self):
        return self.sections[-1][1]


PROFILES = (
    Profile('proxy', 202, 290, .78, ((6,6,6),(0,21,6))),
    Profile('raised_side', 190, 275, .76, ((9,6,6),(5,22,17),(0,22,17))),
    Profile('dessert', 205, 305, .68, ((27,6,6),(6,17,5),(0,17,5))),
    Profile('picnic', 225, 115, .56, ((19,3,3),(4,18,4),(0,18,5))),
    Profile('opal_glass', 250, 360, .43, ((37,4,4),(0,15,4))),
    Profile('porcelain', 265, 570, .62, ((45,6,6),(31,19,6),(0,24,5))),
    Profile('stoneware', 275, 815, .74, ((29,8,8),(7,26,8),(0,26,8))),
    Profile('deep_pasta', 240, 590, .66, ((51,7,7),(16,43,7),(0,45,6))),
)
N = 24


def scenario(p, seed, i):
    j = i % 2
    items = [sample(seed,i,s) for s in SIDES]
    rng = np.random.default_rng([seed,i,183])
    w = p.diameter/1000
    items[j] = replace(items[j], name='plate', kind='dish', size=(w,w,p.height/1000),
                       kg=p.grams*.001*rng.uniform(.9,1.1), mu=p.mu*rng.uniform(.8,1.2),
                       error=(0.,0.), yaw_error=0.)
    items[1-j] = replace(items[1-j], name='box', kind='box', size=(.05,.05,.07), kg=.15)
    return items, j


def model(items, j, p):
    root = ET.fromstring(scene(items))
    body = root.find(f".//body[@name='{SIDES[j]}item']")
    if p.name != 'proxy':
        attrs = {k:v for k,v in body.find('geom').attrib.items()
                 if k in ('friction','priority','condim','rgba')}
        for g in body.findall('geom'):
            body.remove(g)
        # Tapered, closed convex wedges meet along radial seams. Keep the
        # inside open. The outer diameter is measured across opposing flats.
        R = p.diameter/2
        k = tan(pi/N)
        z0 = p.height/2
        inset, h, _ = p.sections[0]
        radius = R-inset
        # Inscribed cylinder extended to the polygon corners to avoid holes.
        disk = radius / np.cos(pi/N)
        parts = [(add(body,'geom',type='cylinder',size=(disk*.001,h*.0005),
                      pos=(0,0,(h/2-z0)*.001),**attrs),pi*disk**2*h)]
        for b,(a,c) in enumerate(zip(p.sections,p.sections[1:])):
            verts = np.array([(R-r,sign*k*(R-r),z-z0-d) for r,z,t in (a,c)
                              for d in (0,t) for sign in (-1,1)])*.001
            mesh = 'slope'+str(b)
            add(root.find('asset'),'mesh',name=mesh,vertex=verts.ravel())
            r1,r2 = R-a[0],R-c[0]
            # Integrate width times thickness along the radial coordinate.
            v = k*(r2-r1)*((2*r1+r2)*a[2]+(r1+2*r2)*c[2])/3
            for n in range(N):
                g = add(body,'geom',type='mesh',mesh=mesh,euler=(0,0,2*pi*n/N),**attrs)
                parts.append((g,v))
        volume = sum(v for _,v in parts)
        for g,v in parts:
            g.set('mass',str(items[j].kg*v/volume))
    for g in body.findall('geom'):
        g.set('group','5')
    m = mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    m.opt.enableflags |= mj.mjtEnableBit.mjENBL_MULTICCD
    return m
