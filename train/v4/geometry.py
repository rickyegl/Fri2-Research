"""Procedural produce proxies. Dimensions, mass, friction and initial pose are unchanged."""
from xml.etree import ElementTree as ET
import mujoco as mj
import numpy as np
from sim.scene import SIDES, scene, build

PRODUCE = ('red_bellpepper','yellow_bellpepper','lemon')


def lemon():
    # A tapered fruit with two axial tips. Rounded, slightly squared cross sections.
    # Use a convex hull, with no extra contact surface underneath.
    phi = (np.arange(20)+.5)*np.pi/10
    def profile(x):
        a = np.sign(x)*abs(x)**.87
        return a/np.max(abs(a))
    x,z = profile(np.cos(phi)),profile(np.sin(phi))
    verts = [(0,-1,0),(0,1,0)]
    for y,r in [(-.93,.16),(-.80,.49),(-.62,.74),(-.36,.92),(0.,1.),
                (.34,.94),(.62,.73),(.81,.47),(.94,.14)]:
        verts.extend(zip(r*x, np.full(len(x),y), r*z))
    return np.array(verts)


def model(items,detailed):
    if not detailed or all(it.name not in PRODUCE for it in items):
        m = build(items)
    else:
        root = ET.fromstring(scene(items))
        for s,it in zip(SIDES,items):
            if it.name not in PRODUCE:
                continue
            body = root.find(f".//body[@name='{s}item']")
            old = body.find('geom')
            body.remove(old)
            attrs = {k:v for k,v in old.attrib.items() if k not in ('mass','pos','size','type')}
            x,y,h = np.asarray(it.size)/2
            if it.name=='lemon':
                verts = lemon()*[x,y,h]
                ET.SubElement(root.find('asset'),'mesh',name=s+'peel',
                              vertex=' '.join(map(str,verts.ravel())))
                ET.SubElement(body,'geom',type='mesh',mesh=s+'peel',mass=str(it.kg),**attrs)
            else:
                # Four rounded lobes and a short stem. The lobe tips form the feet.
                for a,b in ((1,1),(-1,1),(-1,-1),(1,-1)):
                    ET.SubElement(body,'geom',type='ellipsoid',mass=str(.245*it.kg),
                                  size=f'{.68*x} {.68*y} {.92*h}',
                                  pos=f'{a*.32*x} {b*.32*y} {-.08*h}',**attrs)
                ET.SubElement(body,'geom',type='cylinder',mass=str(.02*it.kg),
                              size=f'{.14*min(x,y)} {.12*h}',pos=f'0 0 {.88*h}',
                              **dict(attrs,rgba='.22 .43 .08 1'))
        m = mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    m.opt.enableflags |= mj.mjtEnableBit.mjENBL_MULTICCD
    return m
