"""Screen planned two-arm poses separately from the scored contact model."""
from functools import lru_cache
from xml.etree import ElementTree as ET
import numpy as np
import mujoco as mj
from sim.scene import scene


@lru_cache(maxsize=1)
def robot():
    # This scratch model has no object bodies or access to their hidden state.
    root = ET.fromstring(scene([]))
    root.find('default/geom').set('margin','.003')
    m = mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    group = np.array([{'L':1,'R':2}.get(m.body(i).name[:1],0) for i in m.geom_bodyid])
    return m,group


def clear(*segments,check_self=False):
    """Check inter-arm and optionally same-arm clearance every 20 ms."""
    m,group = robot()
    d = mj.MjData(m)
    for q in segments:
        for i in range(0,len(q)+10,10):
            d.qpos[:] = q[min(i,len(q)-1)]
            mj.mj_fwdPosition(m,d)
            for g1,g2 in d.contact.geom:
                a,b = group[g1],group[g2]
                if a and b and (check_self or a!=b):
                    return False
    return True
