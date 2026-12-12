"""Generate a self-contained dual xArm6 MJCF scene. SI units throughout."""
from dataclasses import dataclass, asdict
from pathlib import Path
from math import pi, sin, cos, tan
from xml.etree.ElementTree import Element, SubElement, tostring
import numpy as np
import mujoco as mj

ASSETS = Path(__file__).parent / 'assets'
SIDES = ('L', 'R')
Y = {'L': .255, 'R': -.255}
GAP = {'L': .115, 'R': .084}
TIP = .165
DT = .002
# Adapted from UFACTORY xarm_ros2. See assets/SOURCE.md and assets/LICENSE.
OFFSETS = [(0,0,.267,0),(0,0,0,-1),(.0535,-.2845,0,0),
           (.0775,.3425,0,-1),(0,0,0,1),(.076,.097,0,-1)]
LIMITS = [(-2*pi,2*pi),(-2.059,2.0944),(-3.927,.19198),
          (-2*pi,2*pi),(-1.69297,pi),(-2*pi,2*pi)]
EFFORT = [179.4445,179.4445,92,81.558,30.6,30.6]
INERTIA = [
    (2.3814, (.00022,.02951,-.0124), (.0058562,.0050316,.003536652,-1.79e-5,3.55e-6,-.000888336)),
    (2.2675, (.03881,-.22783,.03496), (.028315776,.0058,.0273447,.005,.00066546,-.0045741)),
    (1.875, (.07041,.11631,.0107), (.0063483,.00379758,.00595768,-.0015397,.00096858,.00186567)),
    (1.3192, (-.00018,.01798,-.02291), (.004896,.00445694,.00134332,-6.925e-6,-1.418e-5,-.00023186)),
    (1.33854, (.0651,.03096,.00315), (.00146378,.00184192,.002333524,-.000450624,.000284306,.000130866)),
    (.17, (0,-.00677,-.01098), (9.3e-5,5.87e-5,.000132,0,0,-3.6e-6)),
]
# Local x is the nominal closing axis. Dimensions in mm, masses in g.
# These are shape proxies, not measurements of the actual competition items.
CATALOG = {
    'white_shirt': ('fold',84,140,38,165), 'grey_shirt': ('fold',78,135,46,190),
    'blue_shirt': ('fold',86,132,38,175), 'black_shirt': ('fold',81,148,40,180),
    'hand_towel': ('fold',70,116,32,95), 'rubiks_cube': ('box',57,57,57,92),
    'pringles': ('can',76,76,225,170), 'seaweed': ('box',62,115,24,32),
    'apple': ('fruit',75,76,70,165), 'peach': ('fruit',68,70,62,120),
    'mangostane': ('fruit',59,60,56,76), 'lemon': ('fruit',53,80,56,95),
    'yellow_bellpepper': ('fruit',72,81,84,150), 'red_bellpepper': ('fruit',76,83,88,165),
    'instant_noodles': ('can',94,94,105,95), 'cornflakes': ('box',62,156,230,290),
    'coke': ('can',66,66,122,355), 'red_bull': ('can',53,53,134,265),
    'milk': ('box',70,70,193,740), 'soju': ('bottle',63,63,198,545),
    'pepsi': ('can',66,66,122,348), 'dishwasher_tab': ('box',23,36,15,19),
    'sponge': ('box',64,98,32,25), 'toothpaste': ('box',37,164,40,145),
    'cup': ('cup',73,73,95,180), 'spoon': ('utensil',15,166,8,38),
    'plate': ('dish',202,202,21,290), 'knife': ('utensil',17,182,11,62),
    'fork': ('utensil',14,173,9,42), 'bowl': ('dish',148,148,65,230),
}

@dataclass(frozen=True)
class Item:
    name: str
    kind: str
    size: tuple
    kg: float
    mu: float
    xy: tuple
    goal: tuple
    yaw: float
    error: tuple
    yaw_error: float

    def record(self):
        return asdict(self)

def sample(seed, index, side):
    # Independent, counter-based sampling. Each consecutive 30 scenes gives each arm all objects.
    i=SIDES.index(side)
    rng=np.random.default_rng([seed,index,i])
    perm=np.random.default_rng([seed,index//30,i,97]).permutation(list(CATALOG))
    name=str(perm[index%30])
    kind,x,y,z,g=CATALOG[name]
    scale=rng.uniform(.94,1.06)
    center=Y[side]
    sign=1 if side=='L' else -1
    start=(rng.uniform(.33,.415),center+sign*rng.uniform(.055,.12))
    goal=(rng.uniform(.35,.43),center-sign*rng.uniform(.105,.125))
    return Item(name,kind,tuple(np.array([x,y,z])*scale/1000),
                g*rng.uniform(.75,1.25)/1000,rng.uniform(.42,1.12),
                start,goal,rng.uniform(-pi/2,pi/2),tuple(rng.normal(0,.0025,2)),
                rng.normal(0,.055))

def add(parent,tag,**attrs):
    def val(x):
        return ' '.join(map(str,x)) if isinstance(x,(tuple,list,np.ndarray)) else str(x)
    return SubElement(parent,tag,{k:val(v) for k,v in attrs.items()})

def arm(world,act,contacts,s):
    accent=(.025,.53,.69,1) if s=='L' else (.99,.42,.11,1)
    steel=(.83,.87,.91,1)
    body=add(world,'body',name=s+'base',pos=(0,Y[s],0))
    add(body,'geom',type='mesh',mesh='link_base',rgba=accent)
    add(contacts,'exclude',body1=s+'base',body2=s+'1')
    for i,(x,y,z,roll) in enumerate(OFFSETS):
        name=s+str(i+1)
        body=add(body,'body',name=name,pos=(x,y,z),euler=(roll*pi/2,0,0),gravcomp=1)
        kg,pos,inertia=INERTIA[i]
        add(body,'inertial',mass=kg,pos=pos,fullinertia=inertia)
        add(body,'joint',name=name,axis=(0,0,1),range=LIMITS[i],armature=.025,damping=.6)
        add(body,'geom',type='mesh',mesh='link'+str(i+1),rgba=steel if i!=5 else accent)
        add(act,'position',name=name,joint=name,kp=[1800,2500,2000,900,750,400][i],
            kv=[85,100,72,22,18,10][i],ctrlrange=LIMITS[i],forcerange=(-EFFORT[i],EFFORT[i]))
    # The hand is a hypothetical parallel jaw. No equality constraints or object attachments.
    palm=add(body,'body',name=s+'palm',pos=(0,0,.035),gravcomp=1)
    add(palm,'geom',type='box',size=(GAP[s]/2+.016,.026,.035),mass=.48,rgba=accent)
    add(palm,'site',name=s+'tip',pos=(0,0,TIP-.035),size=.002,rgba=(1,1,1,0))
    for j,sign in enumerate((-1,1)):
        name=s+'pad'+str(j)
        finger=add(palm,'body',name=name,pos=(sign*.006,0,.0825),gravcomp=1)
        add(finger,'joint',name=name,type='slide',axis=(sign,0,0),range=(0,GAP[s]/2),
            damping=1,armature=.04)
        add(finger,'geom',name=name,type='box',size=(.006,.014,.0475),mass=.085,
            friction=(.95,.002,.0001),rgba=(.075,.1,.14,1),condim=4)
        add(act,'position',name=name,joint=name,kp=2200,kv=30,ctrlrange=(0,GAP[s]/2),
            forcerange=(-32,32))

def object_body(world,s,item):
    x,y,h=item.size
    b=add(world,'body',name=s+'item',pos=(*item.xy,h/2+.001),euler=(0,0,item.yaw))
    add(b,'freejoint',name=s+'free')
    color=(.92,.29,.17,1) if s=='L' else (.1,.63,.5,1)
    def geom(kind,dims,part=1,pos=(0,0,0),angle=0):
        add(b,'geom',type=kind,size=dims,pos=pos,euler=(0,0,angle),mass=part*item.kg,
            rgba=color,friction=(item.mu,.002,.00012),condim=4,priority=1)
    if item.kind=='fruit':
        geom('ellipsoid',(x/2,y/2,h/2))
    elif item.kind=='bottle':
        geom('cylinder',(x/2,h*.35),.85,(0,0,-h*.15))
        geom('cylinder',(x*.24,h*.15),.15,(0,0,h*.35))
    elif item.kind=='utensil':
        geom('box',(x/2,y*.36,h/2),.6,(0,-y*.14,0))
        geom('box',(x*.87,y*.14,h*.4),.4,(0,y*.36,-h*.1))
    elif item.kind in ('dish','cup'):
        # Open ring, rather than convexifying a bowl into a solid cylinder.
        n=12
        r=x/2-.003
        geom('cylinder',(x/2,.003),.52,(0,0,.003-h/2))
        for i in range(n):
            a=i*2*pi/n
            geom('box',(.003,r*tan(pi/n),h/2-.003),.48/n,
                 (r*cos(a),r*sin(a),.003),a)
    elif item.kind=='can':
        geom('cylinder',(x/2,h/2))
    else:
        geom('box',(x/2,y/2,h/2))

def scene(items,meshdir=ASSETS):
    root=Element('mujoco',model='Fri2 dual xArm6')
    add(root,'compiler',angle='radian',meshdir=str(meshdir),autolimits='true')
    visual=add(root,'visual')
    add(visual,'global',offwidth=1280,offheight=720)
    add(visual,'headlight',ambient=(.48,.48,.48),diffuse=(.55,.55,.55),specular=(.15,.15,.15))
    add(root,'option',timestep=DT,integrator='implicitfast',cone='elliptic',
        iterations=40,tolerance='1e-9',impratio=5)
    add(add(root,'default'),'geom',solref=(.006,1),solimp=(.94,.98,.001))
    asset=add(root,'asset')
    for link in ['link_base']+['link'+str(i) for i in range(1,7)]:
        add(asset,'mesh',name=link,file=link+'.obj')
    world=add(root,'worldbody')
    add(world,'light',pos=(.6,-.3,1.5),dir=(-.2,.2,-1))
    add(world,'camera',name='top',pos=(.31,0,1.43),xyaxes=(0,-1,0,1,0,0),fovy=48)
    add(world,'camera',name='front',pos=(1.64,0,1.13),xyaxes=(0,1,0,-.54,0,.841665),fovy=42)
    add(world,'geom',name='table',type='box',size=(.31,.59,.025),pos=(.45,0,-.025),
        rgba=(.24,.29,.36,1))
    add(world,'geom',name='floor',type='plane',pos=(0,0,-.8),size=(2,2,.01),rgba=(.09,.11,.15,1))
    add(world,'geom',type='box',name='bench',pos=(0,0,-.025),size=(.11,.4,.025),
        rgba=(.13,.19,.25,1))
    for x in (0,.45):
        add(world,'geom',type='box',pos=(x,0,-.425),size=(.08,.325,.375),rgba=(.13,.16,.22,1))
    act=add(root,'actuator')
    contacts=add(root,'contact')
    for s in SIDES:
        arm(world,act,contacts,s)
    for s,item in zip(SIDES,items):
        add(world,'site',name=s+'goal',type='cylinder',size=(.035,.0003),
            pos=(*item.goal,.0001),rgba=(1,.82,.22,.75))
        object_body(world,s,item)
    return tostring(root,encoding='unicode')

def build(items):
    return mj.MjModel.from_xml_string(scene(items))
