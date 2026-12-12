"""Fit upright produce models in camera points. All optimization units are mm."""
from dataclasses import replace

import numpy as np

from sim.scene import CATALOG
from train.depth.observe import estimate
from train.v4.geometry import PRODUCE, lemon


# Cross sections of the known rigid lemon, in normalized coordinates.
_VERTS = lemon()
_Y = np.unique(_VERTS[:,1])
_R = np.array([_VERTS[_VERTS[:,1]==y,0].max() for y in _Y])
_POLYGON = _VERTS[_VERTS[:,1]==0][:,[0,2]]
_A = np.roll(_POLYGON,-1,axis=0)
_NORMALS = np.stack([np.linalg.solve(np.stack((x,y)),np.ones(2))
                     for x,y in zip(_POLYGON,_A)])


def residual(name,radii,points,params):
    """Signed approximate point-to-surface distances for a batch of poses."""
    cx,cy,cz,scale,yaw = params.T[:,:,None]
    dx,dy = points[:,0]-cx,points[:,1]-cy
    a,b = np.cos(yaw),np.sin(yaw)
    x = (a*dx+b*dy)/(radii[0]*scale)
    y = (a*dy-b*dx)/(radii[1]*scale)
    z = (points[:,2]-cz)/(radii[2]*scale)
    if name=='lemon':
        r = np.max(_NORMALS[:,0]*x[...,None]+_NORMALS[:,1]*z[...,None],axis=-1)
        # Linear end extensions preserve a gradient near either tip.
        surface = np.interp(y,_Y,_R) - 2*np.maximum(abs(y)-1,0)
        return (r-surface)*radii[0]
    if name.endswith('bellpepper'):
        x,y,z = (abs(x)-.32)/.68,(abs(y)-.32)/.68,(z+.08)/.92
    return (np.sqrt(x*x+y*y+z*z)-1)*radii[0]


def refine(item,xyz):
    """Robust Gauss-Newton with multiple yaw starts and a free vertical offset."""
    name = item.name
    if name not in (*PRODUCE,'peach','apple') or len(xyz)<60:
        return item
    half = np.array(CATALOG[name][1:4])*.5
    scale = item.size[0]*500/half[0]
    # A lemon's long axis is distinct. Peppers and peaches can have ambiguous axes.
    starts = (item.yaw+np.array([0.,np.pi/2]) if name=='lemon'
              else np.arange(8)*np.pi/8)
    p = np.tile([*np.multiply(item.xy,1000),scale*half[2],scale,0.],(len(starts),1))
    p[:,4] = starts
    xyz = xyz[::max(1,len(xyz)//700)]*1000
    if name.endswith('bellpepper'):
        # Ignore the raised stem when fitting the four lobes.
        xyz = xyz[xyz[:,2]<np.quantile(xyz[:,2],.95)]
    step = np.array([.015,.015,.015,.0004,.0005])
    def errors(q):
        return residual(name,half,xyz,q)
    for k in range(8):
        r = errors(p)
        if k in (3,6) and len(p)>1:
            keep = np.argsort(np.log1p((r/2)**2).mean(1))[:max(1,len(p)//4)]
            p,r = p[keep],r[keep]
        jac = np.stack([(errors(p+e)-r)/d for e,d in zip(np.diag(step),step)],axis=-1)
        wt = jac.transpose(0,2,1)/(1+(r[:,None,:]/2.5)**2)
        lhs = wt@jac + np.diag([.05,.05,.05,10.,1.])
        delta = np.linalg.solve(lhs,wt@r[:,:,None])[:,:,0]
        bound = np.array([4.,4.,4.,.06,.22])
        p -= np.clip(delta,-bound,bound)
        p[:,3] = np.clip(p[:,3],.90,1.10)
    cx,cy,_,s,angle = p[0]
    yaw = (angle+np.pi/2)%np.pi-np.pi/2
    return replace(item,xy=(cx*.001,cy*.001),yaw=float(yaw),size=tuple(half*s*.002))


def observations(items,clouds):
    old = [estimate(it.name,it.goal,xyz) for it,xyz in zip(items,clouds)]
    new = [refine(it,xyz) if it else None for it,xyz in zip(old,clouds)]
    return old,new
