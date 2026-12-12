"""Recover the pose and scale of known upright catalog objects from stereo points."""
import numpy as np
from sim.scene import CATALOG, SIDES, Item
from train.plates.depth import scan, cloud


def rectangle(xy, square):
    # Coarse-to-fine minimum-area rectangle. Trim isolated depth outliers
    # along the two fitted directions when measuring the final extent.
    center = xy.mean(0)
    points = xy-center
    subset = points[::max(1,len(points)//800)]
    a = np.arange(0,90,2.)
    for step in (2.,.2):
        axes = np.stack((np.cos(np.deg2rad(a)),np.sin(np.deg2rad(a))))
        w = np.ptp(subset@axes,axis=0)
        h = np.ptp(subset@np.stack((-axes[1],axes[0])),axis=0)
        k = np.argmin(w*h)
        yaw = a[k] - (90 if w[k]>h[k] and not square else 0)
        a = np.arange(a[k]-step,a[k]+step+.01,step/10)
    angle = np.deg2rad(yaw)
    c,s = np.cos(angle),np.sin(angle)
    axes = np.array([[c,-s],[s,c]])
    lo,hi = np.quantile(points@axes,[.003,.997],axis=0)
    return center+axes@((lo+hi)*.5),angle,hi-lo


def circle(xy):
    origin = xy.mean(0)
    p = xy-origin
    co = np.linalg.lstsq(np.column_stack((p*2,np.ones(len(p)))),(p*p).sum(1),rcond=None)[0]
    return origin+co[:2]


def estimate(name,goal,xyz):
    """Only label, target and sensor returns enter the fit. Units are metres."""
    kind,w,l,h,mass = CATALOG[name]
    size = np.array([w,l,h])*.001
    if len(xyz)<24 or not np.isfinite(xyz).all():
        return None
    xy,z = xyz[:,:2],xyz[:,2]
    top = float(np.quantile(z,.975))
    face = xy[z>top-.005]
    if len(face)<12:
        return None
    yaw = 0.
    scale = np.median(z[z>top-.005])/size[2]
    if kind in ('fold','box','utensil'):
        center,yaw,span = rectangle(face,w==l)
        # Rigid modeled catalog objects have one common size multiplier.
        scale = (span[1]+.001)/size[1] if h<100 else scale
    elif kind in ('dish','cup'):
        center = circle(face)
        p = face-center
        r = np.linalg.norm(p,axis=1)
        # Fit the 12-fold rim orientation from its radial modulation.
        a = np.arctan2(p[:,1],p[:,0])
        yaw = np.angle(np.mean((r.mean()-r)*np.exp(12j*a)))/12
        scale = (np.median(r)+.003)/(size[0]/2*1.012)
    elif kind in ('can','bottle'):
        # Projected top disk is visible, unlike the lower back of the cylinder.
        lo,hi = np.quantile(face,[.004,.996],axis=0)
        center = (lo+hi)/2
    else:
        # Estimate principal axes from the projected silhouette. Back-project
        # at equator depth, so near-side samples do not dominate the center.
        from train.plates.depth import BASE, HEIGHT, X
        eye = np.array([X,-BASE/2])
        projected = eye+(xy-eye)*((HEIGHT-size[2]/2)/(HEIGHT-z[:,None]))
        cov = np.cov(projected.T)
        axis = np.linalg.eigh(cov)[1][:,0]
        if l/w>1.05:
            yaw = (np.arctan2(axis[1],axis[0])+np.pi/2)%np.pi-np.pi/2
        lo,hi = np.quantile(projected,[.003,.997],axis=0)
        center = (lo+hi)/2
        scale = np.quantile(z,.99)/size[2]
    scale = np.clip(scale,.90,1.10)
    return Item(name,kind,tuple(size*scale),mass*.001,0.,tuple(center),goal,
                float(yaw),(0.,0.),0.)


def clouds(m,seed,i,mode):
    original = m.geom_group.copy()
    result = []
    try:
        for j,s in enumerate(SIDES):
            m.geom_group[:] = (m.geom_bodyid==m.body(s+'item').id)*5
            points = scan(m,j,mode,half_zone=.405)
            xyz = cloud(points,mode,seed,i,stream=j)
            result.append(xyz)
    finally:
        m.geom_group[:] = original
    return result


def observe(m,items,seed,i,mode):
    return [estimate(it.name,it.goal,xyz)
            for it,xyz in zip(items,clouds(m,seed,i,mode))]
