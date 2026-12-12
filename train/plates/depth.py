"""Sparse, rectified stereo sensitivity model. No SDK or RGB inference."""
from dataclasses import dataclass
import mujoco as mj
import numpy as np

# (width, height, typical rectified focal length in px)
MODES = {'720p': (1280,720,528.), '1080p': (1920,1080,1066.),
         '2K': (2208,1242,1066.)}
BASE = .12
HEIGHT = .80
X = .385
MASK = np.array([0,0,0,0,0,1],np.uint8)


@dataclass
class Fit:
    xy: np.ndarray
    diameter: float
    height: float
    floor: float
    valid: int
    sectors: int


def scan(m, j, mode, height=HEIGHT, *, half_zone=.255):
    """Ray-cast both cameras on matching rows of a fixed left/right work zone."""
    w,h,f = MODES[mode]
    d = mj.MjData(m)
    # Scene objects spawn 1 mm above the table for dynamics. Image resting pose.
    d.qpos[16+7*j+2] -= .001
    mj.mj_forward(m,d)
    rows = np.arange(-h//2,h//2,max(1,round(.004*f/height)))+.5
    rows = rows[abs(rows)*height/f < .235]
    eyes = []
    for y in (-BASE/2, BASE/2):
        cols = np.arange(-w//2,w//2)+.5
        cols = cols[abs(y+cols*height/f-(1-2*j)*.35)<half_zone]
        u,v = np.meshgrid(cols,rows)
        rays = np.stack((v/f,u/f,-np.ones_like(u)),axis=-1)
        dist = np.empty(u.size)
        ids = np.empty(u.size,np.int32)
        mj.mj_multiRay(m,d,np.array([X,y,height]),rays.ravel(),MASK,1,-1,
                       ids,dist,u.size,2.)
        eyes.append((u,v,dist.reshape(u.shape)))
    u,v,z = eyes[0]
    ur,_,zr = eyes[1]
    rr,cc = np.where(z>0)
    Z = z[rr,cc]
    col = np.rint(u[rr,cc]-f*BASE/Z-ur[0,0]).astype(int)
    inside = (col>=0)&(col<zr.shape[1])
    visible = inside & (abs(zr[rr,col.clip(0,zr.shape[1]-1)]-Z)<.003)
    return np.column_stack((u[rr,cc],v[rr,cc],Z))[visible]


def cloud(points, mode, seed, i, stress=False, height=HEIGHT, *, stream=0):
    """Sample disparity, edge loss and camera registration uncertainty."""
    f = MODES[mode][2]
    rng = np.random.default_rng([seed,i,688])
    u,v,z = points.T
    # Paired calibration draw across modes. Sector dropout emulates lost edges.
    offset = rng.normal(0,.001,3)
    bias = rng.normal(0,.10)
    if stream:
        rng = np.random.default_rng([seed,i,688,stream])
    noise = rng.normal(0,.25,len(z))
    keep = rng.random(len(z))>.10
    if stress:
        # Mask a sector around the +Y grasp and erode outer returns by 4 mm.
        xy = np.column_stack((v,u))*z[:,None]/f
        xy -= (xy.min(0)+xy.max(0))/2
        r = np.linalg.norm(xy,axis=1)
        keep &= (r < np.quantile(r,.998)-.004) & (xy[:,1] < .866*r)
    depth = f*BASE / (f*BASE/z + bias + noise)
    return np.column_stack((X+v*depth/f,-BASE/2+u*depth/f,height-depth))[keep]+offset


def fit(xyz):
    """Estimate a round outline and radial height profile from XYZ only."""
    if len(xyz)<200:
        return None
    xy = xyz[:,:2]
    center = (np.quantile(xy,.998,axis=0)+np.quantile(xy,.002,axis=0))/2
    for _ in range(3):
        dx,dy = (xy-center).T
        angle = ((np.arctan2(dy,dx)+np.pi)*72/(2*np.pi)).astype(int)%72
        radius = np.hypot(dx,dy)
        order = np.lexsort((radius,angle))
        edge = xy[order[np.r_[angle[order][1:]!=angle[order][:-1],True]]]
        if len(edge)<50:
            return None
        a = np.column_stack((2*edge,np.ones(len(edge))))
        b = (edge**2).sum(1)
        center = np.linalg.lstsq(a,b,rcond=None)[0][:2]
    r = np.median(np.linalg.norm(edge-center,axis=1))
    radius = np.linalg.norm(xy-center,axis=1)
    floor = xyz[radius<.35*r,2]
    lip = xyz[abs(radius-(r-.0015))<.0015,2]
    if min(len(floor),len(lip))<20:
        return None
    return Fit(center,float(2*r),float(np.median(lip)),float(np.median(floor)),
               len(xyz),len(edge))
