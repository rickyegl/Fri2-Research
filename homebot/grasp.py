"""Metric RGB-D proposal generation. All coordinates are metres in a common z-up frame."""
from dataclasses import dataclass
import math
import numpy as np

FAMILIES = {
    "cloth": "white_shirt grey_shirt blue_shirt black_shirt hand_towel seaweed sponge",
    "box": "rubiks_cube instant_noodles cornflakes milk toothpaste",
    "round": "apple peach mangostane lemon yellow_bellpepper red_bellpepper",
    "body": "pringles coke red_bull soju pepsi cup",
    "handle": "fork spoon knife",
    "small": "dishwasher_tab",
    "rim": "plate bowl",
    "loop": "bag",
    "pair": "tray laundry_basket",
}
FAMILY = {name:k for k,names in FAMILIES.items() for name in names.split()}
FEATURES = ['width','height','fill','reach','reserve','confidence','radial','is_thin','is_soft','is_rim']

class Reject(ValueError):
    """No motion should be started for this observation."""

def require(ok, message):
    if not ok:
        raise Reject(message)

@dataclass(frozen=True)
class Hand:
    origin: tuple
    gap: float
    reach: float
    finger_depth: float
    margin: float
    rated_kg: float
    def __post_init__(self):
        require(len(self.origin)==3 and np.isfinite(self.origin).all(),"invalid arm origin")
        require(all(math.isfinite(x) and x>0 for x in
                    [self.gap,self.reach,self.finger_depth,self.margin,self.rated_kg])
                and self.margin<self.gap, "invalid tool geometry")

@dataclass(frozen=True)
class Proposal:
    arm: str
    contact: tuple
    yaw: float
    width: float
    opening: float
    features: tuple
    score: float
    mode: str

def unproject(depth, mask, intrinsics, base_from_camera, min_fraction=.55):
    """Aligned metric depth and boolean mask. Intrinsics are fx, fy, cx, cy."""
    d=np.asarray(depth,dtype=float)
    m=np.asarray(mask)
    T=np.asarray(base_from_camera,dtype=float)
    require(d.ndim==2 and m.shape==d.shape and m.dtype==bool, 'mask/depth mismatch')
    fx,fy,cx,cy=intrinsics
    require(np.isfinite(intrinsics).all() and min(fx,fy)>0,'invalid intrinsics')
    require(T.shape==(4,4) and np.isfinite(T).all() and
            np.allclose(T[3],[0,0,0,1]) and np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-4)
            and abs(np.linalg.det(T[:3,:3])-1)<1e-4,'invalid extrinsics')
    y,x=np.where(m & np.isfinite(d) & (d>0))
    require(len(x)>=25 and len(x)>=min_fraction*m.sum(),'rescan for valid depth')
    z=d[y,x]
    pts=np.column_stack(((x-cx)*z/fx,(y-cy)*z/fy,z))
    return pts@T[:3,:3].T+T[:3,3]

def fit(points, floor):
    p=np.asarray(points,float)
    require(p.ndim==2 and p.shape[1]==3 and np.isfinite(p).all() and math.isfinite(floor),'bad cloud')
    p=p[p[:,2]>floor+.001]
    require(len(p)>=20,'insufficient support above surface')
    xy=p[:,:2]
    vec=np.linalg.eigh(np.cov(xy.T))[1][:,::-1]
    lo,hi=np.percentile(xy@vec,[.5,99.5],axis=0)
    center=vec@((lo+hi)*.5)
    size=hi-lo
    height=np.percentile(p[:,2],98)-floor
    require(min(size)>.001 and height>.001,'degenerate footprint')
    return center,vec,size,height

def propose(points, label, floor, hands, kg, confidence, *, part=None, ranker=None):
    """Generate vertical approaches. Require a localized patch for ambiguous contact regions."""
    require(math.isfinite(kg) and kg>0 and .5<=confidence<=1,'mass or confidence unavailable')
    family=FAMILY.get(label,'unknown')
    require(family!='pair','requires a coupled two-hand path')
    if family in ('handle','cloth','rim','loop'):
        require(part is not None,'need contact patch for '+family)
    center,axes,size,h=fit(points,floor)
    c,v,w,z=fit(part,floor) if part is not None else (center,axes,size,h)
    require(np.linalg.norm(c-center)<=np.linalg.norm(size)*.55,'patch outside target')
    out=[]
    for arm,hand in hands.items():
        if kg>hand.rated_kg: continue
        for axis in np.argsort(w):
            gap=float(w[axis])
            opening=gap+hand.margin
            if opening>hand.gap: continue
            yaw=math.atan2(v[1,axis],v[0,axis])
            at=(*c, floor+max(.002,z-min(z*.55,hand.finger_depth*.75)))
            reach=float(np.linalg.norm(np.subtract(at,hand.origin)))
            if reach>hand.reach: continue
            ratio=gap/hand.gap
            offset=float(np.linalg.norm(c-center)/max(size))
            f=tuple(float(x) for x in (gap,h,ratio,reach/hand.reach,hand.gap-opening,
                confidence,offset,family in ('small','handle'),family in ('cloth','round'),family=='rim'))
            score=ranker(f) if ranker else confidence-.2*ratio-.25*f[3]-.1*offset
            require(math.isfinite(score),'bad model output')
            for a in (yaw,yaw+math.pi):
                out.append(Proposal(arm,at,a,gap,opening,f,float(score),family))
    require(out,'no jaw, load and reach compatible grasp')
    return sorted(out,key=lambda g:-g.score)

class Ranker:
    """Two-layer ReLU classifier exported by train/rank.py. Data only, no pickle."""
    def __init__(self,path):
        with np.load(path,allow_pickle=False) as f:
            require(f['features'].tolist()==FEATURES,'wrong feature schema')
            self.arr=[f[k] for k in ['mean','std','w1','b1','w2','b2']]
        n=len(FEATURES)
        require([a.shape for a in self.arr]==[(n,),(n,),(32,n),(32,),(1,32),(1,)]
                and all(np.isfinite(a).all() for a in self.arr)
                and (self.arr[1]>0).all(),'bad weights')
    def __call__(self,x):
        mu,std,w,b,v,c=self.arr
        logit=(v@np.maximum(0,w@((np.asarray(x)-mu)/std)+b)+c)[0]
        return 1/(1+math.exp(-float(np.clip(logit,-50,50))))
