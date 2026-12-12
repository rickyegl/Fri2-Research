"""Inference on aligned RGB-D frames. Ultralytics is optional for replay and planning."""
import numpy as np
from .grasp import require, unproject

class Segmenter:
    def __init__(self,model,device=0,size=512):
        from ultralytics import YOLO
        self.model=YOLO(model,task='segment')
        self.device,self.size=device,size

    def masks(self,bgr,threshold=.6):
        r=self.model.predict(bgr,device=self.device,imgsz=self.size,conf=threshold,
                             retina_masks=True,verbose=False)[0]
        if r.masks is None: return []
        return [(r.names[int(k)],float(c),m>.5) for k,c,m in zip(
            r.boxes.cls.cpu().numpy(),r.boxes.conf.cpu().numpy(),r.masks.data.cpu().numpy())]

def observe(detections,label,depth,intrinsics,transform,roi=None):
    """Resolve one instance. ROI is a half-open pixel rectangle containing its mask centroid."""
    matches=[]
    for name,confidence,mask in detections:
        if name!=label or not mask.any(): continue
        y,x=np.where(mask)
        if roi and not (roi[0]<=x.mean()<roi[2] and roi[1]<=y.mean()<roi[3]): continue
        matches.append((mask,confidence))
    require(len(matches)==1,'ambiguous or missing target')
    mask,confidence=matches[0]
    return unproject(depth,mask,intrinsics,transform),confidence

def rigid_fit(camera,base,tolerance=.003):
    """Calibrate a fixed camera from non-collinear paired metric fiducial centers."""
    a,b=np.asarray(camera,float),np.asarray(base,float)
    require(a.shape==b.shape and a.ndim==2 and a.shape[1]==3 and len(a)>=4
            and np.isfinite([a,b]).all(),'need four finite correspondences')
    x,y=a-a.mean(0),b-b.mean(0)
    u,s,vt=np.linalg.svd(x.T@y)
    require(s[1]>1e-8,'degenerate calibration')
    R=vt.T@np.diag([1,1,np.sign(np.linalg.det(vt.T@u.T))])@u.T
    T=np.eye(4)
    T[:3,:3],T[:3,3]=R,b.mean(0)-R@a.mean(0)
    require(np.linalg.norm(x@R.T-y,axis=1).max()<=tolerance,'recalibrate')
    return T
