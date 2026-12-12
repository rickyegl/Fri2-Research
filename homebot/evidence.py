"""Association and consecutive-frame verification for a fixed, calibrated RGB-D camera."""
from collections import deque
import numpy as np
from .grasp import fit, Reject, require
from .vision import observe

class Evidence:
    def __init__(self,cfg):
        self.cfg=cfg
        self.job=cfg['job']
        self.cam=cfg['camera']
        self.history=deque(maxlen=4)
        self.last=None

    def frame(self,detections,depth,stamp):
        require(self.last is None or stamp>self.last,'frames out of order')
        if self.last is not None and stamp-self.last>self.job['max_age']:self.history.clear()
        self.last=stamp
        label=self.job['label']
        def get(name,key):
            return observe(detections,name,depth,self.cam['intrinsics'],
                           self.cam['base_from_camera'],self.cam[key])
        common=dict(run=self.cfg['run'],frame=self.cfg['frame'],timestamp=stamp,label=label)
        result={}
        try:
            cloud,conf=get(label,'source_roi')
            data=dict(common,confidence=conf,points=cloud[::max(1,len(cloud)//3000)].tolist())
            if self.cam.get('part_label'):
                patch,_=get(self.cam['part_label'],'source_roi')
                data['patch']=patch.tolist()
            result['observation']=data
        except Reject:pass
        try:
            cloud,conf=get(label,'destination_roi')
            dest=np.asarray(self.job['destination'])
            center,_,_,h=fit(cloud,dest[2])
            require(conf>=.6 and np.linalg.norm(dest[:2]-center)<=self.job['tolerance'],
                    'destination outside tolerance')
            # z is the calibrated support height. Track the observed top for stability.
            self.history.append([*center,h])
            if len(self.history)==4 and np.linalg.norm(np.ptp(self.history,axis=0))<=self.job['tolerance']/2:
                result['placed']=dict(common,xyz=[*center,float(dest[2])],stable=True)
        except Reject:self.history.clear()
        return result
