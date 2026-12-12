"""Deterministic protocol replay. No dynamics or collision simulation."""
import argparse,json
import numpy as np
from .control import Job,Observation,transfer
from .grasp import Hand,Ranker,unproject

def fixture():
    job=Job('milk',0.,(.23,.08,0.),.3,.09,.5,12.,.05,.006)
    hands={k:Hand((x,0,.3),gap,.68,.04,.008,1.1)
           for k,x,gap in [('L',-.22,.115),('R',.22,.08)]}
    d=np.full((160,200),.9)
    mask=np.zeros(d.shape,bool)
    mask[55:105,40:110]=True
    T=np.diag([1.,-1,-1,1])
    T[2,3]=1
    data=unproject(d,mask,(900,900,100,80),T)
    return job,hands,data

class Replay:
    def __init__(self,job,cloud,fault='none'):
        self.job,self.cloud,self.fault=job,cloud,fault
        self.t=1.
        self.moves=[]
        self.jaws=[]
        self.stopped=False
        self.scans=0
    def clock(self):return self.t
    def scan(self):
        self.scans+=1
        shift=.03 if self.scans>=3 and self.fault=='moved' else 0
        return Observation(self.cloud+np.array([shift,0,0]),.92,
                           self.t-1 if self.fault=='stale' else self.t)
    def plan(self,g,poses,body):
        self.t+=.01
        if self.fault=='blocked':return None
        return poses
    def jaw(self,arm,gap):
        self.jaws.append((arm,gap))
        self.t+=.2
    def contact(self,arm):
        return dict(stamp=self.t,left_n=3,right_n=3,slip=.2 if
                    self.fault=='slip' and 'probe' in self.moves else .001,gap=.048)
    def move(self,t):
        self.moves.append(t.stage)
        self.t+=.4
    def verify(self):
        return dict(stamp=self.t,label=self.job.label,stable=self.fault!='wrong',
                    xyz=self.job.destination)
    def halt(self):self.stopped=True

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--fault',choices=['none','moved','stale','blocked','slip','wrong'],default='none')
    parser.add_argument('--ranker')
    args=parser.parse_args()
    job,hands,data=fixture()
    io=Replay(job,data,args.fault)
    result=transfer(job,hands,io,Ranker(args.ranker) if args.ranker else None,clock=io.clock)
    print(json.dumps(dict(synthetic=True,**result),indent=2))
    raise SystemExit(0 if result['ok'] else 1)
