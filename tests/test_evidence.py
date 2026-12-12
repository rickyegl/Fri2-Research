import unittest
import numpy as np
from homebot.evidence import Evidence
from homebot.grasp import Reject

class Association(unittest.TestCase):
    def test_consecutive(self):
        T=np.diag([1.,-1,-1,1])
        T[2,3]=1
        cfg=dict(run='a',frame='base',job=dict(label='milk',destination=[.04,0,0],
              max_age=.35,tolerance=.006),camera=dict(intrinsics=[900,900,80,60],
              base_from_camera=T,source_roi=[0,0,80,120],destination_roi=[80,0,160,120]))
        e=Evidence(cfg)
        d=np.ones((120,160))*.9
        m=np.zeros(d.shape,bool)
        m[45:75,25:55]=True
        a=[('milk',.95,m)]
        b=[('milk',.95,np.roll(m,80,axis=1))]
        self.assertIn('observation',e.frame(a,d,0))
        for t in [.1,.2,.3]:self.assertNotIn('placed',e.frame(b,d,t))
        self.assertIn('placed',e.frame(b,d,.4))
        self.assertNotIn('placed',e.frame(b,d,1))
        with self.assertRaises(Reject):e.frame(b,d,1)
