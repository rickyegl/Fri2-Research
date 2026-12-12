import unittest
import numpy as np
from homebot.grasp import Hand, Reject, propose, unproject
from homebot.vision import observe, rigid_fit

class Geometry(unittest.TestCase):
    def setUp(self):
        self.d=np.ones((120,160))*.95
        self.m=np.zeros_like(self.d,bool)
        self.m[40:80,50:110]=True
        self.k=(950,950,80,60)
        self.T=np.diag([1.,-1,-1,1])
        self.T[2,3]=1
        self.cloud=unproject(self.d,self.m,self.k,self.T)
        self.h={'L':Hand((-.25,0,.2),.055,.65,.03,.006,1)}
    def test_metric(self):
        p=propose(self.cloud,'milk',0,self.h,.25,.92)
        self.assertEqual(len(p),2)
        self.assertAlmostEqual(p[0].width,.039)
        self.assertAlmostEqual(p[0].opening,.045)
    def test_unknown_and_rejections(self):
        self.assertTrue(propose(self.cloud,'unseen',0,self.h,.2,.7))
        for name,mass in [('milk',1.1),('fork',.1),('tray',.3),('plate',.2)]:
            with self.assertRaises(Reject): propose(self.cloud,name,0,self.h,mass,.9)
    def test_ambiguous(self):
        with self.assertRaises(Reject): observe([('milk',.9,self.m)]*2,'milk',self.d,self.k,self.T)
    def test_rescan(self):
        self.d[:70]=np.nan
        with self.assertRaises(Reject): unproject(self.d,self.m,self.k,self.T)
    def test_calibration(self):
        a=np.random.default_rng(0).random((12,3))
        b=a@self.T[:3,:3].T+self.T[:3,3]
        np.testing.assert_allclose(rigid_fit(a,b),self.T,atol=1e-6)
        b[1,1]+=.05
        with self.assertRaises(Reject): rigid_fit(a,b)
