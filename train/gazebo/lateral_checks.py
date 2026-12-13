"""Kinematic checks and benchmark contracts for nonvertical approaches."""
import unittest

import mujoco as mj
import numpy as np

from sim.scene import Item, LIMITS, SIDES, build
from train.grip.env import STEPS
from .lateral import angles, pinch_path, opposed
from .passive import HARD
from .selection import SIDE_MODELS
from .side_policy import choose_transfer, transfer


def box(j):
    y = .28*(1-2*j)
    return Item('test','box',(.065,.065,.11),.2,.8,(.4,y),(.43,.24*y),0.,(0.,0.),0.)


class SideChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = build([box(0),box(1)])

    def test_forward_kinematics(self):
        for j,side in enumerate(SIDES):
            item = box(j)
            for pitch in (0.,np.deg2rad(15)):
                for h in (-.5,.5):
                    z = np.array([np.cos(h)*np.cos(pitch),np.sin(h)*np.cos(pitch),-np.sin(pitch)])
                    x = np.array([-np.sin(h),np.cos(h),0.])
                    a,b = pinch_path(item,j,h,pitch,.085,.065,.01)
                    self.assertEqual(a.path.shape,(STEPS,16))
                    np.testing.assert_array_equal(a.path[:,8*j:8*j+6],b.path[:,8*j:8*j+6])
                    self.assertLess(np.ptp(b.path[:,8*j+6]),1e-10)
                    self.assertTrue(np.isfinite(a.path).all())
                    d = mj.MjData(self.m)
                    for i in range(0,STEPS,23):
                        d.qpos[:16] = a.path[i]
                        mj.mj_forward(self.m,d)
                        rot = d.site(side+'tip').xmat.reshape(3,3)
                        np.testing.assert_allclose(rot[:,2],z,atol=1e-4)
                        np.testing.assert_allclose(rot[:,0],x,atol=1e-4)
                    d.qpos[:16] = a.path[0]
                    mj.mj_forward(self.m,d)
                    np.testing.assert_allclose(d.site(side+'tip').xpos,
                                               np.r_[item.xy,.085]-.066*z,atol=1e-6)

    def test_unreachable_and_singular(self):
        with self.assertRaises(ValueError):
            angles('L',np.array([[2.,.2,.1]]),[1,0,0],[0,1,0])
        with self.assertRaises(ValueError):
            angles('L',np.array([[.4,.2,.1]]),[1,0,0],[1,0,0])

    def test_reject_wide_pinch(self):
        with self.assertRaises(ValueError):
            pinch_path(box(1),1,.5,.2,.085,.13,.01)

    def test_opposing_hands_and_control(self):
        for j in (0,1):
            a,b = opposed(box(j),j,np.pi/2,.14,.04,.016)
            self.assertEqual(a.owners[j],'LR')
            self.assertEqual(a.strategy,'clamp')
            self.assertEqual(a.path.shape,(STEPS,16))
            self.assertGreater(abs(a.path-b.path).max(),.001)
            np.testing.assert_allclose(a.path[0],b.path[0])
            np.testing.assert_allclose(a.path[-1],b.path[-1],atol=1e-10)
            lo,hi = np.asarray(LIMITS).T
            q = a.path.reshape(STEPS,2,8)[:,:,:6]
            self.assertTrue(((q>=lo)&(q<=hi)).all())

    def test_unstable_source_objects_excluded(self):
        self.assertFalse(set(HARD[:3]) & SIDE_MODELS)

    def test_missing_observation_and_unmodified_reference(self):
        self.assertEqual(choose_transfer(None,None,None,0,[]),(None,'rejected',0))
        self.assertEqual(transfer(None,None,0,None,None)['outcome'],'rejected')
        reference = object()
        self.assertEqual(choose_transfer(None,box(0),None,0,reference),
                         (reference,'reference',0))
