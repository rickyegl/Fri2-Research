"""Contracts for the optional inclined plate benchmark."""
from tempfile import TemporaryDirectory
import unittest

import mujoco as mj
import numpy as np

from sim.scene import SIDES
from train.grip.env import END
from warpbench.native import compile_trace
from .depth import Fit
from .shapes import PROFILES, model, scenario
from .side import geometry, paths, trial


class SidePlateTests(unittest.TestCase):
    def test_shallow_plate_lacks_pad_clearance(self):
        flat = Fit(np.array([.4,.28]),.24,.015,.005,300,72)
        with self.assertRaisesRegex(ValueError,'under-rim clearance'):
            paths(flat,(.39,.12),0,.005)

    def test_matched_trial_counts_clearance_rejection(self):
        with TemporaryDirectory() as tmp:
            reference, side = trial((PROFILES[2],0),lib=compile_trace(tmp),seed=981209)
        self.assertEqual(reference['outcome'],'success')
        self.assertEqual(reference['arms'],2)
        self.assertEqual(side['outcome'],'under-rim clearance')
        self.assertEqual(side['arms'],0)
        self.assertEqual(side['close_touching'],'')
        self.assertTrue(reference['close_required'])
        self.assertEqual(reference['close_required'],reference['close_touching'])
        self.assertFalse(reference['open_lift'] or reference['open_success'])

    def test_inclined_pickup_pose_and_no_squeeze_control(self):
        profile = PROFILES[-1]
        items,side = scenario(profile,981209,0)
        item = items[side]
        hand = SIDES[side]
        obs = Fit(np.array(item.xy),item.size[0],item.size[2],.007,300,72)
        thickness = profile.sections[-1][2]*.001
        grip,control = paths(obs,item.goal,side,thickness)
        self.assertEqual(grip.owners,(hand,''))
        np.testing.assert_array_equal(grip.path[:,:6],control.path[:,:6])
        np.testing.assert_array_equal(grip.path[:,8:],control.path[:,8:])
        self.assertLess(grip.path[END['close']-1,6],control.path[END['close']-1,6])
        self.assertEqual(np.ptp(control.path[:,6]),0.)

        world = model(items,side,profile)
        data = mj.MjData(world)
        data.qpos[:16] = grip.path[END['descend']-1]
        mj.mj_forward(world,data)
        site = data.site(hand+'tip')
        orientation = site.xmat.reshape(3,3)
        approach = orientation[:,2]
        closing = orientation[:,0]
        self.assertGreater(np.linalg.norm(approach[:2]),.4)
        self.assertGreater(closing[2],.4)
        heading = np.arctan2(approach[1],approach[0])
        pitch = np.arctan2(-approach[2],np.linalg.norm(approach[:2]))
        expected,_,_,_ = geometry(obs,thickness,heading,pitch)
        np.testing.assert_allclose(site.xpos,expected,atol=1e-5)


if __name__=='__main__':
    unittest.main()
