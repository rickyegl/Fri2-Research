"""CPU-only adapter checks, independent of the external neural model."""
import unittest
import numpy as np
from sim.scene import Item
from .ggx import vertical, choose, report
from .ggx_proposals import N, TIP_Z, fingerprint


class GraspGenXChecks(unittest.TestCase):
    def setUp(self):
        self.obj = Item('test', 'box', (.05, .10, .06), .1, .8, (.4, .28),
                        (.4, .06), 0., (0., 0.), 0.)
        x, y = np.meshgrid(np.linspace(-.025, .025, 60), np.linspace(-.05, .05, 80))
        self.xyz = np.column_stack((.4+x.ravel(), .28+y.ravel(), np.full(x.size, .06)))
        self.pose = np.diag([1., -1., -1., 1.])
        self.pose[:3, 3] = [.404, .29, TIP_Z+.012]

    def test_frame_and_goal_offset(self):
        local, height = vertical(self.obj, self.xyz, 'L', self.pose)
        np.testing.assert_allclose(local.xy, [.4, .29])
        np.testing.assert_allclose(local.goal, [.4, .07])
        self.assertAlmostEqual(height, .012)
        self.assertAlmostEqual(local.size[0], .05)
        self.assertEqual(local.yaw, 0.)

    def test_reject_side_and_too_wide(self):
        p = self.pose.copy()
        p[:3, :3] = p[:3, [2, 0, 1]]
        self.assertIsNone(vertical(self.obj, self.xyz, 'L', p))
        xyz = self.xyz.copy()
        xyz[:, 0] = .4 + (xyz[:, 0]-.4)*2
        self.assertIsNone(vertical(self.obj, xyz, 'R', self.pose))
        self.assertIsNotNone(vertical(self.obj, xyz, 'L', self.pose))

    def test_ranked_grip_and_control_share_path(self):
        poses = np.tile(np.eye(4), (N, 1, 1))
        poses[1] = self.pose
        moves, info = choose(self.obj, self.xyz, 0, 'L', poses, -np.arange(N))
        self.assertEqual(info['rank'], 2)
        a, b = (move.path for move in moves)
        np.testing.assert_allclose(a[:, :6], b[:, :6])
        np.testing.assert_allclose(a[:, 8:], b[:, 8:])
        self.assertLess(a[:, 6].min(), b[:, 6].min())
        self.assertLess(np.ptp(b[:, 6]), 1e-10)
        poses[0, 0, 0] = np.nan
        with self.assertRaises(ValueError):
            choose(self.obj, self.xyz, 0, 'L', poses, np.ones(N))

    def test_cache_and_pairing(self):
        self.assertNotEqual(fingerprint(self.xyz, 'L'), fingerprint(self.xyz, 'R'))
        self.assertNotEqual(fingerprint(self.xyz, 'L'), fingerprint(self.xyz+.001, 'L'))
        def row(mode, old, new):
            return dict(name='case', mode=mode, ref_strategy='single', strategy='graspgenx',
                        route='graspgenx', hand='L', ref_outcome=old, outcome=new,
                        lift=int(new=='success'), ref_lift=int(old=='success'),
                        ref_collision='', collision='', inference_s=.1)
        r = report([row('grip','success','no_lift'), row('grip','no_lift','success'),
                    row('open','no_lift','success')])
        self.assertEqual(r['paired']['lost'], 1)
        self.assertEqual(r['paired']['gained'], 1)
        self.assertEqual(r['model_calls'], 2)
        self.assertEqual(r['candidate']['open_successes'], 1)
        self.assertEqual(r['reference']['open_successes'], 0)
