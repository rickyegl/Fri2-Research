"""Run TestNative with sim/requirements.txt, TestWarp in the separate Warp environment."""
import os
import tempfile
import unittest
import numpy as np


class TestNative(unittest.TestCase):
    def test_against_python(self):
        from sim.trial import episode
        from .native import compile_trace, episode_fast
        with tempfile.TemporaryDirectory() as tmp:
            lib = compile_trace(tmp)
            for scene in [0,2,65,199,266]:
                for opened in (True,False):
                    with self.subTest(scene=scene, opened=opened):
                        self.assertEqual(episode(617034, scene, opened),
                                         episode_fast(lib,617034,opened,scene))

    def test_drop_and_rest_boundaries(self):
        from sim.scene import sample
        from .native import CARRY, LOWER, PHASE, REST, reduce_trace
        x = sample(617034, 2, 'L')
        t = np.zeros((len(PHASE),25))
        t[:,0:2] = x.goal
        t[:,2] = x.size[2]/2
        t[:,3] = 1
        t[CARRY|LOWER,2] += .12
        t[CARRY|LOWER,4] = 3
        t[REST,4] = 4
        lo = np.flatnonzero(LOWER)[0]
        t[lo:lo+10,4] = 1
        t[-126,4] = 0
        s = reduce_trace(t,x,'',False)
        self.assertEqual(s.stable,125)
        self.assertFalse(s.dropped)
        self.assertEqual(s.both,s.frames)
        t[lo+10,4] = 1
        t[-1,4] = 0
        s = reduce_trace(t,x,'',False)
        self.assertTrue(s.dropped)
        self.assertEqual(s.stable,0)


class TestWarp(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from .batch import setup
        setup(os.getenv('FRI2_TEST_DEVICE','cpu'))

    def test_grips_open_control_and_reset(self):
        from .batch import Batch
        b = Batch(617034,[2,8])
        for _ in range(2):
            b.run()
            rows = list(b.rows())
            self.assertEqual(len(rows),4)
            for r in rows[:2]:
                self.assertTrue(r['success'], r)
                self.assertGreaterEqual(r['bilateral_fraction'],.9)
                self.assertGreaterEqual(r['min_carry_rise_m'],.09)
                self.assertGreaterEqual(r['stable_s'],.25)
        opened = Batch(617034,[2,8],opened=True)
        opened.run()
        self.assertFalse(any(r['success'] or r['sustained_lift'] for r in opened.rows()))

    def test_topology_and_parameters(self):
        from .batch import Batch, groups
        from sim.scene import SIDES, build, sample
        gs = groups(617034,500)
        self.assertEqual(sorted(i for group in gs.values() for i in group),list(range(500)))
        with self.assertRaises(ValueError):
            Batch(617034,[0,2])
        b = Batch(617034,[2,8])
        for w,i in enumerate((2,8)):
            m = build([sample(617034,i,s) for s in SIDES])
            for field in ('geom_size','body_inertia','geom_friction','body_mass','qpos0'):
                np.testing.assert_allclose(getattr(b.model,field).numpy()[w], getattr(m,field),rtol=1e-6)
