"""Regression checks for paired grasp experiments, native MuJoCo 3.3.7."""
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from sim.scene import sample, SIDES, GAP, LIMITS
from sim.trial import initial
from train.grip.env import N, STEPS
from warpbench.native import compile_trace, episode_fast
from .planner import plan, observation, run, model, MODES
from .plate import trial, commands, shared_map
from .plate_bench import cases
from .evaluate import choose
from .diagnostics import idle


class Manipulation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = TemporaryDirectory()
        cls.lib = compile_trace(cls.temp.name)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_legacy_exact(self):
        for opened in (True,False):
            for i in (0,17,28):
                rows = run(self.lib,617034,i,np.zeros(N,int),['reference']*N,
                           multiple=False,opened=opened)
                self.assertEqual(rows,episode_fast(self.lib,617034,opened,i))

    def test_dual_opposing_grasp(self):
        for i,s in cases(970000,2):
            item = sample(970000,i,s)
            path = commands(item)
            opened = commands(item,True)
            self.assertEqual(path.shape,(STEPS,16))
            np.testing.assert_array_equal(opened[:,[6,7,14,15]],.029/2)
            for j in range(2):
                q = path[:,8*j:8*j+6]
                self.assertTrue((q>=np.array(LIMITS)[:,0]).all())
                self.assertTrue((q<=np.array(LIMITS)[:,1]).all())
            dual = trial(self.lib,970000,i,s)
            self.assertTrue(dual['success'],dual)
            self.assertEqual(dual['four_pad_fraction'],1.)
            control = trial(self.lib,970000,i,s,opened=True)
            self.assertFalse(control['success'] or control['sustained_lift'])

    def test_global_contact_map(self):
        items = [sample(970000,0,s) for s in SIDES]
        m,_,_ = initial(items)
        lookup = shared_map(m,'R')
        self.assertTrue(np.array_equal(lookup,lookup.swapaxes(0,1)))
        target = m.body('Ritem').geomadr[0]
        other = m.body('Litem').geomadr[0]
        np.testing.assert_array_equal(lookup[target,m.geom('Lpad0').id],[1,0])
        np.testing.assert_array_equal(lookup[target,m.geom('Rpad1').id],[0,2])
        np.testing.assert_array_equal(lookup[target,m.geom('table').id],[4,4])
        np.testing.assert_array_equal(lookup[other,m.body('Lbase').geomadr[0]],[8,8])
        np.testing.assert_array_equal(lookup[m.geom('Lpad0').id,m.geom('Rpad0').id],[8,8])

    def test_round_object_paths(self):
        for i in range(30):
            for j,s in enumerate(SIDES):
                item = sample(970000,i,s)
                estimate = observation(item,970000,i,j)
                original = plan(s,item,estimate,0,'reference',True)
                for mode in MODES:
                    path = plan(s,item,estimate,0,mode,True)
                    np.testing.assert_array_equal(path[:90],original[:90])
                    np.testing.assert_array_equal(path[:,6:],original[:,6:])
                    closed = plan(s,item,estimate,0,mode,False)
                    self.assertTrue(np.isfinite(closed).all())
                    self.assertGreaterEqual(closed[:,6:].min(),0)
                    self.assertLessEqual(closed[:,6:].max(),GAP[s]/2+1e-15)

    def test_rolling_diagnostic_isolated(self):
        i = next(i for i in range(30) if sample(970000,i,'L').name=='lemon')
        items = [sample(970000,i,s) for s in SIDES]
        a,b = model(items,True),model(items,True,.0006)
        self.assertEqual(a.npair,0)
        self.assertGreater(b.npair,0)
        self.assertTrue((b.pair_dim==6).all())
        self.assertTrue((b.pair_geom1==b.geom('table').id).all())
        np.testing.assert_array_equal(a.geom_friction,b.geom_friction)
        np.testing.assert_array_equal(a.actuator_forcerange,b.actuator_forcerange)

    def test_idle_bowl_stabilizes(self):
        i = next(i for i in range(30) if sample(970000,i,'R').name=='bowl')
        before,after = idle(970000,(i,'R'))
        self.assertLess(after,.4)
        self.assertLess(after,before)

    def test_validation_rejects_new_contact(self):
        a = dict(scene=1,arm='L',name='test',seed=12,success=False,sustained_lift=True,
                 collision='',early_touch=False,premature_release=False,
                 outcome='unstable_placement',joint_violation_rad=0.)
        b = dict(a,success=True,outcome='success')
        chosen = choose([0,0],[a,a],[[b,b],[b,dict(b,early_touch=True)]])
        self.assertEqual(chosen[0],1)
        chosen = choose([0,0],[a,a],[[b,dict(b,early_touch=True)]])
        self.assertFalse(chosen.any())


if __name__=='__main__':
    unittest.main()
