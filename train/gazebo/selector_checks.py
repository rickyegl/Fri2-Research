"""Selector contracts and an integration check on the known simulated tools."""
from concurrent.futures import ThreadPoolExecutor
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

from train.v4.timing import CLOCK
from warpbench.native import PHASE, compile_trace
from .assets import CACHE
from .effort import signals, loaded, remaining_closure
from .ggx_proposals import observe
from .selection import Proposal, Selector, path_pair, register, refine, shortlist
from .world import load, model, scenario


class SelectorChecks(unittest.TestCase):
    def test_one_sided_load_is_insufficient(self):
        data = SimpleNamespace(actuator_force=np.zeros(16),qpos=np.zeros(30),qvel=np.zeros(28))
        data.qpos[6:8] = .01
        data.actuator_force[6:8] = [-5.,0.]
        self.assertTrue(loaded(signals(data,[0],-1))[0])
        self.assertFalse(loaded(signals(data,[0],-1,bilateral=True))[0])
        data.actuator_force[7] = -3.
        self.assertTrue(loaded(signals(data,[0],-1,bilateral=True))[0])

    def test_release_clocks(self):
        for clock in (CLOCK,PHASE):
            lift = np.flatnonzero(clock=='lift')[0]
            fraction = remaining_closure(clock,lift)
            self.assertEqual(len(fraction),len(clock)-lift)
            self.assertTrue((fraction[clock[lift:]=='carry']==1).all())
            self.assertTrue((fraction[clock[lift:]=='retreat']==0).all())

    def test_jaw_symmetry_and_diversity(self):
        def make(angle, source):
            return Proposal(source,np.zeros(2),angle,.04,.01,0)
        batch = shortlist([make(0.,'analytical'),make(np.pi,'analytical'),make(.3,'ggx')],4)
        self.assertEqual([p.source for p in batch],['analytical','ggx'])


@unittest.skipUnless((CACHE/'assets.json').exists(),'run train.gazebo.assets first')
class PinnedChecks(unittest.TestCase):
    def test_projection_and_control(self):
        asset = load('ycb_037_scissors')
        m = model(asset,*scenario(asset[0],984211,1))
        item,j,xyz,obs,_ = observe(m,asset[0],984211,1)
        self.assertIsNone(register(item.name,xyz[:12]))
        fit = refine(obs[0],j,xyz,register(item.name,xyz))
        self.assertLess(np.linalg.norm(fit[1]-item.xy),.005)
        p = Proposal('analytical',np.array(obs[0].xy),0.,.05,0.,0)
        a,b = path_pair(obs[0],j,fit,p,True)
        self.assertEqual(a.owners,('','L'))
        self.assertEqual(len(a.path),len(CLOCK))
        np.testing.assert_array_equal(a.path[:,:6],b.path[:,:6])
        np.testing.assert_array_equal(a.path[:,8:],b.path[:,8:])
        self.assertLess(np.ptp(b.path[:,6]),1e-10)
        self.assertGreater(np.ptp(a.path[:,6]),.01)

    def test_planning_is_separate(self):
        asset = load('ycb_042_adjustable_wrench')
        m = model(asset,*scenario(asset[0],984211,0))
        _,j,xyz,obs,_ = observe(m,asset[0],984211,0)
        start = m.qpos0.copy()
        with TemporaryDirectory() as tmp, ThreadPoolExecutor(2) as pool:
            planner = Selector(compile_trace(tmp),pool)
            self.assertIsNone(planner.plan(obs,xyz[:8],j,984211,0)[0])
            planned,info = planner.plan(obs,xyz,j,984211,0)
        self.assertIsNotNone(planned)
        self.assertGreaterEqual(info['wins'],2)
        self.assertEqual(info['forecasts'],3*info['evaluated'])
        np.testing.assert_array_equal(start,m.qpos0)
