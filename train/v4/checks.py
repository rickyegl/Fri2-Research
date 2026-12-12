"""Independent invariants on native contacts, clocks, controller and shape changes."""
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from sim.scene import sample, SIDES, DT, LIMITS
from sim.trial import SCORE
from train.grip.env import N, STEPS
from train.v3.planner import run
from warpbench.native import compile_trace, PHASE, reduce_trace
from .evaluate import summary, compare
from .geometry import model, PRODUCE
from .plan import schedule, bridge
from .timing import score, retime, CLOCK
from .world import episode


class V4(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = TemporaryDirectory()
        cls.lib = compile_trace(cls.temp.name)
        cls.base = np.zeros(N,dtype=int)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_v3_reference(self):
        from .plan import ALIGN
        from train.grip.env import state
        modes = ['reference']*N
        for s,name in ALIGN:
            modes[state(s,name)] = 'align'
        for i in (3,88,209,243):
            a = run(self.lib,990000,i,self.base,modes)
            b = episode(self.lib,990000,i,self.base,dispatch=False)
            for x,y in zip(a,b):
                self.assertEqual(x,{k:y[k] for k in x})
                self.assertEqual(y['world_steps'],STEPS)

    def test_geometry_mass_extent_contacts(self):
        for name in PRODUCE:
            i = next(i for i in range(30) if sample(990000,i,'L').name==name)
            items = [sample(990000,i,s) for s in SIDES]
            a,b = model(items,False),model(items,True)
            self.assertEqual(a.nq,b.nq)
            self.assertEqual(b.neq,0)
            np.testing.assert_allclose(a.body_mass,b.body_mass,rtol=1e-6)
            np.testing.assert_array_equal(a.qpos0,b.qpos0)
            self.assertEqual(a.opt.enableflags,b.opt.enableflags)
            g = b.body('Litem').geomadr[0]
            for k in range(b.body('Litem').geomnum[0]):
                np.testing.assert_array_equal(b.geom_friction[g+k],[items[0].mu,.002,.00012])
            if name=='lemon':
                from .geometry import lemon
                np.testing.assert_allclose(np.ptp(lemon(),axis=0),[2.,2.,2.])
            else:
                self.assertEqual(b.body('Litem').geomnum[0],5)

    def test_time_and_limits(self):
        for i in (3,20,87,198,246,354,459):
            items = [sample(991000,i,s) for s in SIDES]
            closed,opened = [schedule(items,991000,i,self.base,opened=k) for k in (False,True)]
            self.assertEqual(len(closed),len(opened))
            for a,b in zip(closed,opened):
                self.assertEqual((a.owners,a.strategy),(b.owners,b.strategy))
                np.testing.assert_allclose(a.path[[0,-1]],b.path[[0,-1]],atol=1e-12)
                for move in (a,b):
                    q = retime(move.path).reshape(len(CLOCK),2,8)[:,:,:6]
                    self.assertTrue((q>=np.array(LIMITS)[:,0]).all())
                    self.assertTrue((q<=np.array(LIMITS)[:,1]).all())
            if len(closed)==2:
                paths = [bridge(m[0].path[-1],m[1].path[0]) for m in (closed,opened)]
                np.testing.assert_allclose(*paths,atol=1e-12)
        self.assertGreaterEqual((CLOCK=='rest').sum()*DT,SCORE['rest_s'])

    def test_cooperation_and_clock(self):
        for seed,i in [(992000,243),(992000,498),(990000,475),(994000,280),(994000,346)]:
            items = [sample(seed,i,s) for s in SIDES]
            a,b = schedule(items,seed,i,self.base)
            count = 2*len(CLOCK)+len(bridge(a.path[-1],b.path[0]))
            actual,negative = [episode(self.lib,seed,i,self.base,True,True,o,True) for o in (False,True)]
            self.assertTrue(all(r['success'] for r in actual),actual)
            self.assertTrue(any(r['grippers']=='LR' for r in actual))
            self.assertFalse(any(r['sustained_lift'] or r['success'] for r in negative))
            self.assertTrue(all(r['world_steps']==count for r in actual+negative))
            stat = summary([dict(r,scene=0) for r in actual])
            self.assertEqual(stat['world_steps'],count)
            self.assertAlmostEqual(stat['placements_per_sim_minute'],120/(count*DT))

    def test_clock_score_preserves_thresholds(self):
        item = sample(990000,0,'L')
        t = np.zeros((STEPS,25))
        t[:,:2] = item.goal
        t[:,2] = item.size[2]/2+.10
        t[:,3] = 1.
        t[:,4] = 3
        t[PHASE=='rest',4] = 4
        t[PHASE=='rest',2] -= .1
        for _ in range(2):
            a = reduce_trace(t,item,'',False)
            b = score(t,item,'',PHASE.copy())
            self.assertEqual(a,b)
            t[-100,8] = .6
            t[PHASE=='hold',4] = 1
        self.assertEqual(b.stable,99)
        self.assertLess(b.both/b.frames,.9)

    def test_wrist_clearance_and_blocked(self):
        from unittest.mock import patch
        from train.v3.planner import observation
        from .plan import side_clamp
        from .clearance import clear
        for i in (280,346):
            items = [sample(994000,i,s) for s in SIDES]
            e = observation(items[1],994000,i,1)
            self.assertFalse(clear(side_clamp(e,False,variant='orthogonal')))
            a,b = schedule(items,994000,i,self.base)
            self.assertTrue(clear(a.path,bridge(a.path[-1],b.path[0]),b.path))
            with patch('train.v4.plan.clear',return_value=False):
                rows = episode(self.lib,994000,i,self.base,True)
                self.assertTrue(all(r['strategy']=='blocked' and not r['success'] for r in rows))

    def test_no_skipped_or_substituted_controls(self):
        rows = episode(self.lib,990000,1,self.base,detailed=True)
        with self.assertRaises(ValueError):
            compare(rows,rows,rows[:1])
        with self.assertRaises(ValueError):
            compare(rows,rows,[dict(r,world_steps=10) for r in rows])
        with self.assertRaises(ValueError):
            summary(rows[:1])


if __name__=='__main__':
    unittest.main()
