"""Policy, reference, training split and restart tests for the native MuJoCo job."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
from sim.control import targets
from sim.scene import SIDES, sample
from sim.trial import episode
from .agent import softmax, update
from .env import ACTIONS, K, N, adjust, simulator
from .evaluate import guard, load, prune
from .fit import DEMO, VALIDATION, fit


class GripTests(unittest.TestCase):
    def test_untouched_reference_and_control(self):
        with simulator(1) as run:
            for opened in (False,True):
                rows = run(617034,np.zeros(4,dtype=int),opened)
                for scene in range(2):
                    original = episode(617034,scene,opened)
                    for i,row in enumerate(original):
                        self.assertEqual(rows[scene*2+i],dict(row,action='original'))
            active = run(617034,np.full(6,1))
            self.assertTrue(any(r['success'] for r in active))
            control = run(617034,np.full(6,1),True)
            self.assertFalse(any(r['success'] for r in control))

    def test_action_bounds_and_jaws(self):
        for arm in SIDES:
            for opened in (False,True):
                item = sample(617034,2,arm)
                path = targets(arm,item,opened)
                for a in range(K):
                    changed = path.copy()
                    adjust(arm,changed,a,opened)
                    np.testing.assert_array_equal(changed[0],path[0])
                    np.testing.assert_allclose(changed[-1],path[-1],atol=1.e-10)
                    self.assertGreaterEqual(changed[:,6:].min(),path[:,6:].min()-1.e-10)
                    self.assertLessEqual(changed[:,6:].max(),path[:,6:].max()+1.e-10)
                    if opened:
                        np.testing.assert_array_equal(changed[:,6:],path[:,6:])
                with self.assertRaises(ValueError):
                    adjust(arm,path,K,opened)

    def test_actor_and_clipping(self):
        logits,values = np.zeros((N,K)),np.zeros(N)
        states = np.zeros(2,dtype=int)
        a = np.array([0,1])
        update(logits,values,states,a,np.full(2,1/K),np.array([1.,0.]),epochs=1)
        self.assertGreater(logits[0,0],logits[0,1])
        self.assertGreater(values[0],0)
        np.testing.assert_array_equal(logits[1:],0)
        p = softmax(logits[states])
        stats = update(logits,values,states,a,np.array([p[0,0]/1.4,p[1,1]/.6]),
                       np.array([1.,0.]),epochs=1)
        self.assertEqual(stats['clip_fraction'],1.)

    def test_guard_rejects_trading_successes(self):
        r = dict(arm='L',scene=1,seed=VALIDATION,name='apple',success=False,
                 sustained_lift=True,collision='',premature_release=False,early_touch=False,
                 joint_violation_rad=0.,outcome='unstable_placement')
        ok = dict(r,success=True,outcome='success')
        states = np.zeros(2,dtype=int)
        action = np.ones(N,dtype=int)
        self.assertEqual(guard(states,action,[ok,r],[r,ok])[0],0)
        self.assertEqual(guard(states,action,[ok,r],[ok,ok])[0],1)
        self.assertEqual(guard(states,action,[ok,r],[ok,dict(ok,early_touch=True)])[0],0)

    def test_partner_regression_removes_only_affected_choices(self):
        r = dict(arm='R',scene=0,seed=VALIDATION,name='cup',success=True,
                 sustained_lift=True,collision='',premature_release=False,early_touch=False,
                 joint_violation_rad=0.,outcome='success')
        ref = [dict(r,arm='L'),r]
        selected = np.array([2,0,4])
        new = [ref[0],dict(r,success=False,outcome='unstable_placement')]
        np.testing.assert_array_equal(prune([0,1],selected,ref,new),[0,0,4])
        np.testing.assert_array_equal(prune([0,1],selected,ref,ref),selected)

    def test_resume_and_split(self):
        seen = set()
        def fixture(seed,actions,difficulty=1.):
            seen.add(seed)
            return [dict(success=bool(a==1),sustained_lift=True,collision='',
                         premature_release=False,outcome='success' if a==1 else 'outside_target',
                         early_touch=False) for a in actions]
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            d = Path(tmp)
            ref = fit(fixture,d/'continuous',2,30,30)
            fit(fixture,d/'broken',1,30,30)
            actual = fit(fixture,d/'broken',2,30,30,True)
            np.testing.assert_array_equal(ref,actual)
            self.assertEqual(seen,{DEMO,DEMO+1,DEMO+2})
            with self.assertRaises(ValueError):
                fit(fixture,d/'broken',3,60,30,True)
            p = d/'invalid.json'
            p.write_text(json.dumps(dict(schema=0,table=[K]*N,actions=list(ACTIONS))))
            with self.assertRaises(ValueError):
                load(p)


if __name__ == '__main__':
    unittest.main()
