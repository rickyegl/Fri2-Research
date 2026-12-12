"""Test the observation boundary and paired physics comparison."""
from dataclasses import replace
import tempfile
import unittest

import numpy as np
from sim.scene import SIDES, sample, build
from train.v4.plan import schedule
from warpbench.native import compile_trace, episode_fast
from .bench import BASE, rollout
from .observe import estimate, observe
from .report import summarize


class MixedDepth(unittest.TestCase):
    def test_observation_isolation(self):
        items = [sample(617034,1,s) for s in SIDES]
        m = build(items)
        groups = m.geom_group.copy()
        a = observe(m,items,617034,1,'1080p')
        scrubbed = [replace(it,xy=None,yaw=None,error=None,yaw_error=None,size=None,
                            kg=None,mu=None,kind=None) for it in items]
        b = observe(m,scrubbed,617034,1,'1080p')
        self.assertEqual(a,b)
        np.testing.assert_array_equal(m.geom_group,groups)
        for it,o in zip(items,b):
            self.assertLess(np.linalg.norm(np.subtract(o.xy,it.xy)),.006)
            self.assertEqual(o.error,(0.,0.))
        old = schedule(items,617034,1,BASE,observations=a)
        new = schedule(scrubbed,99999,40,BASE,observations=b)
        np.testing.assert_array_equal(old[0].path,new[0].path)
        self.assertIsNone(estimate('plate',(0,0),np.empty((0,3))))

    def test_exact_reference_and_open_control(self):
        seed,i = 617034,124
        items = [sample(seed,i,s) for s in SIDES]
        m = build(items)
        with tempfile.TemporaryDirectory() as tmp:
            lib = compile_trace(tmp)
            a = rollout(lib,m,items,None,seed,i,'legacy',False)
            self.assertEqual(a,episode_fast(lib,seed,False,i))
            obs = observe(m,items,seed,i,'1080p')
            b = rollout(lib,m,items,obs,seed,i,'legacy',True)
            # Known oversized-shirt control. Keep this failure visible.
            self.assertFalse(b[1]['success'])
            self.assertTrue(b[1]['sustained_lift'])

    def test_pairing(self):
        a = dict(seed='1',scene='0',arm='L',policy='legacy',name='can',ticks='1000',
                 outcome='success',open_outcome='no_lift',open_lift='0',lift='1',
                 hit='0',width_mm='',height_mm='',center_mm='')
        b = dict(a,arm='R',outcome='no_lift')
        s = summarize([a,b],[dict(a,outcome='lost_grip'),dict(b,outcome='success')])
        self.assertEqual((s['placed'],s['gains'],s['losses'],s['seconds']),(1,1,1,2.))
        with self.assertRaises(ValueError):
            summarize([a,b],[b,a])
