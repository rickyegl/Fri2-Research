"""Safety bounds and paired execution checks for simulated slide regulation."""
from concurrent.futures import ThreadPoolExecutor
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

from train.v4.timing import CLOCK
from warpbench.native import PHASE, compile_trace
from .assets import CACHE
from .bench import execute
from .effort import MAX_TRAVEL, RATE, SAMPLE, TARGET_N, correction, regulate
from .ggx_proposals import observe
from .grip_bench import MODES, paired, summarize
from .selection import select
from .world import load, model, scenario


class GripChecks(unittest.TestCase):
    def test_adjustment_bounds(self):
        self.assertEqual(correction(2.,0.,MAX_TRAVEL),RATE)
        self.assertEqual(correction(0.,RATE,MAX_TRAVEL),RATE)
        self.assertEqual(correction(2.,RATE,RATE),RATE)
        self.assertEqual(correction(TARGET_N,RATE,MAX_TRAVEL),RATE)
        self.assertLess(correction(32.,RATE,MAX_TRAVEL),RATE)
        self.assertEqual(correction(32.,0.,MAX_TRAVEL),0.)
        with self.assertRaises(ValueError):
            correction(np.nan,0.,MAX_TRAVEL)

    def test_sample_timing_active_hand_and_release(self):
        for clock in (PHASE,CLOCK):
            phases = clock[np.flatnonzero(clock=='lift')[0]:]
            for mode in ('lift','lower','fixed'):
                data = SimpleNamespace(actuator_force=np.zeros(16))
                data.actuator_force[14:16] = [-32.,-12.]
                carry = np.full((len(phases),16),.012)
                blocks = []
                info = regulate(lambda x: blocks.append(x.copy()),data,carry,phases,1,.005,mode)
                result = np.concatenate(blocks)
                start = np.flatnonzero(phases==('lower' if mode=='lower' else 'lift'))[0]
                stop = np.flatnonzero(phases=='release')[0]
                self.assertEqual(info['regulation_samples'],0 if mode=='fixed' else (stop-start)//SAMPLE)
                self.assertEqual(info['peak_correction_mm'],1.)
                self.assertEqual(len(result),len(phases))
                np.testing.assert_array_equal(result[:,:14],.012)
                np.testing.assert_array_equal(result[:start],.012)
                np.testing.assert_array_equal(result[phases=='retreat'],.012)
                self.assertAlmostEqual(result[stop-1,14],.011)
                np.testing.assert_array_equal(result[:,14],result[:,15])

    def test_minimum_gap_and_contact_loss(self):
        data = SimpleNamespace(actuator_force=np.zeros(16))
        data.actuator_force[6:8] = -15.
        phases = CLOCK[np.flatnonzero(CLOCK=='lift')[0]:]
        carry = np.full((len(phases),16),.0018)
        def lose_contact(_):
            data.actuator_force[7] = 0.
        info = regulate(lose_contact,data,carry,phases,0,0.,'lift')
        self.assertAlmostEqual(carry.min(),.0015)
        self.assertEqual(info['low_samples'],info['regulation_samples']-1)
        self.assertEqual(info['peak_correction_mm'],.3)

    def test_audit_rejects_incomplete_trials(self):
        with self.assertRaises(ValueError):
            summarize([],1)


@unittest.skipUnless((CACHE/'assets.json').exists(),'run train.gazebo.assets first')
class PinnedGripChecks(unittest.TestCase):
    def test_frozen_motion_and_no_squeeze(self):
        asset = load('ycb_037_scissors')
        seed,i = 984957,10
        m = model(asset,*scenario(asset[0],seed,i))
        item,j,xyz,obs,_ = observe(m,asset[0],seed,i)
        with TemporaryDirectory() as tmp, ThreadPoolExecutor(3) as pool:
            lib = compile_trace(tmp)
            plan,_ = select(lib,pool,obs[0],xyz,j)
            moves,clock = plan
            original = moves[0].path.copy()
            rows = paired(lib,m,item,j,i,plan)
            with self.assertRaises(ValueError):
                execute(lib,m,j,item,moves[1],True,clock=clock,grip_mode='lift')
            with self.assertRaises(ValueError):
                execute(lib,m,j,item,moves[0],False,clock=clock,grip_mode='lift')
        self.assertEqual(tuple(r['mode'] for r in rows),MODES)
        self.assertEqual(rows[0]['outcome'],'premature_release')
        self.assertEqual(rows[3]['outcome'],'success')
        self.assertGreater(rows[3]['samples'],rows[2]['samples'])
        self.assertEqual(len({r['seconds'] for r in rows}),1)
        self.assertFalse(rows[-1]['lift'])
        self.assertFalse(rows[-1]['samples'])
        np.testing.assert_array_equal(original,moves[0].path)
