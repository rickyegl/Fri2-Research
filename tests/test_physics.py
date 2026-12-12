"""No graphics or hardware dependencies. Install sim/requirements.txt to enable."""
import unittest
from importlib.util import find_spec
import numpy as np

if find_spec('mujoco'):
    import mujoco as mj
    from sim.scene import CATALOG, sample, DT, Y, SIDES
    from sim.control import ik
    from sim.trial import initial, episode, CYCLE, SCORE
    from sim.benchmark import summarize


@unittest.skipUnless(find_spec('mujoco'), 'optional MuJoCo extra')
class ContactPhysics(unittest.TestCase):
    def test_stratified(self):
        self.assertEqual(len(CATALOG),30)
        for side in SIDES:
            names=[sample(8,i,side).name for i in range(30)]
            self.assertEqual(set(names),set(CATALOG))
            self.assertEqual(sample(10,2,side),sample(10,2,side))
            self.assertNotEqual(sample(10,2,side),sample(11,2,side))

    def test_fk_and_unconstrained_items(self):
        m,d,ctrl=initial([sample(42,0,s) for s in SIDES])
        self.assertEqual((m.nu,m.nq,m.neq),(16,30,0))
        self.assertEqual(len(ctrl),round(CYCLE/DT))
        for j,s in enumerate(SIDES):
            self.assertEqual(m.joint(s+'free').type[0],mj.mjtJoint.mjJNT_FREE)
            for x,y,z,angle in [(.37,Y[s],.15,.3),(.42,Y[s]-.08,.004,-.41)]:
                q=ik(s,(x,y,z),angle)
                d.qpos[j*8:j*8+6]=q
                mj.mj_forward(m,d)
                np.testing.assert_allclose(d.site(s+'tip').xpos,[x,y,z],atol=1e-7)
                np.testing.assert_allclose(d.site(s+'tip').xmat.reshape(3,3)[:,0],
                                           [np.cos(angle),np.sin(angle),0],atol=1e-7)
        with self.assertRaises(ValueError):ik('R',(2,1,0),0)

    def test_no_contact_no_credit(self):
        rows=episode(42,0,disable=True)
        self.assertFalse(any(r['success'] for r in rows))
        self.assertTrue(all(r['peak_rise_m']<.02 for r in rows))

    def test_measured_pair_and_audit(self):
        rows=episode(42,2)
        self.assertEqual(rows,episode(42,2))
        for r in rows:
            self.assertTrue(r['success'])
            self.assertGreaterEqual(r['min_carry_rise_m'],SCORE['lift_m'])
            self.assertGreaterEqual(r['bilateral_fraction'],SCORE['min_bilateral'])
            self.assertGreaterEqual(r['stable_s'],SCORE['rest_s'])
        with self.assertRaises(ValueError):summarize(rows,42,2,False)
        batch=episode(42,0)
        report=summarize(batch,42,2,False)
        self.assertEqual(report['overall']['attempts'],2)
        with self.assertRaises(ValueError):summarize(batch*2,42,4,False)
