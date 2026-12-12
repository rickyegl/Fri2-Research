"""Neural optimization, feedback causality and unchanged simulation tests."""
from pathlib import Path
import tempfile
import unittest
import numpy as np

from train.grip.env import N, STEPS, rollout
from warpbench.native import compile_trace
from . import net, control as c
from .fit import INIT, fingerprint, save, restore
from .world import episode


class V2(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.lib = compile_trace(cls.tmp.name)
        cls.p = net.init(np.random.default_rng(INIT))
        cls.base = np.zeros(N,dtype=int)
        cls.base[::3] = 2

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_reference_identity(self):
        from sim.scene import SIDES,sample
        from train.grip.env import state
        for i,opened in [(0,False),(2,False),(2,True),(199,False)]:
            actions = [self.base[state(s,sample(617034,i,s).name)] for s in SIDES]
            ref = rollout(self.lib,617034,opened,1.,(i,actions))
            for r in ref:
                r.pop('action')
            actual,_ = episode(self.lib,617034,i,self.base,np.zeros(N,bool),self.p,opened=opened)
            self.assertEqual(ref,actual)

    def test_grip_and_control(self):
        for opened in (False,True):
            rows,(obs,commands,path) = episode(self.lib,617034,2,np.zeros(N,int),
                  np.ones(N,bool),self.p,opened=opened,inspect=True)
            self.assertEqual((c.TICKS,c.STRIDE,STEPS),(233,10,2330))
            self.assertEqual(obs.shape,(233,2,64))
            self.assertTrue(np.isfinite(obs).all())
            self.assertTrue(np.array_equal(obs[0,:,49:],np.zeros((2,15))))
            self.assertGreater(np.max(np.abs(commands-path)),0.)
            if opened:
                np.testing.assert_array_equal(commands[:,[6,7,14,15]],path[:,[6,7,14,15]])
                self.assertFalse(any(r['success'] or r['sustained_lift'] for r in rows))
            else:
                self.assertTrue(all(r['success'] for r in rows),rows)
                self.assertTrue((obs[:,:,49:51].sum(axis=2)==2).any(axis=0).all())

    def test_feedback_response(self):
        x = np.zeros((2,64),'f')
        x[:,49:51] = 1
        x[:,53:55] = .5
        u = np.zeros((2,4))
        before = c.feedback(x,4,u,np.zeros(2))
        x[0,57] = -.75
        after = c.feedback(x,4,u,np.zeros(2))
        self.assertLess(after[0,3],before[0,3])
        np.testing.assert_array_equal(before[1],after[1])
        x[0,50] = 0.
        self.assertLess(c.feedback(x,4,u,np.zeros(2))[0,3],0)
        self.assertTrue((np.abs(after)<=c.CAP).all())

    def test_advantage_and_policy_gradient(self):
        rewards = np.zeros((2,3,2),'f')
        rewards[0,-1,1] = 1.
        advantages = net.gae(rewards,np.zeros_like(rewards))
        np.testing.assert_allclose(advantages[0,:,1],[(net.LAMBDA*net.GAMMA)**2,net.LAMBDA*net.GAMMA,1.])
        self.assertFalse(advantages[1].any() or advantages[0,:,0].any())
        x = np.random.default_rng(43).normal(size=(4,64))
        p = {k:v.astype(float) for k,v in self.p.items()}
        h = net.forward(p,'pi',x,True)
        g = net.backward(p,'pi',h,np.ones_like(h[-1]))
        for key in ('piw0','piw1','piw2'):
            idx = np.unravel_index(np.abs(g[key]).argmax(),g[key].shape)
            delta = 1.e-5
            p[key][idx] += delta
            plus = net.forward(p,'pi',x).sum()
            p[key][idx] -= 2*delta
            minus = net.forward(p,'pi',x).sum()
            p[key][idx] += delta
            self.assertAlmostEqual(g[key][idx],(plus-minus)/(2*delta),places=6)

    def test_checkpoint_and_update(self):
        p = {k:v.copy() for k,v in self.p.items()}
        opt = {}
        _,sample = episode(self.lib,930001,0,self.base,np.ones(N,bool),p,training=True)
        stats = net.update(p,opt,[sample],np.random.default_rng(4),epochs=1)
        self.assertGreater(stats['active_actions'],0)
        self.assertFalse(np.array_equal(p['piw0'],self.p['piw0']))
        path = Path(self.tmp.name)/'resume.npz'
        save(path,p,opt,self.base,[{'update':1}],dict(fingerprint=fingerprint()))
        q,n,base,_ = restore(path)
        np.testing.assert_array_equal(base,self.base)
        for params,optim in [(p,opt),(q,n)]:
            net.update(params,optim,[sample],np.random.default_rng(7),epochs=1)
        for key in p:
            np.testing.assert_array_equal(p[key],q[key])


if __name__=='__main__':
    unittest.main()
