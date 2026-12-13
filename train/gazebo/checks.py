"""Offline unit tests plus opt-in integration checks when the pinned cache exists."""
from dataclasses import replace
import json
import struct
from tempfile import TemporaryDirectory
import unittest

import mujoco as mj
import numpy as np

from sim.scene import DT, Item, SIDES
from sim.trial import CYCLE
from warpbench.native import compile_trace
from .assets import CACHE, PIN, load_stl
from .effort import adjustment, INCREMENT
from .bench import execute, cross_section, perceive, plan, plan_pair, summarize, trials
from .world import cavity, load, model, reset, scenario


class Checks(unittest.TestCase):
    def test_effort_confirmation_and_limits(self):
        def sample(left,right):
            return np.array([left,right]),np.full(2,.02),np.zeros(2)

        both = sample(4.,4.)
        one = sample(4.,0.)
        limits = np.array([.003,.003])
        state,delta = adjustment([one,one],limits)
        self.assertEqual(state,'checking')
        np.testing.assert_allclose(delta,[0,INCREMENT])
        self.assertEqual(adjustment([one,both],limits)[0],'checking')
        self.assertEqual(adjustment([both,both],limits)[0],'ready')
        self.assertEqual(adjustment([one,one],np.zeros(2))[0],'unconfirmed')
        self.assertEqual(adjustment([both,sample(np.inf,4.)],limits)[0],'invalid')
        closed = sample(4.,4.)
        closed[1][0] = 0.
        self.assertNotEqual(adjustment([closed,closed],limits)[0],'ready')
        moving = sample(4.,4.)
        moving[2][1] = .2
        self.assertNotEqual(adjustment([both,moving],limits)[0],'ready')

    def test_effort_budget_includes_aborted_attempts(self):
        rows = [dict(mode='grip',strategy='single',outcome='success',lift=1,extra_steps=20),
                dict(mode='grip',strategy='clamp',outcome='unconfirmed',lift=0,extra_steps=160)]
        self.assertAlmostEqual(summarize(rows)['correct_per_sim_min'],60/(2*CYCLE+180*DT))

    def test_stl_order_and_truncation(self):
        tri = struct.pack('<12fH',0,0,1, 1,0,0, 0,1,0, 0,0,0, 0)
        raw = bytes(80)+struct.pack('<I',2)+2*tri
        v,f = load_stl(raw)
        self.assertEqual(v.shape,(3,3))
        np.testing.assert_equal(v[f[0]],[[1,0,0],[0,1,0],[0,0,0]])
        with self.assertRaises(ValueError):
            load_stl(raw[:-1])

    def test_unobservable(self):
        for pts in [np.empty((0,3)),np.full((200,3),np.nan),np.zeros((300,3))]:
            self.assertIsNone(perceive('ycb_024_bowl',(.4,.05),pts))

    def test_rim_or_exterior_from_points(self):
        radius,angle = np.meshgrid(np.linspace(0,.1,80),np.linspace(0,2*np.pi,192))
        for slope,strategy in [(2.,'rim'),(.3,'clamp')]:
            height = np.maximum(.005,.045-slope*(.1-radius))
            xyz = np.stack((.4+radius*np.cos(angle),.27+radius*np.sin(angle),height),-1)
            obs = perceive('ycb_024_bowl',(.4,.05),xyz.reshape(-1,3))
            active,control = [plan(obs,0,k) for k in (False,True)]
            self.assertEqual(active.strategy,strategy)
            self.assertEqual(active.owners,('LR',''))
            self.assertEqual(control.strategy,strategy)
            np.testing.assert_allclose(active.path[0],control.path[0])
            self.assertGreater(np.max(abs(active.path-control.path)),.001)
            self.assertEqual(plan(obs,0,False,True).strategy,'rim')

    def test_missing_plate_edge(self):
        r,a = np.meshgrid(np.linspace(0,.1,80),np.linspace(0,2*np.pi,192))
        xyz = np.stack((.4+r*np.cos(a),.27+r*np.sin(a),.005+.2*r),-1).reshape(-1,3)
        partial = xyz[xyz[:,1]<.34]
        obj,_ = perceive('ycb_029_plate',(.4,.04),partial)
        np.testing.assert_allclose(obj.xy,[.4,.27],atol=.0015)
        self.assertAlmostEqual(obj.size[0],.20,delta=.002)

    def test_palm_clearance(self):
        obs = Item('ball','fruit',(.109,.112,.125),0.,0.,(.4,.27),(.4,.06),0.,(0.,0.),0.),0.
        self.assertEqual(plan(obs,0,False,True).strategy,'single')
        self.assertEqual(plan(obs,0,False).strategy,'clamp')
        # Preserve already feasible two-hand approaches on the narrow hand.
        np.testing.assert_equal(plan(obs,1,False).path,plan(obs,1,False,True).path)

    def test_cross_section_preserves_object_translation(self):
        # A narrow, laterally offset handle joins the broad head.
        handle_x,handle_y = np.meshgrid(np.linspace(.410,.430,20),np.linspace(.19,.33,64))
        head_x,head_y = np.meshgrid(np.linspace(.375,.445,64),np.linspace(.30,.35,24))
        xyz = np.concatenate([
            np.column_stack((handle_x.ravel(),handle_y.ravel(),np.full(handle_x.size,.016))),
            np.column_stack((head_x.ravel(),head_y.ravel(),np.full(head_x.size,.018))),
        ])
        obj = Item('ycb_033_spatula','utensil',(.070,.16,.018),0.,0.,(.410,.270),(.44,.05),0.,(0.,0.),0.)
        local = cross_section(obj,xyz,'L')
        self.assertAlmostEqual(local.size[0],.020,delta=.001)
        self.assertAlmostEqual(local.xy[0],.420,delta=.001)
        np.testing.assert_allclose(np.subtract(local.goal,local.xy),np.subtract(obj.goal,obj.xy))
        grip,control = plan_pair((obj,0.),xyz,0)
        self.assertEqual(grip.strategy,'cross_section')
        self.assertEqual(grip.owners,control.owners)
        np.testing.assert_allclose(grip.path[:,:6],control.path[:,:6])
        self.assertGreater(np.max(control.path[:,6:8]-grip.path[:,6:8]),.005)
        banana = replace(obj,name='ycb_011_banana')
        self.assertIsNone(cross_section(banana,xyz,'L'))
        prior,_ = plan_pair((obj,0.),xyz,0,previous=True)
        self.assertEqual(prior.strategy,'single')

    def test_blocked_requests_still_cost_time(self):
        rows = [dict(mode=m,strategy=k,outcome=o,lift=int(o=='success'))
                for m in ['grip','open']
                for k,o in [('blocked','no_fit'),('single','success')]]
        r = summarize(rows)
        self.assertEqual((r['requests'],r['misses'],r['executed_controls']),(2,1,1))
        self.assertEqual((r['open_lifts'],r['open_successes']),(1,1))
        self.assertAlmostEqual(r['correct_per_sim_min'],60/(2*CYCLE))


@unittest.skipUnless((CACHE/'assets.json').exists(),'run train.gazebo.assets first')
class PinnedModels(unittest.TestCase):
    def test_geometry_and_inertia(self):
        manifest = json.loads((CACHE/'assets.json').read_text())
        self.assertEqual(manifest['source'],PIN)
        self.assertEqual(len(manifest['assets']),79)
        for meta in manifest['assets']:
            name = meta['name']
            with self.subTest(name=name):
                asset = load(name)
                self.assertEqual(asset[0],meta)
                items,j = scenario(meta,984211,0)
                m = model(asset,items,j)
                b = m.body('Litem')
                self.assertAlmostEqual(b.mass[0],meta['kg'])
                np.testing.assert_allclose(b.ipos,meta['com'],atol=1e-8)
                rot = np.empty(9)
                mj.mju_quat2Mat(rot,b.iquat)
                rot = rot.reshape(3,3)
                inertia = rot@np.diag(b.inertia)@rot.T
                np.testing.assert_allclose(inertia[[0,1,2,0,0,1],[0,1,2,1,2,2]],
                                           meta['inertia'],atol=1e-8,rtol=1e-4)
                self.assertLess(meta['max_bound_change_mm'],4)
                self.assertEqual(sum(m.geom_group==4),meta['parts'])
                self.assertFalse(m.geom_contype[m.geom_group==5].any())
                self.assertFalse(m.geom_conaffinity[m.geom_group==5].any())
                if name[4:7] in ('024','025','029','065'):
                    view,contact = cavity(m,j)
                    self.assertGreater(view,10.)
                    self.assertLess(abs(view-contact),5.)

    def test_two_hand_recovery_and_empty_control(self):
        from train.plates.depth import scan, cloud
        asset = load('ycb_029_plate')
        seed,index = 984314,2
        items,j = scenario(asset[0],seed,index)
        m = model(asset,items,j)
        reset(m,items,j)
        item = items[j]
        xyz = cloud(scan(m,j,'1080p',half_zone=.405),'1080p',seed,index,stream=j)
        obj,inset = perceive(item.name,item.goal,xyz)
        width,length,height = obj.size
        # Inject a 12 mm diameter error in the perception result.
        obs = replace(obj,size=(width+.012,length+.012,height)),inset
        active,control = plan_pair(obs,xyz,j)
        self.assertEqual(active.strategy,'clamp')
        original = active.path.copy()
        with TemporaryDirectory() as tmp:
            lib = compile_trace(tmp)
            before = execute(lib,m,j,item,active)
            after = execute(lib,m,j,item,active,feedback=True)
            opened = execute(lib,m,j,item,control)
        self.assertEqual(before['outcome'],'no_lift')
        self.assertEqual(after['outcome'],'success')
        self.assertGreater(after['max_adjustment_mm'],0)
        self.assertGreater(after['extra_steps'],0)
        self.assertFalse(opened['lift'])
        np.testing.assert_equal(original,active.path)

    def test_reset_and_controls(self):
        with TemporaryDirectory() as tmp:
            lib = compile_trace(tmp)
            for name in ['ycb_024_bowl','ycb_029_plate','ycb_053_mini_soccer_ball']:
                asset = load(name)
                items,j = scenario(asset[0],984211,0)
                m = model(asset,items,j)
                items,j = scenario(asset[0],984211,2)
                reset(m,items,j)
                np.testing.assert_allclose(mj.MjData(m).qpos[16:18],items[j].xy)
                np.testing.assert_allclose(m.geom_friction[m.geom_group==4,0],items[j].mu)
                rows = trials(asset[0],lib,984211,4,CACHE)
                self.assertEqual({r['side'] for r in rows},set(SIDES))
                result = summarize(rows)
                self.assertEqual(result['executed_controls'],4)
                self.assertEqual(result['open_lifts'],0)
                if 'ball' not in name:
                    self.assertEqual(result['successes'],4)


if __name__=='__main__':
    unittest.main()
