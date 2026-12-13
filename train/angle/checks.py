"""Geometry, negative controls, sensor boundaries and regression gates."""
import tempfile
import unittest
from dataclasses import replace
import numpy as np

from sim.scene import sample,SIDES
from train.depth.observe import clouds
from train.depth.bench import BASE
from train.v4.geometry import model
from train.v4.plan import schedule
from warpbench.native import compile_trace
from .fit import observations
from .bench import evaluate, run
from train.v4.world import execute
from sim.scene import DT
from .report import compare


class Angle(unittest.TestCase):
    def test_pose_uses_only_measured_points(self):
        for i,j in [(8,1),(72,0)]:
            seed = 995000
            items = [sample(seed,i,s) for s in SIDES]
            xyz = clouds(model(items,True),seed,i,'1080p')
            masked = [replace(o,xy=None,yaw=None,error=None,yaw_error=None,
                              size=None,kind=None,mu=None,kg=None) for o in items]
            prior,fit = observations(masked,xyz)
            self.assertEqual((prior,fit),observations(items,xyz))
            self.assertLess(abs(fit[j].yaw-items[j].yaw),np.deg2rad(1))
            self.assertGreater(abs(prior[j].yaw-items[j].yaw),np.deg2rad(5))
            self.assertIsNone(observations(masked,[np.empty((0,3))]*2)[1][j])

    def test_wedged_control(self):
        with tempfile.TemporaryDirectory() as tmp:
            rows = evaluate((996000,383),compile_trace(tmp))
        b = next(r for r in rows if r['mode']=='1080p' and r['policy']=='previous'
                 and r['arm']=='R')
        self.assertEqual(b['open_outcome'],'success')
        for r in rows:
            if r['policy']=='fitted':
                self.assertEqual(r['outcome'],'success')
                self.assertFalse(r['open_lift'])
                self.assertNotEqual(r['open_outcome'],'success')
                if r['arm']=='R':
                    self.assertEqual(r['strategy'],'cross')

    def test_no_narrow_fallback(self):
        items = [sample(996000,383,s) for s in SIDES]
        items[1] = replace(items[1],size=(.120,.125,.09))
        moves = schedule(items,0,0,BASE,observations=items,guard=True)
        self.assertEqual(moves[0].strategy,'blocked')
        with self.assertRaises(ValueError):
            schedule(items,0,0,BASE,guard=True)

    def test_clearance_regressions(self):
        with tempfile.TemporaryDirectory() as tmp:
            lib = compile_trace(tmp)
            for key in ((996000,127),(997000,119),(997000,155),(997000,207)):
                for row in evaluate(key,lib):
                    if row['policy']=='fitted':
                        self.assertEqual(row['outcome'],'success')
                        self.assertFalse(row['open_lift'])
                        self.assertNotEqual(row['open_outcome'],'success')
                        if key==(996000,127) and row['arm']=='R':
                            self.assertEqual(row['strategy'],'clamp')

    def test_overlap_keeps_control_and_route(self):
        seed,i = 998000,449
        items = [sample(seed,i,s) for s in SIDES]
        m = model(items,True)
        obs = observations(items,clouds(m,seed,i,'1080p'))[1]
        with tempfile.TemporaryDirectory() as tmp:
            lib = compile_trace(tmp)
            for opened in (False,True):
                moves = schedule(items,seed,i,BASE,opened,observations=obs,guard=True)
                self.assertEqual(moves[0].strategy,'cross')
                ref = execute(lib,m,items,moves,seed,i,False)
                result = run(lib,m,items,obs,seed,i,True,opened)
                for a,b in zip(ref,result):
                    self.assertEqual(a['world_steps']-b['world_steps'],round(.20/DT))
                    self.assertEqual(a['strategy'],b['strategy'])
                    self.assertEqual(b['success'],not opened)
                    self.assertEqual(b['sustained_lift'],not opened)

    def test_terminal_rest_and_controls(self):
        with tempfile.TemporaryDirectory() as tmp:
            lib = compile_trace(tmp)
            old = evaluate((999000,330),lib)
            new = evaluate((999000,330),lib,settle=True)
        for a,b in zip(old,new):
            if b['policy']=='previous':
                self.assertEqual(a,b)
            else:
                self.assertEqual(b['ticks']-a['ticks'],90)
                self.assertEqual(a['strategy'],b['strategy'])
                self.assertEqual(b['outcome'],'success')
                self.assertFalse(b['open_lift'])
                self.assertNotEqual(b['open_outcome'],'success')
                if b['mode']=='1080p' and b['arm']=='L':
                    self.assertEqual(a['outcome'],'unstable_placement')

    def test_gates(self):
        base = dict(seed='1',scene='0',name='cube',mode='720p',ticks='1000',
                    lift='1',hit='0',touch='0',drop='0',outcome='success',
                    open_lift='0',open_outcome='no_lift',strategy='parallel',yaw_deg='')
        pair = [dict(base,arm=s) for s in SIDES]
        self.assertTrue(compare(pair,pair)['passed'])
        for override in (dict(open_lift='1'),dict(outcome='no_lift'),dict(ticks='1001'),
                         dict(touch='1'),dict(open_outcome='success')):
            self.assertFalse(compare(pair,[dict(r,**override) for r in pair])['passed'])
