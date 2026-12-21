"""Offline unit tests plus opt-in integration checks when the pinned cache exists."""
from dataclasses import replace
import json
import struct
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

from sim.scene import DT, Item, SIDES
from sim.trial import CYCLE
from warpbench.native import compile_trace
from .assets import CACHE, PIN, load_stl
from .effort import adjustment, INCREMENT
from .opposed import BOARD, BLOCKS, SKILLET, SUGAR, skillet_fit
from .pinch import pinch
from .bench import MUG, mug_wall, closure, execute, cross_section, perceive, plan, plan_pair, summarize, trials
from .world import cavity, load, model, reset, scenario


class Checks(unittest.TestCase):
    def test_close_channels_and_pad_identity(self):
        from train.v4.plan import Move
        frame = np.zeros((2,25))
        frame[:,4] = (5,2)
        frame[:,17:19] = [[.012,.011],[.019,.020]]
        ctrl = np.zeros(16)
        ctrl[6:8] = .009
        ctrl[14:16] = .016
        def report(who,strategy):
            return closure(Move(None,('',who),strategy),1,frame,ctrl)
        cross = report('L','edge_pinch')
        self.assertEqual((cross['close_required'],cross['close_touching']),('L0 L1','L1'))
        self.assertEqual((cross['L_command_mm'],cross['L_gap_mm']),(18.,23.))
        self.assertEqual(cross['R_gap_mm'],'')
        rim = report('LR','rim')
        self.assertEqual(rim['close_required'],'L0 L1 R0 R1')
        self.assertEqual(rim['close_touching'],'L0 R1')
        clamp = report('LR','clamp')
        self.assertEqual((clamp['close_required'],clamp['close_touching']),('L0 R1','R1'))
        self.assertEqual((clamp['R_command_mm'],clamp['R_gap_mm']),(32.,39.))
        frame[:,4] = (4,8)
        self.assertEqual(report('LR','clamp')['close_touching'],'none')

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

    def test_mug_wall_tracks_handle_and_body_origin(self):
        from train.grip.env import END
        angles = np.linspace(0,2*np.pi,72,endpoint=False)
        for j,turn in enumerate((.63,-2.5)):
            center = np.array([.4,.27*(1-2*j)])
            axis = np.array([np.cos(turn),np.sin(turn)])
            rim = center+.046*np.column_stack((np.cos(angles),np.sin(angles)))
            handle = center+np.linspace(.055,.069,18)[:,None]*axis
            xyz = np.vstack((np.c_[rim,np.full(len(rim),.081)],
                             np.c_[handle,np.full(len(handle),.05)]))
            goal = (.43,.05*(1-2*j))
            obs = perceive(MUG,goal,xyz)
            start,end,yaw = mug_wall(obs[0],xyz)
            np.testing.assert_allclose(start,center-.034*axis)
            np.testing.assert_allclose(end,goal-.046*axis)
            np.testing.assert_allclose([np.cos(yaw),np.sin(yaw)],-axis)
            active,opened = plan_pair(obs,xyz,j)
            self.assertEqual(active.strategy,'mug_wall')
            self.assertEqual(active.owners[j],SIDES[j])
            self.assertEqual(active.owners[1-j],'')
            self.assertEqual(active.owners,opened.owners)
            fingers = [8*j+6,8*j+7]
            np.testing.assert_array_equal(np.delete(active.path,fingers,axis=1),
                                          np.delete(opened.path,fingers,axis=1))
            np.testing.assert_allclose(opened.path[:,fingers],.0245)
            np.testing.assert_allclose(active.path[END['close']-1,fingers],.0015)
            self.assertEqual(plan_pair(obs,xyz,j,fixed_angle=True)[0].strategy,'single')

    def test_mug_rejects_incomplete_rim_or_ambiguous_handle(self):
        a = np.linspace(0,2*np.pi,60,endpoint=False)
        rim = np.column_stack((.046*np.cos(a),.046*np.sin(a),np.full(len(a),.081)))
        handle = np.tile([.06,0.,.05],(16,1))
        obs = perceive(MUG,(.4,.05),np.vstack((rim,handle)))
        for points in (rim, np.vstack((rim[:32],handle)), np.tile(rim[0],(30,1)),
                       np.vstack((rim,handle,handle*[-1,1,1])),
                       np.vstack((rim,handle,[np.nan,0.,0.]))):
            self.assertFalse(plan_pair(obs,points,0))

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

    def test_handle_angle_and_translation(self):
        # The handle is rotated relative to the overall detection.
        u,v = np.meshgrid(np.linspace(-.018,.018,25),np.linspace(-.065,.065,80))
        theta = np.deg2rad(20)
        c,s = np.cos(theta),np.sin(theta)
        xy = np.column_stack((u.ravel(),v.ravel()))@np.array([[c,s],[-s,c]])
        xyz = np.column_stack((xy+[.39,.26],np.full(len(xy),.04)))
        obj = Item('ycb_035_power_drill','box',(.12,.18,.06),0.,0.,
                   (.41,.27),(.44,.05),0.,(0.,0.),0.)
        candidate = pinch(obj,xyz,'L')
        self.assertAlmostEqual(candidate.yaw,theta,delta=np.deg2rad(2))
        self.assertAlmostEqual(candidate.size[0],.036,delta=.002)
        np.testing.assert_allclose(candidate.xy,[.39,.26],atol=.004)
        np.testing.assert_allclose(np.subtract(candidate.goal,candidate.xy),
                                   np.subtract(obj.goal,obj.xy))
        grip,control = plan_pair((obj,0.),xyz,0)
        self.assertEqual(grip.strategy,'edge_pinch')
        self.assertEqual(grip.owners,('L',''))
        np.testing.assert_array_equal(grip.path[:,:6],control.path[:,:6])
        self.assertGreater(np.max(control.path[:,6]-grip.path[:,6]),.005)
        self.assertEqual(plan_pair((obj,0.),xyz,0,fixed_angle=True)[0].strategy,'clamp')
        self.assertIsNone(pinch(obj,xyz[:10],'L'))
        self.assertIsNone(pinch(replace(obj,name='ycb_026_sponge'),xyz,'L'))
        wide = replace(obj,name='ycb_073-g_lego_duplo')
        x,y = np.meshgrid(np.linspace(-.048,.048,60),np.linspace(-.09,.09,100))
        cloud = np.column_stack((x.ravel()+.41,y.ravel()+.27,np.full(x.size,.04)))
        self.assertIsNone(pinch(wide,cloud,'R'))
        self.assertIsNotNone(pinch(wide,cloud,'L'))

    def test_tool_grasp_uses_local_width_and_preserves_translation(self):
        x,y = np.meshgrid(np.linspace(-.01,.01,20),np.linspace(-.09,.09,100))
        stem = np.column_stack((x.ravel(),y.ravel()))
        x,y = np.meshgrid(np.linspace(-.05,.05,50),np.linspace(.065,.09,16))
        xy = np.vstack((stem,np.column_stack((x.ravel(),y.ravel()))))+[.4,.27]
        xyz = np.column_stack((xy,np.full(len(xy),.016)))
        for name in ['ycb_037_scissors','ycb_042_adjustable_wrench','ycb_048_hammer']:
            obj = Item(name,'box',(.1,.18,.016),0.,0.,(.4,.27),(.43,.05),0.,(0.,0.),0.)
            local = pinch(obj,xyz,'L')
            self.assertAlmostEqual(local.size[0],.020,delta=.001)
            np.testing.assert_allclose(np.subtract(local.goal,local.xy),np.subtract(obj.goal,obj.xy))
            if 'wrench' in name:
                self.assertGreater(local.xy[1],xy[:,1].mean()+.01)
            grip,control = plan_pair((obj,0.),xyz,0)
            self.assertEqual(grip.strategy,'edge_pinch')
            self.assertLess(grip.path[:,6:8].sum(1).min(),.001)
            self.assertGreater(control.path[:,6:8].sum(1).min(),.04)
            self.assertEqual(plan_pair((obj,0.),xyz,0,fixed_angle=True)[0].strategy,'single')

    def test_skillet_rotates_load_and_destination_with_handle(self):
        center = np.array([.40,-.20])
        angle = np.linspace(0,2*np.pi,96,endpoint=False)
        rim = np.column_stack((center+.132*np.column_stack((np.cos(angle),np.sin(angle))),
                               np.full(len(angle),.04)))
        for yaw in (0.,1.,-2.6):
            along = np.array([np.cos(yaw),np.sin(yaw)])
            across = np.array([-along[1],along[0]])
            handle = np.column_stack((center+np.linspace(.17,.29,48)[:,None]*along,
                                      np.full(48,.08)))
            xyz = np.vstack((rim,handle))
            obj,_ = perceive(SKILLET,(.41,-.06),xyz)
            pan,heading,mass = skillet_fit(obj,xyz)
            np.testing.assert_allclose(pan.xy,center,atol=1e-8)
            self.assertAlmostEqual(heading,yaw)
            np.testing.assert_allclose(mass,.024*along+.022*across)
            np.testing.assert_allclose(pan.goal+.083*along-.014*across,obj.goal)

    def test_skillet_requires_a_round_body_and_one_visible_handle(self):
        theta = np.linspace(0,2*np.pi,64,endpoint=False)
        rim = np.column_stack((.132*np.cos(theta),.132*np.sin(theta),np.full(64,.04)))
        handle = np.column_stack((np.linspace(.17,.29,32),np.zeros(32),np.full(32,.08)))
        obj, _ = perceive(SKILLET,(.41,-.06),np.vstack((rim,handle)))
        for bad in (rim,handle,np.vstack((rim[:30],handle)),np.vstack((rim,handle[:10])),
                    np.vstack((rim,handle,handle[:,[1,0,2]])),
                    np.vstack((rim*[1,0,1],handle)),np.vstack((rim*.6,handle)),
                    np.vstack((rim,handle,[np.nan,0.,.07]))):
            self.assertFalse(plan_pair((obj,0.),bad,0))

    def test_opposed_entry_and_translation(self):
        from sim.scene import build, sample
        from train.grip.env import END

        obj = Item(BOARD,'box',(.125,.148,.042),0.,0.,(.40,-.27),(.44,-.06),0.,(0.,0.),0.)
        # A lopsided top surface shifts both hands only along the contact edges.
        x,y = np.meshgrid(np.linspace(.37,.45,12),np.linspace(-.30,-.22,10))
        xyz = np.column_stack((x.ravel(),y.ravel(),np.full(x.size,.04)))
        grip,control = plan_pair((obj,0.),xyz,1)
        self.assertEqual((grip.strategy,grip.owners),('clamp',('','LR')))
        self.assertEqual(control.owners,grip.owners)
        np.testing.assert_array_equal(grip.path[:END['descend']],control.path[:END['descend']])
        np.testing.assert_allclose(grip.path[:,[6,7,14,15]],.04)
        m = build([sample(11,0,s) for s in SIDES])
        d = mj.MjData(m)

        def tips(move,phase):
            d.qpos[:16] = move.path[END[phase]-1]
            mj.mj_forward(m,d)
            return np.array([d.site(side+'tip').xpos for side in SIDES])

        pickup = tips(grip,'close')
        np.testing.assert_allclose(pickup.mean(0),[.41,-.27,.006],atol=1e-7)
        np.testing.assert_allclose(tips(grip,'lower').mean(0),[.45,-.06,.008],atol=1e-7)
        hover = tips(grip,'settle')
        np.testing.assert_allclose(hover[:,2],pickup[:,2],atol=1e-7)
        np.testing.assert_allclose(hover[:,1]-tips(grip,'descend')[:,1],[.020,-.020],atol=1e-7)
        np.testing.assert_allclose(tips(control,'close'),tips(grip,'descend'),atol=1e-7)
        self.assertLess(np.ptp(pickup[:,1]),np.ptp(tips(control,'close')[:,1]))
        old,_ = plan_pair((obj,0.),xyz,1,overhead=True)
        self.assertGreater(tips(old,'settle')[0,2],.14)

    def test_sugar_clamps_measured_ends_and_retreats_vertically(self):
        from sim.scene import build, sample
        from train.grip.env import END

        x,y = np.meshgrid(np.linspace(-.022,.022,8),np.linspace(-.045,.045,12))
        c,s = np.cos(.3),np.sin(.3)
        xyz = np.column_stack(((.4+c*x-s*y).ravel(),(.18+s*x+c*y).ravel(),np.full(x.size,.176)))
        obs = perceive(SUGAR,(.42,.06),xyz)
        obj,_ = obs
        grip,control = plan_pair(obs,xyz,0)
        self.assertEqual((grip.strategy,grip.owners),('clamp',('LR','')))
        self.assertEqual(plan_pair(obs,xyz,0,overhead=True)[0].strategy,'single')
        m = build([sample(11,0,s) for s in SIDES])
        d = mj.MjData(m)

        def tips(move,phase):
            d.qpos[:16] = move.path[END[phase]-1]
            mj.mj_forward(m,d)
            return np.array([d.site(side+'tip').xpos for side in SIDES])

        axis = np.array([-np.sin(obj.yaw),np.cos(obj.yaw)])
        pickup = tips(grip,'close')
        np.testing.assert_allclose(pickup.mean(0),[*obj.xy,.09],atol=1e-7)
        # Centers include two 35 mm slides. The 12 mm exterior pad
        # thickness and 12 mm commanded compression cancel on each end.
        np.testing.assert_allclose(pickup[0,:2]-pickup[1,:2],axis*(obj.size[1]+.070),atol=1e-7)
        np.testing.assert_allclose(tips(control,'close'),tips(grip,'descend'),atol=1e-7)
        for move in (grip,control):
            delta = tips(move,'retreat')-tips(move,'release')
            np.testing.assert_allclose(delta,[[0.,0.,.110]]*2,atol=1e-7)
        for size in ((.02,.09,.176),(.044,.07,.176),(.044,.09,.12)):
            self.assertFalse(plan_pair((replace(obj,size=size),0.),xyz,0))
        self.assertFalse(plan_pair(obs,xyz[:23],0))
        xyz[0,2] = np.nan
        self.assertFalse(plan_pair(obs,xyz,0))

    def test_opposed_rejects_missing_evidence_and_blocked_paths(self):
        obj = Item(BLOCKS,'box',(.134,.136,.163),0.,0.,(.4,.27),(.42,.06),.25,(0.,0.),0.)
        xyz = np.tile([.4,.27,.16],(32,1))
        self.assertFalse(plan_pair((obj,0.),xyz[:23],0))
        self.assertFalse(plan_pair((replace(obj,size=(.10,.136,.163)),0.),xyz,0))
        with patch('train.gazebo.opposed.clear',return_value=False) as screen:
            self.assertFalse(plan_pair((obj,0.),xyz,0))
            self.assertTrue(screen.called)
            self.assertEqual(len(screen.call_args.args),2)

    def test_blocked_requests_still_cost_time(self):
        rows = [dict(mode=m,strategy=k,outcome=o,lift=int(o=='success'))
                for m in ['grip','open']
                for k,o in [('blocked','no_fit'),('single','success')]]
        r = summarize(rows)
        self.assertEqual((r['requests'],r['misses'],r['executed_controls']),(2,1,1))
        self.assertEqual((r['open_lifts'],r['open_successes']),(1,1))
        self.assertEqual(r['open_collisions'],0)
        rows[-1].update(outcome='collision',lift=0)
        self.assertEqual(summarize(rows)['open_collisions'],1)
        self.assertEqual(summarize(rows)['outcomes'],r['outcomes'])
        self.assertAlmostEqual(r['correct_per_sim_min'],60/(2*CYCLE))


@unittest.skipUnless((CACHE/'assets.json').exists(),'run train.gazebo.assets first')
class PinnedModels(unittest.TestCase):
    def test_opposed_transfer_and_controls(self):
        with TemporaryDirectory() as tmp:
            lib = compile_trace(tmp)
            for name in (BOARD,BLOCKS,SKILLET):
                meta = load(name)[0]
                before,_ = trials(meta,lib,984211,1,CACHE,overhead=True)
                after,control = trials(meta,lib,984211,1,CACHE)
                self.assertNotEqual(before['outcome'],'success')
                self.assertEqual(after['outcome'],'success')
                self.assertEqual(after['close_touching'],'L0 R1')
                self.assertEqual(control['lift'],0)
                self.assertNotEqual(control['outcome'],'success')
            with patch('train.gazebo.opposed.clear',return_value=False):
                rows = trials(meta,lib,984211,1,CACHE)
            self.assertEqual(rows[0]['outcome'],'no_side_plan')
            self.assertEqual(summarize(rows)['simulated_cycle_seconds'],CYCLE)
            self.assertEqual(summarize(rows)['executed_controls'],0)

    def test_sugar_stable_placement_and_clear_empty_retreat(self):
        from train.plates.depth import scan, cloud

        asset = load(SUGAR)
        seed,index = 947063,21
        items,j = scenario(asset[0],seed,index)
        m = model(asset,items,j)
        reset(m,items,j)
        item = items[j]
        xyz = cloud(scan(m,j,'1080p',half_zone=.405),'1080p',seed,index,stream=j)
        obs = perceive(item.name,item.goal,xyz)
        old,_ = plan_pair(obs,xyz,j,overhead=True)
        grip,control = plan_pair(obs,xyz,j)
        with TemporaryDirectory() as tmp:
            lib = compile_trace(tmp)
            before = execute(lib,m,j,item,old)
            after = execute(lib,m,j,item,grip)
            empty = execute(lib,m,j,item,control)
        self.assertEqual((before['lift'],before['outcome']),(1,'unstable_placement'))
        self.assertEqual((after['close_touching'],after['outcome']),('L0 R1','success'))
        self.assertEqual((empty['lift'],empty['outcome'],empty['collision']),(0,'no_lift',''))

    def test_skillet_avoids_folded_arm_before_first_attempt(self):
        from train.plates.depth import scan, cloud
        from train.v4.clearance import clear

        asset = load(SKILLET)
        seed,index = 987612,25
        items,j = scenario(asset[0],seed,index)
        m = model(asset,items,j)
        reset(m,items,j)
        item = items[j]
        xyz = cloud(scan(m,j,'1080p',half_zone=.405),'1080p',seed,index,stream=j)
        obs = perceive(item.name,item.goal,xyz)
        # The first reachable angle keeps the two arms apart but folds
        # the right wrist into the upper links of the same arm.
        with patch('train.gazebo.opposed.clear',return_value=True):
            first,control = plan_pair(obs,xyz,j)
        self.assertTrue(clear(first.path,control.path))
        self.assertFalse(clear(first.path,control.path,check_self=True))
        grip,opened = plan_pair(obs,xyz,j)
        self.assertTrue(clear(grip.path,opened.path,check_self=True))
        self.assertEqual(grip.owners,('','LR'))
        with TemporaryDirectory() as tmp:
            lib = compile_trace(tmp)
            self.assertEqual(execute(lib,m,j,item,grip)['outcome'],'success')
            self.assertFalse(execute(lib,m,j,item,opened)['lift'])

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

    def test_wide_hand_reaches_across_for_duplo(self):
        from train.plates.depth import scan, cloud
        asset = load('ycb_073-g_lego_duplo')
        seed,index = 984211,1
        items,j = scenario(asset[0],seed,index)
        m = model(asset,items,j)
        reset(m,items,j)
        item = items[j]
        xyz = cloud(scan(m,j,'1080p',half_zone=.405),'1080p',seed,index,stream=j)
        obs = perceive(item.name,item.goal,xyz)
        grip,control = plan_pair(obs,xyz,j)
        self.assertEqual(j,1)
        self.assertEqual(grip.owners,('','L'))
        self.assertEqual(grip.owners,control.owners)
        self.assertEqual(grip.strategy,'edge_pinch')
        with TemporaryDirectory() as tmp:
            lib = compile_trace(tmp)
            self.assertEqual(execute(lib,m,j,item,grip)['outcome'],'success')
            self.assertFalse(execute(lib,m,j,item,control)['lift'])

    def test_mug_recovers_short_lifts_and_preserves_stable_release(self):
        from train.plates.depth import scan, cloud
        asset = load(MUG)
        # The last scene released early with a narrow approach gap.
        cases = [(984211,3,'no_lift'),(984211,4,'no_lift'),(511327,35,'success')]
        with TemporaryDirectory() as tmp:
            lib = compile_trace(tmp)
            for seed,index,original in cases:
                items,j = scenario(asset[0],seed,index)
                m = model(asset,items,j)
                reset(m,items,j)
                item = items[j]
                xyz = cloud(scan(m,j,'1080p',half_zone=.405),'1080p',seed,index,stream=j)
                obs = perceive(item.name,item.goal,xyz)
                old,_ = plan_pair(obs,xyz,j,fixed_angle=True)
                grip,control = plan_pair(obs,xyz,j)
                before = execute(lib,m,j,item,old)
                after = execute(lib,m,j,item,grip)
                empty = execute(lib,m,j,item,control)
                self.assertEqual(before['outcome'],original)
                self.assertEqual(after['outcome'],'success')
                self.assertEqual(after['close_touching'],f'{SIDES[j]}0 {SIDES[j]}1')
                self.assertEqual((empty['outcome'],empty['collision']),('no_lift',''))
                self.assertEqual(empty['close_touching'],'none')
                self.assertLess(empty['rise'],.01)

    def test_scissors_close_on_both_pads_before_lift(self):
        meta = load('ycb_037_scissors')[0]
        with TemporaryDirectory() as tmp:
            lib = compile_trace(tmp)
            before,_ = trials(meta,lib,984211,1,CACHE,fixed_angle=True)
            after,opened = trials(meta,lib,984211,1,CACHE)
        self.assertEqual((before['outcome'],before['close_touching']),('no_lift','none'))
        self.assertGreater(before['L_command_mm'],55.)
        self.assertAlmostEqual(before['L_command_mm'],before['L_gap_mm'],delta=.2)
        self.assertEqual((after['outcome'],after['close_touching']),('success','L0 L1'))
        self.assertLess(after['L_command_mm'],after['L_gap_mm'])
        self.assertLess(after['L_gap_mm'],20.)
        self.assertEqual(opened['close_touching'],'none')
        self.assertFalse(opened['lift'])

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
        self.assertEqual(after['close_touching'],'L0 R1')
        self.assertAlmostEqual(max(after[s+'_command_mm']-before[s+'_command_mm'] for s in SIDES),
                               2*after['max_adjustment_mm'],delta=.002)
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
