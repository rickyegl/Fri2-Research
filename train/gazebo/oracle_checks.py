"""Decision and audit contracts for the native coverage experiment."""
import tempfile
from pathlib import Path
import unittest

import numpy as np

from sim.scene import Item
from .ggx import choose, feasible
from .ggx_proposals import N, TIP_Z, fingerprint
from .oracle import coverage, proposals, suite_jobs, summarize, tool_jobs, other_trial
from .oracle_width import summary as width_summary
from .assets import CACHE
from warpbench.native import compile_trace


def trace(stage='shortlist',rank=1,fast=1):
    return dict(stage=stage,rank=rank,fast=fast,outcome='success',lift=1,
                collision='',control='no_lift')


class OracleChecks(unittest.TestCase):
    def test_timing_and_forecast_screen(self):
        rows = [trace()]
        accepted = dict(rank=1,fast=1,wins=2,collision=False)
        for changes in [dict(wins=1),dict(collision=True),dict(fast=0),dict(rank=2)]:
            r = coverage('lost_grip',rows,[dict(accepted,**changes)])
            self.assertFalse(r['reranked'])
            self.assertTrue(r['shortlist'])
        self.assertTrue(coverage('lost_grip',rows,[accepted])['reranked'])

    def test_pool_is_not_shortlist(self):
        r = coverage('rejected',[trace('unpruned')],[])
        self.assertEqual((r['placed'],r['reranked'],r['shortlist'],r['pool']),(0,0,0,1))

    def test_count_request_once(self):
        r = coverage('no_lift',[trace('alternate'),trace('network',9)],[])
        self.assertEqual(r['expanded'],1)
        self.assertEqual(r['network'],r['alternate'])
        self.assertEqual(r['neural_rank'],9)
        self.assertEqual(r['pool'],0)
        self.assertEqual(coverage('rejected',[],[])['expanded'],0)

    def test_invalid_placement_evidence(self):
        for changes in [dict(lift=0),dict(control='success'),dict(collision='pad'),dict(control='')]:
            with self.assertRaises(ValueError):
                coverage('no_lift',[dict(trace(),**changes)],[])
        with self.assertRaises(ValueError):
            coverage('success',[],[])

    def test_threshold_and_duplicates(self):
        r = coverage('success',[trace()],[])
        for size,needed in ((128,122),(1264,1201)):
            rows = [dict(r,name='object',scene=i) for i in range(size)]
            self.assertEqual(summarize(rows,size,size)['needed_95'],needed)
            rows[0] = rows[-1]
            with self.assertRaises(ValueError):
                summarize(rows,size,size)

    def test_reference_joins(self):
        tools = tool_jobs()
        self.assertEqual((len(tools),len(suite_jobs())),(160,1232))
        for seed,size,placed in [(985073,128,114),(984211,1264,963)]:
            requests = [j for j in tools+suite_jobs() if j[0]==seed]
            self.assertEqual(len({j[:3] for j in requests}),size)
            self.assertEqual(sum(j[3]['outcome']=='success' for j in requests),placed)

    def test_feasible_is_ranked_and_keeps_first_choice(self):
        item = Item('test','box',(.05,.10,.06),.1,.8,(.4,.28),(.4,.06),0.,(0.,0.),0.)
        x,y = np.meshgrid(np.linspace(-.025,.025,60),np.linspace(-.05,.05,80))
        xyz = np.column_stack((.4+x.ravel(),.28+y.ravel(),np.full(x.size,.06)))
        poses = np.tile(np.eye(4),(N,1,1))
        for k in (1,4):
            poses[k] = np.diag([1.,-1.,-1.,1.])
            poses[k,:3,3] = [.404,.28+.002*k,TIP_Z+.012]
        scores = -np.arange(N)
        args = item,xyz,0,'L',poses,scores
        pairs = list(feasible(*args))
        self.assertEqual([meta['rank'] for _,meta in pairs],[2,5])
        np.testing.assert_array_equal(choose(*args)[0][0].path,pairs[0][0][0].path)
        with tempfile.TemporaryDirectory() as tmp:
            np.savez(Path(tmp)/'test-0.npz',key=fingerprint(xyz,'L'),poses=poses,scores=scores)
            proposals(Path(tmp),'test',0,xyz,'L')
            with self.assertRaises(ValueError):
                proposals(Path(tmp),'test',0,xyz,'R')

    def test_wide_ranks_count_a_pose_once(self):
        jobs = [(985073,'scissors',i) for i in range(14)]
        winner = dict(trace('wide',7),forecast_wins=3,name='scissors',scene=2)
        result = width_summary(jobs,[winner,dict(winner,rank=5)])
        self.assertEqual(result['combined'],115)
        self.assertEqual(result['recovered_by_rank'][4],0)
        self.assertEqual(result['recovered_by_rank'][5],1)
        with self.assertRaises(ValueError):
            width_summary(jobs,[dict(winner,forecast_wins=1)])

    @unittest.skipUnless((CACHE/'assets.json').exists(),'run train.gazebo.assets first')
    def test_reference_model_reset(self):
        job, = [j for j in suite_jobs() if j[1:3]==('ycb_055_baseball',11)]
        with tempfile.TemporaryDirectory() as tmp:
            trial = other_trial(job,lib=compile_trace(tmp))
        self.assertEqual(trial['traces'][0]['outcome'],'outside_target')
