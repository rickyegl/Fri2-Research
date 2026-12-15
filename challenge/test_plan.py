from challenge.plan import ROOT, solve, audit, TASKS, TRANSFERS
from challenge.metrics import summary
from challenge.run import Scripted, run
import unittest,json

class Test(unittest.TestCase):
    def setUp(self):
        self.d=json.loads((ROOT/'example.json').read_text())
        self.l=json.loads((ROOT/'run_template.json').read_text())
        self.l.update(elapsed_s=410,incident_free=True,referee_points=3515)
        for e in self.l['attempts']:e.update(ok=True,destination_verified=True)

    def test_example(self):
        self.assertIsNone(solve(self.d))
        for cap,target in [(1,487),(2,421)]:
            t,path=solve(self.d,cap,True)
            self.assertEqual(t,target)
            routes={a['name']:a for a in self.d['routes']}
            seq=[task for name,_,_ in path for task in routes[name]['tasks']]
            self.assertCountEqual(seq,TASKS)
            self.assertLess(seq.index('open_door'),seq.index('plate'))
            self.assertLess(seq.index('tablet'),seq.index('close_door'))
            self.assertLess(seq.index('open_milk'),seq.index('pour_milk'))

    def test_reliable_route_constrained_by_course_budget(self):
        self.d.update(selection='reliable', planning_budget_s=420, entry_seconds=15)
        for route in self.d['routes']:
            route['first_attempt_success'] = .98
        plate = next(route for route in self.d['routes'] if route['name']=='plate')
        plate['first_attempt_success'] = .70
        steadier = dict(plate,name='guarded plate',seconds=34,first_attempt_success=.96)
        too_slow = dict(plate,name='slow plate',seconds=38,first_attempt_success=1)
        self.d['routes'].extend([steadier,too_slow])

        seconds,path = solve(self.d,demo=True)
        self.assertEqual(seconds,417)
        self.assertIn('guarded plate',[step[0] for step in path])
        # The higher-reliability route fits when the budget is exactly met.
        self.d['planning_budget_s'] = 417
        self.assertEqual(solve(self.d,demo=True),(seconds,path))
        io = Scripted(self.d)
        result = run(self.d,io,demo=True,clock=lambda:io.t)
        self.assertTrue(audit(result)['clean_complete'])
        self.assertEqual(result['elapsed_s'],417)

        self.d['planning_budget_s'] = 416
        seconds,path = solve(self.d,demo=True)
        self.assertEqual(seconds,411)
        self.assertIn('plate',[step[0] for step in path])
        steadier['first_attempt_success'] = plate['first_attempt_success']
        self.d['planning_budget_s'] = 420
        self.assertEqual(solve(self.d,demo=True),(seconds,path))
        self.d['planning_budget_s'] = 410
        self.assertIsNone(solve(self.d,demo=True))

    def test_reliable_requires_estimates_only_for_eligible_routes(self):
        self.d['selection'] = 'reliable'
        for route in self.d['routes']:
            route['validated'] = False
        plate = self.d['routes'][0]
        plate['validated'] = True
        for chance in (None,0,True,1.1,float('nan')):
            with self.subTest(chance=chance), self.assertRaises(ValueError):
                plate['first_attempt_success'] = chance
                solve(self.d)
        plate['first_attempt_success'] = 1
        self.assertIsNone(solve(self.d))
        self.d['planning_budget_s'] = 421
        with self.assertRaises(ValueError):
            solve(self.d)

    def test_gaps(self):
        self.d['usable_jaw_mm']=[10,10]
        self.assertIsNone(solve(self.d,demo=True))

    def test_disable_pair(self):
        for a in self.d['routes']: a['validated']=a['arms']==1
        self.assertEqual(solve(self.d)[0],487)

    def test_run(self):
        self.assertTrue(audit(self.l)['max_score_reported'])
        self.l['elapsed_s']=421
        self.assertFalse(audit(self.l)['clean_complete'])

    def test_miss_then_recovery(self):
        self.l['attempts'].insert(0,dict(task='cup',ok=False))
        result = audit(self.l)
        self.assertEqual(result['correct_transfers'],12)
        self.assertEqual(result['first_attempt_transfers'],11)
        self.assertEqual(result['failed_or_duplicate_attempts'],[[1,'cup']])
        self.assertEqual(result['clean_rate'],0)

    def test_audit_combined_retry_record(self):
        self.l['attempts'][0]['attempts'] = 2
        result = audit(self.l)
        self.assertEqual(result['correct_transfers'],12)
        self.assertEqual(result['first_attempt_transfers'],11)
        self.assertFalse(result['max_score_reported'])
        self.l['attempts'][0]['attempts'] = True
        with self.assertRaises(ValueError):
            audit(self.l)

    def test_metrics_pools_elapsed_time_and_counts_missing_scores(self):
        self.l['synthetic'] = True
        incomplete = dict(synthetic=True,elapsed_s=70,attempts=[],incident_free=False)
        result = summary([self.l,incomplete])
        self.assertAlmostEqual(result['first_attempt_per_minute'],1.5)
        self.assertEqual(result['runs_with_referee_points'],1)
        self.assertEqual(result['mean_referee_points'],3515)
        self.assertIsNone(summary([incomplete])['mean_referee_points'])

    def test_paired_result_preserves_verified_item_when_other_item_is_missing(self):
        class PartialPair(Scripted):
            def perform(self,route,budget):
                result = super().perform(route,budget)
                if len(route['tasks'])==2:
                    self.first,self.missing = route['tasks']
                    del result[self.missing]
                return result

        io = PartialPair(self.d)
        log = run(self.d,io,demo=True,clock=lambda:io.t)
        result = audit(log)
        self.assertTrue(io.stopped)
        self.assertEqual(log['error'],'incomplete route result')
        self.assertNotIn(io.first,result['missing'])
        self.assertIn(io.missing,result['missing'])
        self.assertEqual(log['attempts'][-1]['task'],io.first)
        self.assertEqual(result['first_attempt_transfers'],result['correct_transfers'])

    def test_runner_preserves_verified_recovery_while_stopping(self):
        class RetriedTransfer(Scripted):
            def perform(self,route,budget):
                result = super().perform(route,budget)
                for task in route['tasks']:
                    if task in TRANSFERS:
                        self.recovered = task
                        result[task]['attempts'] = 2
                        break
                return result

        io = RetriedTransfer(self.d)
        log = run(self.d,io,demo=True,clock=lambda:io.t)
        result = audit(log)
        self.assertTrue(io.stopped)
        self.assertNotIn(io.recovered,result['missing'])
        self.assertEqual(result['first_attempt_transfers'],result['correct_transfers']-1)
        self.assertFalse(result['clean_complete'])

    def test_runner_requires_attempt_count_for_first_attempt_credit(self):
        class MissingCount(Scripted):
            def perform(self,route,budget):
                result = super().perform(route,budget)
                for task in route['tasks']:
                    if task in TRANSFERS:
                        self.incomplete = task
                        del result[task]['attempts']
                        break
                return result

        io = MissingCount(self.d)
        log = run(self.d,io,demo=True,clock=lambda:io.t)
        result = audit(log)
        self.assertTrue(io.stopped)
        self.assertIn(io.incomplete,result['missing'])

    def test_unverified(self):
        self.l['attempts'][0]['destination_verified']=False
        self.assertEqual(audit(self.l)['correct_transfers'],11)
        self.assertFalse(audit(self.l)['clean_complete'])

    def test_skip(self):
        self.l['attempts'].pop()
        self.assertFalse(audit(self.l)['clean_complete'])

    def test_repeat(self):
        self.l['attempts'].append(self.l['attempts'][0])
        self.assertFalse(audit(self.l)['clean_complete'])

if __name__=='__main__':unittest.main()
