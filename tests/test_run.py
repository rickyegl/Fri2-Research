import json,unittest
from challenge.run import Scripted,run
from challenge.plan import ROOT,audit
from challenge.metrics import summary

class Itinerary(unittest.TestCase):
    def setUp(self):
        self.d=json.loads((ROOT/'example.json').read_text())
    def trial(self,miss=None):
        io=Scripted(self.d,miss)
        log=run(self.d,io,demo=True,clock=lambda:io.t)
        self.assertEqual(io.stopped,not log['incident_free'])
        return log
    def test_timeout(self):
        log=self.trial()
        self.assertFalse(audit(log)['clean_complete'])
        self.assertEqual(log['elapsed_s'],421)
    def test_pair_failure(self):
        self.d['entry_seconds']=15
        fail=self.trial('cup')
        self.assertIn('utensil',[a['task'] for a in fail['attempts']])
        self.assertFalse(audit(fail)['clean_complete'])
        clean=self.trial()
        self.assertTrue(audit(clean)['clean_complete'])
        report=summary([fail,clean])
        self.assertEqual(report['clean_runs'],1)
        self.assertLess(report['clean_per_minute'],audit(clean)['clean_rate'])
        with self.assertRaises(ValueError):summary([clean,dict(fail,synthetic=False)])
    def test_reject_demo_on_robot(self):
        with self.assertRaises(ValueError):run(self.d,object(),demo=True)


class AdaptiveItinerary(unittest.TestCase):
    """Synthetic route timings and probabilities, with no robot transport."""

    def setUp(self):
        self.data=json.loads((ROOT/'example.json').read_text())
        self.data.update(selection='reliable',adaptive=True,entry_seconds=15)
        for route in self.data['routes']:
            route['first_attempt_success']=.995
        self.plate=next(r for r in self.data['routes'] if r['name']=='plate')
        self.plate['first_attempt_success']=.94
        self.guarded=dict(self.plate,name='guarded plate',seconds=34,first_attempt_success=.99)
        self.data['routes'].append(self.guarded)

    def replay(self,delay=0,entry_delta=0,miss=None,delay_after=None):
        class Timed(Scripted):
            count=0

            def enter(self,station,budget):
                super().enter(station,budget)
                self.t+=entry_delta

            def perform(self,route,budget):
                self.count+=1
                if self.count==delay_after or (delay_after is None and route['name']=='pull_rack'):
                    self.t+=delay
                return super().perform(route,budget)

        io=Timed(self.data,miss)
        log=run(self.data,io,demo=True,clock=lambda:io.t)
        self.assertEqual(io.stopped,not log['incident_free'])
        return log

    def test_fixed_and_adaptive_delay_sweep(self):
        for adaptive in (False,True):
            self.data['adaptive']=adaptive
            for delay in range(10):
                with self.subTest(adaptive=adaptive,delay=delay):
                    log=self.replay(delay)
                    report=audit(log)
                    switch=adaptive and delay>3
                    self.assertEqual(log['estimated_s'],417)
                    self.assertEqual(log['elapsed_s'],(411 if switch else 417)+delay)
                    self.assertEqual(report['clean_complete'],adaptive or delay<=3)
                    self.assertEqual(report['first_attempt_transfers'],12)
                    self.assertEqual(len(log.get('replans',[])),int(switch))
                    if switch:
                        change=log['replans'][0]
                        self.assertEqual(change['station'],'D')
                        self.assertIn('guarded plate',change['previous'])
                        self.assertIn('plate',change['selected'])
                        self.assertEqual(change['projected_finish_s'],log['elapsed_s'])

    def test_delay_at_each_route_boundary(self):
        # Inject the same overrun into each action in turn. Delays after
        # the plate cannot be recovered by changing the plate recipe.
        count=len(self.replay()['history'])
        def sweep(adaptive):
            self.data['adaptive']=adaptive
            return [self.replay(delay,delay_after=i)
                    for i in range(1,count+1) for delay in range(10)]

        fixed=sweep(False)
        adjusted=sweep(True)
        for before,after in zip(fixed,adjusted):
            a,b=audit(before),audit(after)
            self.assertFalse(a['clean_complete'] and not b['clean_complete'])
            self.assertEqual(b['first_attempt_transfers'],a['first_attempt_transfers'])
            self.assertTrue(set(b['missing'])<={'pour_milk'})
        baseline,current=summary(fixed),summary(adjusted)
        self.assertGreater(current['clean_runs'],baseline['clean_runs'])
        self.assertGreater(current['clean_per_minute'],baseline['clean_per_minute'])

    def test_early_entry_unlocks_more_reliable_route(self):
        self.data.update(entry_seconds=20,planning_budget_s=416)
        log=self.replay(entry_delta=-6)
        self.assertEqual(log['estimated_s'],416)
        self.assertEqual(log['elapsed_s'],416)
        self.assertIn('guarded plate',log['replans'][0]['selected'])
        self.assertTrue(audit(log)['clean_complete'])

    def test_late_preserves_verified_tasks_and_stops_before_overrun(self):
        log=self.replay(delay=10)
        self.assertEqual(audit(log)['first_attempt_transfers'],12)
        self.assertFalse(audit(log)['clean_complete'])
        self.assertEqual(audit(log)['missing'],['pour_milk'])
        self.assertEqual(log['elapsed_s'],402)
        self.assertIn('route would exceed deadline',log['error'])

    def test_reserve_and_miss(self):
        self.data['planning_budget_s']=417
        log=self.replay(delay=8)
        self.assertEqual(log['elapsed_s'],419)
        self.assertTrue(audit(log)['clean_complete'])
        failed=self.replay(delay=4,miss='cup')
        self.assertIn('miss on',failed['error'])
        self.assertEqual(sum(a['task']=='cup' for a in failed['attempts']),1)
        self.assertFalse(audit(failed)['clean_complete'])

    def test_recheck_after_delayed_navigation(self):
        class Delayed(Scripted):
            def navigate(self,a,b,budget):
                self.t=419.
        io=Delayed(self.data)
        log=run(self.data,io,demo=True,clock=lambda:io.t)
        self.assertTrue(io.stopped)
        self.assertIn('action would exceed deadline',log['error'])
        self.assertEqual(log['elapsed_s'],419)
        self.assertNotIn('floor_trash',[a['task'] for a in log['attempts']])

    def test_preflight_checks_eligible_alternatives_before_entry(self):
        from unittest.mock import Mock
        self.data['measured']=True
        for route in self.data['routes']:
            route['validated']=True
        self.data['routes'].extend([
            dict(self.plate,name='unvalidated',validated=False),
            dict(self.plate,name='too wide',jaw_mm=[999])])
        driver=Mock()
        driver.preflight.side_effect=ValueError('missing alternative skill')
        with self.assertRaisesRegex(ValueError,'missing alternative skill'):
            run(self.data,driver)
        driver.enter.assert_not_called()
        names={r['name'] for r in driver.preflight.call_args.args[0]}
        self.assertTrue({'plate','guarded plate'}<=names)
        self.assertFalse({'unvalidated','too wide'}&names)

    def test_adaptive_requires_explicit_reliability_mode(self):
        for flag,selection in [(True,'fastest'),('false','reliable'),(1,'reliable')]:
            self.data.update(adaptive=flag,selection=selection)
            with self.assertRaisesRegex(ValueError,'adaptive'):
                self.replay()
