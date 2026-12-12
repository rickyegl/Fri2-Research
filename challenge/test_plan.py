from challenge.plan import ROOT, solve, audit, TASKS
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
        self.assertEqual(audit(self.l)['correct_transfers'],12)
        self.assertEqual(audit(self.l)['clean_rate'],0)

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
