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
