import unittest
from scripts.benchmark import benchmark, render

class Benchmarks(unittest.TestCase):
    def test_bounded_workloads(self):
        r=benchmark(3)
        self.assertTrue(r['synthetic'])
        self.assertEqual(r['courses']['2']['clean_rate'],0)
        self.assertFalse(r['courses']['2']['clean_complete'])
        self.assertEqual(r['courses']['2']['correct_transfers'],12)
        self.assertEqual(r['courses']['2']['first_attempt_transfers'],12)
        self.assertTrue(r['replay_cases']['none']['ok'])
        for k,c in r['replay_cases'].items():
            if k!='none':
                self.assertTrue(c['halted'])
                self.assertFalse(c['ok'])
        for t in r['cpu'].values():
            self.assertGreater(t['p50_ms'],0)
            self.assertGreaterEqual(t['p95_ms'],t['p50_ms'])
        md=render(dict(r,source='a'*40,timestamp='test'))
        self.assertIn('Synthetic fixtures only',md)
        self.assertIn('deadline exceeded',md)
        self.assertIn('JSON history',md)
        self.assertIn('First-attempt transfers/min',md)
