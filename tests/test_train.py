import unittest,tempfile
from pathlib import Path
from train.rank import load, train
from train.smoke import fixture
from train.segment import spec
class Train(unittest.TestCase):
    def test_cpu_roundtrip(self):
        with tempfile.TemporaryDirectory() as root:
            p=Path(root)/'data.csv'
            fixture(p)
            m=train(p,root,epochs=30)
            self.assertLess(m['test_brier'],m['constant_brier'])
            p.write_text(p.read_text().replace('20,val,','0,val,'))
            with self.assertRaises(ValueError):load(p)
    def test_seg(self):
        with tempfile.TemporaryDirectory() as root:
            p=Path(root)
            (p/'names.txt').write_text('cup\n')
            for s in ('train','val','test'):
                for f in ('images','labels'):(p/f/s).mkdir(parents=True)
                (p/'images'/s/'1.png').write_text(s)
                (p/'labels'/s/'1.txt').write_text('0 0 0 1 0 1 1')
            self.assertEqual(spec(p)['names'],['cup'])
            (p/'images/test/1.png').write_text('train')
            with self.assertRaises(ValueError):spec(p)
