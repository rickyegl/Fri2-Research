import unittest
from homebot.replay import fixture, Replay
from homebot.control import transfer

class Execution(unittest.TestCase):
    def trial(self,fault):
        job,hands,data=fixture()
        io=Replay(job,data,fault)
        result=transfer(job,hands,io,clock=io.clock)
        self.assertEqual(io.stopped,not result['ok'])
        return result,io
    def test_clean(self):
        r,io=self.trial('none')
        self.assertTrue(r['destination_verified'])
        self.assertEqual(len(io.moves),7)
        self.assertEqual(len(io.jaws),3)
    def test_abstain(self):
        for fault in ('moved','blocked','stale'):
            r,io=self.trial(fault)
            self.assertFalse(r['ok'])
            self.assertFalse(r['closed'])
    def test_slip(self):
        r,io=self.trial('slip')
        self.assertTrue(r['closed'])
        self.assertEqual(io.moves[-1],'probe')
        self.assertEqual(len(io.jaws),2)
    def test_false_contact(self):
        job,hands,data=fixture()
        io=Replay(job,data)
        read=io.contact
        io.contact=lambda h:dict(read(h),gap=.001)
        report=transfer(job,hands,io,clock=io.clock)
        self.assertFalse(report['ok'])
        self.assertNotIn('probe',io.moves)
    def test_wrong(self):
        r,io=self.trial('wrong')
        self.assertFalse(r['destination_verified'])
