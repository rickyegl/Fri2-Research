import unittest
from challenge.recipes import Recipes,validate

class Transport:
    def __init__(self):self.ops=[]
    def clock(self):return 0
    def goto(self,k,b):self.ops.append(k)
    def validate_station(self,k):pass
    def validate_motion(self,k):pass
    def motion(self,k,b):self.ops.append(k)
    def gripper(self,h,g,b):self.ops.append((h,g))
    def guard(self,h,w,b):self.ops.append('hold '+h)
    def confirm(self,t,b):self.ops.append(t)

class Recipe(unittest.TestCase):
    def setUp(self):
        self.arms={h:dict(limits=dict(gap=.09)) for h in 'LR'}
        self.tasks=['cup','utensil']
        self.steps=[dict(op='close',hand=h,expected_gap=.04,task=t) for h,t in zip('LR',self.tasks)]
        self.steps+=[dict(op='motion',skill='stow',approved=True,loaded='LR'),
                     dict(op='navigate',station='D',loaded='LR')]
        for h,t in zip('LR',self.tasks):
            self.steps.extend([dict(op='open',hand=h,gap=.08),dict(op='verify',task=t)])
    def test_trip(self):
        io=Transport()
        d=Recipes(dict(arms=self.arms,entry='T',commissioned=True,recipes={'pair':self.steps}),io)
        route=dict(name='pair',tasks=self.tasks,start='T',end='D')
        d.preflight([route])
        self.assertEqual(set(d.perform(route,100)),set(self.tasks))
        self.assertIn('hold R',io.ops)
    def test_partial_result(self):
        io=Transport()
        def confirm(k,b):
            if k=='utensil':raise RuntimeError('occluded')
        io.confirm=confirm
        d=Recipes(dict(recipes={'pair':self.steps}),io)
        with self.assertRaises(RuntimeError):
            d.perform(dict(name='pair'),100)
        self.assertTrue(d.current_result['cup']['ok'])
        self.assertFalse(d.current_result['utensil']['ok'])
    def test_invalid(self):
        for i in (0,1,4,5,6,7):
            with self.assertRaises(ValueError):validate(self.steps[:i]+self.steps[i+1:],self.arms,self.tasks)
        self.steps[2]['approved']=False
        with self.assertRaises(ValueError):validate(self.steps,self.arms,self.tasks)
