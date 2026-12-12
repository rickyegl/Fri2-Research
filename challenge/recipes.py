"""Validation and execution of measured multi-stage recipes on a robot-specific transport."""
from math import isfinite
from .plan import TRANSFERS,check,positive

def validate(steps,arms,tasks):
    """No arbitrary commands. Each motion refers to an approved local skill."""
    held={}
    committed=set()
    verified=set()
    transfers=set(tasks)&set(TRANSFERS)
    check(len(steps)>0,'empty recipe')
    for step in steps:
        op=step['op']
        if op=='motion':
            check(step['skill'] and step['approved'] is True,'unapproved skill')
            check(set(step['loaded'])==set(held),'load state mismatch')
        elif op=='navigate':
            check(step['station'] and set(step['loaded'])==set(held),'navigation load mismatch')
        elif op=='close':
            hand,t=step['hand'],step['task']
            check(hand in arms and hand not in held and t in transfers,'invalid close')
            check(t not in committed or t in held.values(),'repeat grasp')
            check(positive(step['expected_gap']) and step['expected_gap']<=arms[hand]['limits']['gap'],
                  'invalid expected gap')
            committed.add(t)
            held[hand]=t
        elif op=='open':
            h=step['hand']
            check(positive(step['gap']) and step['gap']<=arms[h]['limits']['gap'],'invalid opening')
            held.pop(h,None)
        elif op=='verify':
            t=step['task']
            check(t in tasks and t not in verified and t not in held.values(),'invalid verification')
            check(t not in transfers or t in committed,'never picked')
            verified.add(t)
        elif op=='check':
            check(bool(step['sensor']),'missing guard')
        else:raise ValueError('unknown recipe step')
    check(not held and verified==set(tasks),'unreleased or unverified item')

class Recipes:
    """The transport supplies timestamped sensor checks and a common monotonic clock."""
    def __init__(self,cfg,transport):
        self.cfg,self.io=cfg,transport
    def preflight(self,routes):
        check(self.cfg['commissioned'] is True,'uncommissioned')
        at=self.cfg['entry']
        self.io.validate_station(at)
        for route in routes:
            self.io.validate_station(route['start'])
            self.io.validate_station(route['end'])
            steps=self.cfg['recipes'][route['name']]
            validate(steps,self.cfg['arms'],route['tasks'])
            at=route['start']
            for s in steps:
                if s['op']=='motion':self.io.validate_motion(s['skill'])
                if s['op']=='navigate':
                    at=s['station']
                    self.io.validate_station(at)
            check(at==route['end'],'wrong final station')
    def enter(self,station,budget):
        check(station==self.cfg['entry'],'wrong entry station')
        self.io.goto(station,budget)
    def navigate(self,a,b,budget):self.io.goto(b,budget)
    def perform(self,route,budget):
        end=self.io.clock()+budget
        evidence={}
        self.current_result=evidence
        held={}
        def remaining():
            left=end-self.io.clock()
            check(isfinite(left) and left>0,'out of time')
            return left
        def guard():
            for h,w in held.items():self.io.guard(h,w,remaining())
        for s in self.cfg['recipes'][route['name']]:
            op=s['op']
            guard()
            if op=='motion':self.io.motion(s['skill'],remaining())
            elif op=='navigate':self.io.goto(s['station'],remaining())
            elif op=='close':
                evidence[s['task']]=dict(ok=False,attempts=1,destination_verified=False)
                self.io.gripper(s['hand'],0.,remaining())
                held[s['hand']]=s['expected_gap']
            elif op=='open':
                self.io.gripper(s['hand'],s['gap'],remaining())
                held.pop(s['hand'],None)
            elif op=='check':self.io.confirm(s['sensor'],remaining())
            elif op=='verify':
                t=s['task']
                self.io.confirm(t,remaining())
                evidence[t]=dict(ok=True,attempts=1,destination_verified=t in TRANSFERS)
            else:raise ValueError('bad operation')
            guard()
        return evidence
    def stop(self):self.io.halt()
