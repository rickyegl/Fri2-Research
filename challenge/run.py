"""Run a complete timed itinerary. Stop on the first missing piece of evidence."""
import argparse
import json
import math
import time
from pathlib import Path
from .plan import prepare,mask,audit,TRANSFERS,ROOT,CHALLENGE_SECONDS,check

def run(data,driver,*,demo=False,limit=2,clock=time.monotonic):
    check(demo or data.get('measured') is True,'unmeasured station times')
    check(not demo or isinstance(driver,Scripted),'demo times cannot drive a robot')
    solution=prepare(data,limit,demo)
    check(solution is not None,'no complete itinerary')
    total,order=solution.seconds,solution.order
    adaptive=solution.frontier is not None
    routes={r['name']:r for r in data['routes']}
    log=dict(attempts=[],incident_free=False,referee_points=None,estimated_s=total,
             synthetic=demo,history=[])
    if not demo:
        check(total<=CHALLENGE_SECONDS,'predicted timeout')
        driver.preflight([routes[n] for n in solution.preflight])
    start=clock()
    def remaining():
        t=CHALLENGE_SECONDS-(clock()-start)
        check(math.isfinite(t) and t>0,'deadline exceeded')
        return t
    def record(route,evidence):
        for task in route['tasks']:
            if task in evidence:
                entry = dict(evidence[task],task=task)
                count = entry.get('attempts')
                if type(count) is not int or count<1:
                    entry.pop('attempts',None)
                    entry['ok'] = False
                log['attempts'].append(entry)

    try:
        driver.enter(data['entry_end'],remaining())
        at=data['entry_end']
        done=0
        if adaptive:
            log['replans']=[]
        while order:
            if adaptive:
                elapsed=clock()-start
                check(math.isfinite(elapsed) and 0<=elapsed<CHALLENGE_SECONDS,'deadline exceeded')
                budget=data.get('planning_budget_s',CHALLENGE_SECONDS)
                seconds,path=solution.continuation(done,at,budget-elapsed)
                if path!=order:
                    log['replans'].append(dict(elapsed_s=elapsed,station=at,
                        previous=[step[0] for step in order],selected=[step[0] for step in path],
                        projected_finish_s=elapsed+seconds))
                order=path
            name,move,duration=order[0]
            order=order[1:]
            route=routes[name]
            if adaptive:
                check(move+duration<=remaining(),'route would exceed deadline: '+name)
            if at!=route['start']:
                driver.navigate(at,route['start'],remaining())
            action_budget=remaining()
            if adaptive:
                check(duration<=action_budget,'action would exceed deadline: '+name)
            try:
                evidence=driver.perform(route,action_budget)
            except Exception:
                # Preserve any already verified item in an interrupted paired trip.
                record(route,getattr(driver,'current_result',{}))
                raise
            record(route,evidence)
            check(set(evidence)==set(route['tasks']),'incomplete route result')
            clean = all(
                e.get('ok') is True and type(e.get('attempts')) is int and e['attempts']==1
                and (task not in TRANSFERS or e.get('destination_verified') is True)
                for task,e in evidence.items()
            )
            log['history'].append(dict(name=name,elapsed_s=clock()-start))
            check(clean,'miss on '+name)
            done |= mask(route['tasks'])
            at=route['end']
        check(clock()-start<=CHALLENGE_SECONDS,'deadline exceeded')
        log['incident_free']=True
    except Exception as exc:
        log['error']=str(exc)
        driver.stop()
    log['elapsed_s']=max(clock()-start,1e-9)
    return log

class Scripted:
    """Logical clock for checking dispatch order, timeouts and auditing only."""
    def __init__(self,data,miss=None):
        self.data,self.miss=data,miss
        self.t=0.
        self.stopped=False
    def enter(self,station,budget):self.t+=self.data['entry_seconds']
    def navigate(self,a,b,budget):self.t+=self.data['travel'][a][b]
    def perform(self,route,budget):
        self.t+=route['seconds']
        return {k:dict(ok=k!=self.miss,attempts=1,destination_verified=k!=self.miss)
                for k in route['tasks']}
    def stop(self):self.stopped=True

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--miss',choices=TRANSFERS)
    p.add_argument('--log',type=Path)
    args=p.parse_args()
    d=json.loads((ROOT/'example.json').read_text())
    io=Scripted(d,args.miss)
    log=run(d,io,demo=True,clock=lambda:io.t)
    if args.log:args.log.write_text(json.dumps(log,indent=2))
    print(json.dumps(dict(synthetic=True,elapsed_s=log['elapsed_s'],
                          error=log.get('error'),**audit(log)),indent=2))
