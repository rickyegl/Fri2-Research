"""Offline dual xArm 6 task scheduler and run auditor. Python 3.8+, standard library."""
from functools import lru_cache
from typing import Callable, NamedTuple, Optional
from pathlib import Path
from math import exp, isfinite, log
import argparse, json, sys

ROOT = Path(__file__).resolve().parent
TASKS = ("plate cup utensil trash grocery1 grocery2 tablet floor_trash bowl spoon milk cereal "
         "open_door pull_rack push_rack close_door open_milk pour_milk pour_cereal").split()
INDEX = {t:1<<i for i,t in enumerate(TASKS)}
ALL = (1<<len(TASKS))-1
TRANSFERS = TASKS[:12]
DISH = TASKS[:3]
CLEAR = TASKS[:6]
BREAKFAST = TASKS[8:12]
CHALLENGE_SECONDS = 420

def mask(tasks):
    return sum(INDEX[t] for t in set(tasks))

def positive(x):
    return type(x) in (int,float) and isfinite(x) and x>0

def check(cond, msg):
    if not cond: raise ValueError(msg)

def route_risk(route):
    chance = route.get('first_attempt_success')
    check(positive(chance) and chance<=1,
          "first_attempt_success must be in (0, 1] for "+route['name'])
    return -log(chance)


def reliable_frontier(options, budget):
    """Keep the fastest path at each non-dominated risk from a scheduler state."""
    @lru_cache(None)
    def visit(done, station):
        if done==ALL:
            return ((0,0,()),)
        candidates = []
        for bits,route,move,risk in options(done,station):
            step_seconds = move+route['seconds']
            if step_seconds>budget:
                continue
            step = (route['name'],move,route['seconds'])
            for seconds,rest_risk,path in visit(done|bits,route['end']):
                total = step_seconds+seconds
                if total<=budget:
                    candidates.append((total,risk+rest_risk,(step,)+path))
        candidates.sort(key=lambda item: item[:2])
        frontier = []
        best_risk = float('inf')
        for candidate in candidates:
            if candidate[1]<best_risk:
                frontier.append(candidate)
                best_risk = candidate[1]
        return tuple(frontier)

    return visit


def best_fit(frontier, seconds):
    # The frontier is ordered by increasing time and strictly decreasing risk.
    for duration,_,path in reversed(frontier):
        if duration<=seconds:
            return duration,path
    return None


def reliable_path(options, start, budget):
    """Return the best complete itinerary within a fixed budget."""
    return best_fit(reliable_frontier(options,budget)(0,start),budget)


class Course(NamedTuple):
    seconds: float
    order: tuple
    preflight: tuple
    frontier: Optional[Callable] = None

    def continuation(self,done,station,seconds_left):
        """Choose a cached suffix at a verified empty-handed boundary."""
        choices = self.frontier(done,station)
        check(choices,'no continuation from current station')
        choice = best_fit(choices,seconds_left)
        if choice is not None:
            return choice
        # Preserve as much of the course as possible when behind schedule.
        # The dispatcher separately enforces the deadline for each action.
        seconds,_,path = choices[0]
        return seconds,path


def prepare(d, arms=2, demo=False):
    """Compile the initial itinerary and optional alternatives before entry."""
    selection = d.get('selection','fastest')
    check(selection in ('fastest','reliable'),'unknown route selection')
    adaptive = d.get('adaptive',False)
    check(type(adaptive) is bool and (not adaptive or selection=='reliable'),
          'adaptive must be boolean and requires reliable selection when enabled')
    entry = d['entry_seconds']
    check(positive(entry),'entry_seconds')
    if selection=='reliable':
        budget = d.get('planning_budget_s',CHALLENGE_SECONDS)
        check(positive(budget) and budget<=CHALLENGE_SECONDS,'planning_budget_s')
    # Each edge is an entire independently checked motion sequence.
    # It starts and ends in a standard empty-handed pose at a named station.
    routes=[]
    names=set()
    for a in d['routes']:
        name=a['name']
        check(name not in names, "duplicate route name")
        names.add(name)
        tasks=a['tasks']
        check(len(tasks)==len(set(tasks)) and len(tasks) in (1,2),name)
        check(a['arms'] in (1,2) and a['arms']>=len(tasks),name)
        check(len(tasks)==1 or all(t in TRANSFERS for t in tasks),name)
        check(positive(a['seconds']),name)
        if a['arms']>arms or (not demo and a.get('validated') is not True): continue
        if any(t in TRANSFERS for t in tasks):
            gaps=a['jaw_mm']
            check(len(gaps)==a['arms'] and all(positive(g) for g in gaps),name)
            caps=d['usable_jaw_mm']
            check(len(caps)==2 and all(positive(c) for c in caps),'usable_jaw_mm')
            hands=a['hands']
            check(len(set(hands))==len(hands)==len(gaps) and set(hands)<=set('LR'),name)
            if any(g>caps['LR'.index(h)] for h,g in zip(hands,gaps)): continue
        need=set(a.get('requires',[]))
        for t in tasks:
            if t in DISH: need.add('pull_rack')
            if t=='tablet': need.add('open_door')
            if t=='pull_rack': need.add('open_door')
            if t=='push_rack': need.update(DISH+['pull_rack'])
            if t=='close_door': need.update(['push_rack','tablet'])
            if t in BREAKFAST: need.update(CLEAR)
            if t=='open_milk': need.add('milk')
            if t=='pour_milk': need.update(['open_milk','pour_cereal','bowl'])
            if t=='pour_cereal': need.update(['bowl','cereal'])
        risk = route_risk(a) if selection=='reliable' else 0
        routes.append((mask(tasks),mask(need),mask(a.get('blocked_after',[])),a,risk))

    def options(done, at):
        for bits,pre,forbid,route,risk in routes:
            if done & (bits|forbid) or done & pre != pre:
                continue
            move = 0 if at==route['start'] else d['travel'].get(at,{}).get(route['start'])
            if move is None:
                continue
            check(at==route['start'] or positive(move),'travel time')
            yield bits,route,move,risk

    def course(seconds,path,frontier=None):
        names = (tuple(route['name'] for _,_,_,route,_ in routes) if adaptive
                 else tuple(name for name,_,_ in path))
        return Course(seconds+entry,path,names,frontier)

    if selection=='reliable':
        # A quicker entry can free time for a slower route. Cache every
        # reachable suffix through the official deadline before starting.
        visit = None
        if adaptive:
            visit = reliable_frontier(options,CHALLENGE_SECONDS)
            result = best_fit(visit(0,d['entry_end']),budget-entry)
        else:
            result = reliable_path(options,d['entry_end'],budget-entry)
        if result is None:
            return None
        return course(*result,frontier=visit)

    @lru_cache(None)
    def visit(done,at):
        if done==ALL: return (0,())
        best=(float('inf'),())
        for bits,a,move,_ in options(done,at):
            rest,seq=visit(done|bits,a['end'])
            total=move+a['seconds']+rest
            if total<best[0]: best=(total,((a['name'],move,a['seconds']),)+seq)
        return best
    seconds,path=visit(0,d['entry_end'])
    if not isfinite(seconds): return None
    return course(seconds,path)


def solve(d, arms=2, demo=False):
    course = prepare(d,arms,demo)
    if course is not None:
        return course.seconds,course.order


def audit(log):
    check(positive(log['elapsed_s']), 'elapsed_s')
    done = set()
    seen = set()
    first_attempts = set()
    faults = []
    for i, evidence in enumerate(log['attempts'], 1):
        task = evidence['task']
        check(task in INDEX, task)
        count = evidence.get('attempts', 1)
        check(type(count) is int and count>=1, 'invalid attempt count')
        transfer = task in TRANSFERS
        verified = evidence.get('ok') is True and (
            not transfer or evidence.get('destination_verified') is True
        )
        duplicate = task in done
        if verified:
            if transfer and task not in seen and count==1:
                first_attempts.add(task)
            done.add(task)
        if not verified or count!=1 or duplicate:
            faults.append([i,task])
        seen.add(task)
    missing = sorted(set(TASKS)-done)
    n = len(done.intersection(TRANSFERS))
    minutes = log['elapsed_s']/60
    points = log.get('referee_points')
    check(points is None or type(points) is int, 'invalid referee points')
    clean = not faults and not missing and log['elapsed_s']<=CHALLENGE_SECONDS and log.get('incident_free') is True
    return dict(correct_transfers=n, completed_per_minute=round(n/minutes,3),
                first_attempt_transfers=len(first_attempts),
                first_attempt_per_minute=round(len(first_attempts)/minutes,3),
                failed_or_duplicate_attempts=faults, missing=missing, clean_complete=clean,
                clean_rate=round(n/minutes,3) if clean else 0,
                referee_points=points, max_score_reported=clean and points==3515)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=['demo','plan','audit'])
    p.add_argument('file',nargs='?',type=Path)
    args=p.parse_args()
    demo=args.mode=='demo'
    check(demo == (args.file is None),'Use demo alone, plan FILE or audit FILE')
    d=json.loads((ROOT/'example.json' if demo else args.file).read_text())
    if args.mode=='audit':
        print(json.dumps(audit(d),indent=2)); return
    if demo: print('SYNTHETIC EXAMPLE | hypothetical times and jaw gaps, no hardware measurements')
    else: check(d.get('measured') is True,'Supply measured timings and set measured=true')
    if d.get('selection')=='reliable':
        eligible = {route['name']:route for route in d['routes']}
    for arms in (1,2):
        result=solve(d,arms,demo)
        if result is None:
            print(arms,'arm(s) active per action | No complete route under these constraints.'); continue
        total,path=result
        print('%d arm(s) active per action | %.1fs | %.2f transfers/min | %+.1fs spare'%
              (arms,total,720/total,CHALLENGE_SECONDS-total))
        if d.get('selection')=='reliable':
            chance = exp(-sum(route_risk(eligible[name]) for name,_,_ in path))
            print('      Estimated first-attempt course completion %.2f%%'%(100*chance))
        elapsed=d['entry_seconds']
        print('%6.1f  Entry, scan and announcements'%elapsed)
        for name,move,sec in path:
            elapsed+=move+sec
            print('%6.1f  %s  (approach %.1fs, action %.1fs)'%(elapsed,name,move,sec))
if __name__=='__main__':
    try: main()
    except (KeyError,TypeError,ValueError,OSError) as exc:
        sys.exit('Check input: '+str(exc))
