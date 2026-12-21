"""Paired first-attempt transfers and no-squeeze controls on cached YCB meshes."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
from dataclasses import replace
from functools import partial
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull, QhullError

from sim.control import targets, vertical_path
from sim.scene import DT, GAP, Item, LIMITS, SIDES
from sim.trial import CYCLE
from train.depth.observe import circle, rectangle
from train.plates.depth import scan, cloud, fit
from train.v3.plate import commands
from train.v4.plan import Move, parked, side_clamp
from train.v4.timing import score
from train.v4.world import step
from warpbench.native import compile_trace, PHASE
from . import effort, opposed
from .pinch import pinch
from .assets import CACHE, PIN, PARENT
from .world import cavity, load, model, reset, scenario


def perceive(name,goal,xyz,baseline=False):
    """Fit a grasp from segmented stereo points. No simulator pose or extents."""
    if len(xyz)<24 or not np.isfinite(xyz).all():
        return None
    code = int(name[4:7])
    inset = 0.
    if code in (24,29):
        lip = fit(xyz)
        if lip is None:
            return None
        w = length = lip.diameter
        xy,h,yaw = lip.xy,lip.height,0.
        inside = w/2-np.linalg.norm(xyz[:,:2]-xy,axis=1)
        band = xyz[(inside>.010)&(inside<.014),2]
        inset = .011 if len(band)>=10 and h-np.median(band)<.010 else .003
        if not baseline and inset>.005:
            # When a sector is missing, its innermost visible points bias
            # the radial fit. Use the outer silhouette for the lateral clamp.
            edge = xyz[ConvexHull(xyz[:,:2]).vertices,:2]
            if len(edge)<12:
                return None
            xy = circle(edge)
            w = length = 2*float(np.median(np.linalg.norm(edge-xy,axis=1)))
        name,kind = 'plate','dish'
    else:
        kind = 'box'
        if code in (25,65):
            kind = 'cup'
        elif 12<=code<=18 or 53<=code<=58:
            kind = 'fruit'
        elif 30<=code<=33:
            kind = 'utensil'
        h = float(np.quantile(xyz[:,2],.98))
        band = xyz[xyz[:,2]>h-.065] if h>.18 else xyz
        if len(band)<24:
            return None
        xy,yaw,(w,length) = rectangle(band[:,:2],False)
    if min(w,length,h)<=0:
        return None
    return Item(name,kind,(w,length,h),0.,0.,tuple(xy),goal,yaw,(0.,0.),0.),inset


# These rigid models have a graspable cross section near the middle of their
# long axis. Round vessels and other objects keep their existing strategies.
SECTION_MODELS = frozenset({11, 31, 33, 50, 51})


def cross_section(obj,xyz,side):
    """Fit the opposing sides of the object over the width of the pads."""
    if int(obj.name[4:7]) not in SECTION_MODELS:
        return None
    center = np.asarray(obj.xy)
    c,s = np.cos(obj.yaw),np.sin(obj.yaw)
    axes = np.array([[c,-s],[s,c]])
    across,along = ((xyz[:,:2]-center)@axes).T
    lo,hi = np.quantile(along,[.02,.98])
    middle = (lo+hi)/2
    # Simulated pads are 28 mm wide along the object.
    band = abs(along-middle)<.015
    if band.sum()<16:
        return None
    left,right = np.quantile(across[band],[.01,.99])
    width = right-left
    if not .006<width<GAP[side]-.003:
        return None
    # A strongly narrowed banana section can pinch the raised curve and
    # rotate the fruit during lift. Keep the whole-outline approach there.
    if obj.name=='ycb_011_banana' and width<.5*obj.size[0]:
        return None
    offset = axes@[(left+right)/2,middle]
    height = float(np.quantile(xyz[band,2],.95))
    if height<=0:
        return None
    return replace(obj,xy=tuple(center+offset),goal=tuple(np.asarray(obj.goal)+offset),
                   size=(width,.030,height),kind='utensil' if height<.025 else 'box')


MUG = 'ycb_025_mug'


def mug_wall(obj,xyz):
    """Locate a wall opposite the handle of the upright, empty YCB mug."""
    if len(xyz)<24 or not np.isfinite(xyz).all() or not .073<obj.size[2]<.090:
        return None
    # The upper lip extends above the handle. Require a ring around the
    # center, since a partial arc alone can give a plausible circle fit.
    rim = xyz[xyz[:,2]>obj.size[2]-.006,:2]
    if len(rim)<24:
        return None
    try:
        edge = rim[ConvexHull(rim).vertices]
    except QhullError:
        return None
    center = circle(edge)
    delta = edge-center
    radii = np.linalg.norm(delta,axis=1)
    angles = np.sort(np.arctan2(delta[:,1],delta[:,0]))
    if (len(edge)<12 or not .042<np.median(radii)<.050
            or np.ptp(radii)>.010 or np.diff(np.r_[angles,angles[0]+2*np.pi]).max()>np.pi/2):
        return None
    xy = xyz[:,:2]-center
    handle = xy[np.linalg.norm(xy,axis=1)>.052]
    if len(handle)<12:
        return None
    direction = handle.mean(0)
    length = np.linalg.norm(direction)
    if not .054<length<.073:
        return None
    direction /= length
    if np.any(handle@direction<.045):
        return None
    # Center the pads 34 mm from the rim center to clear the inner taper,
    # and the requested body origin lies 12 mm toward the handle.
    contact = center-.034*direction
    origin = center+.012*direction
    return contact,contact+(np.asarray(obj.goal)-origin),np.arctan2(-direction[1],-direction[0])


def single_arm(j,active,strategy):
    path = np.tile(np.r_[parked('L'),parked('R')],(len(PHASE),1))
    path[:,8*j:8*j+8] = active
    return Move(path,('',SIDES[j]) if j else (SIDES[j],''),strategy)


def plan_pair(obs,xyz,j,baseline=False,previous=False,fixed_angle=False,overhead=False):
    if not baseline and not previous and obs[0].kind!='dish':
        if not fixed_angle and obs[0].name==MUG:
            wall = mug_wall(obs[0],xyz)
            if wall is None:
                return []
            # The pads span a curved, tapered section of the collision mesh.
            # Its effective width sets a 49 mm approach and 3 mm close command.
            return [single_arm(j,vertical_path(SIDES[j],*wall,.026,.035,opened),'mug_wall')
                    for opened in (False,True)]
        if not fixed_angle and not overhead and obs[0].name in opposed.MODELS:
            return opposed.opposed_pair(obs[0],xyz,j)
        local = None if fixed_angle else pinch(obs[0],xyz,SIDES[j])
        arm = j
        # The wider left hand may reach a large Duplo section across the table.
        if not fixed_angle and local is None and j==1 and obs[0].name=='ycb_073-g_lego_duplo':
            local = pinch(obs[0],xyz,'L')
            if local is not None:
                arm = 0
                local = replace(local,kind='box')
        strategy = 'edge_pinch' if local is not None else 'cross_section'
        if local is None:
            local = cross_section(obs[0],xyz,SIDES[j])
        if local is not None:
            try:
                moves = [plan((local,0.),arm,opened) for opened in (False,True)]
            except ValueError as error:
                if str(error) not in ('outside vertical workspace','joint range'):
                    raise
            else:
                for move in moves:
                    move.strategy = strategy
                    if arm!=j:
                        move.owners = ('','L')
                return moves
    return [plan(obs,j,opened,baseline) for opened in (False,True)]


def plan(obs,j,opened,baseline=False):
    obj,inset = obs
    # An overhead view misses the equator. A sphere's measured height
    # gives a lower bound on clearance when the jaws cannot span it.
    if (not baseline and obj.kind=='fruit' and obj.size[2]>GAP['L']
            and obj.size[0]<=GAP[SIDES[j]]-.003):
        diameter = max(obj.size)
        obj = replace(obj,size=(diameter,)*3,yaw=0.)
    if obj.kind=='dish' and not baseline and inset>.005:
        # Shallow slopes eject a vertical rim pinch. Use the outside pads.
        path,who,style = side_clamp(obj,opened),'LR','clamp'
    elif obj.kind=='dish':
        tip = .008 if baseline else max(.008,obj.size[2]-.012)
        path,who,style = commands(obj,opened,inset=inset,tip_height=tip),'LR','rim'
    elif obj.kind!='cup' and obj.size[0]>GAP[SIDES[j]]-.003:
        path,who,style = side_clamp(obj,opened),'LR','clamp'
    else:
        return single_arm(j,targets(SIDES[j],obj,opened),'single')
    return Move(path,(who,'') if not j else ('',who),style)


EMPTY_CLOSURE = dict(close_required='',close_touching='',L_command_mm='',L_gap_mm='',
                     R_command_mm='',R_gap_mm='')


def closure(move,j,frame,ctrl):
    """Report the last close step, including any effort correction. Scoring only."""
    report = EMPTY_CLOSURE.copy()
    required,touching = [],[]
    for arm,side in enumerate(SIDES):
        if side not in move.owners[j]:
            continue
        # The recorder stores rim contacts per hand, all other contacts
        # on the object's channel. Clamp bits identify the opposing hands.
        mask = int(frame[arm if move.strategy=='rim' else j,4])
        for pad in ([arm] if move.strategy=='clamp' else [0,1]):
            name = side+str(pad)
            required.append(name)
            if mask & (1<<pad):
                touching.append(name)
        report[side+'_command_mm'] = round(float(ctrl[8*arm+6:8*arm+8].sum()*1000),3)
        report[side+'_gap_mm'] = round(float(frame[arm,17:19].sum()*1000),3)
    report.update(close_required=' '.join(required),close_touching=' '.join(touching) or 'none')
    return report


def execute(lib,m,j,item,move,feedback=False):
    bodies = np.array([m.body(s+'item').id for s in SIDES],np.int32)
    d = mj.MjData(m)
    d.qpos[:16] = d.ctrl[:] = move.path[0]
    mj.mj_forward(m,d)
    info = {}
    if feedback:
        trace,hits,info = effort.run(lib,m,d,move,bodies)
    else:
        trace,hits = step(lib,m,d,move.path,move,bodies)
    mj.mj_forward(m,d)
    expected = effort.LIFT if feedback and info['effort_state']!='ready' else len(PHASE)
    expected += info.get('extra_steps',0)
    if len(trace)!=expected or abs(d.time-expected*DT)>1e-6:
        raise RuntimeError('unexpected cycle length')
    end = effort.LIFT-1+info.get('extra_steps',0)
    ctrl = info.pop('close_ctrl',move.path[effort.LIFT-1])
    info.update(closure(move,j,trace[end],ctrl))
    t = trace[:,j].copy()
    if move.owners[j] == SIDES[1-j]:
        t[:,11:] = trace[:,1-j,11:]
    if move.strategy=='rim':
        flags = trace[:,:,4].astype(int)
        t[:,4] = (flags[:,j]&12)|(flags[:,0]&flags[:,1]&3)
    if feedback and info['effort_state']!='ready':
        return dict(outcome='collision' if hits[j] else 'unconfirmed',lift=0,contact='',
                    rise=round(float(t[:,2].max()-item.size[2]/2),6),
                    error='',collision=hits[j],**info)
    clock = PHASE
    if info.get('extra_steps'):
        clock = np.insert(PHASE,effort.LIFT,['close']*info['extra_steps'])
    measured = score(t,item,hits[j],clock)
    lo,hi = np.array(LIMITS).T
    q = trace[:,:,11:17]
    measured.peak_joint_excursion = max(0.,float((q-hi).max()),float((lo-q).max()))
    result = measured.result(SIDES[j],item,0,0,d.xpos[bodies[j]])
    return dict(outcome=result['outcome'],lift=int(result['sustained_lift']),
                contact=result['bilateral_fraction'],rise=result['peak_rise_m'],
                error=result['final_error_m'],collision=result['collision'],**info)


def trials(meta,lib,seed,cases,cache,baseline=False,previous=False,feedback=False,fixed_angle=False,overhead=False):
    asset = load(meta['name'],cache)
    if asset[0]!=meta:
        raise ValueError('stale cache for '+meta['name'])
    rows = []
    for side in range(min(2,cases)):
        items,j = scenario(meta,seed,side)
        m = model(asset,items,j)
        if meta['name'][4:7] in ('024','025','029','065'):
            view,contact = cavity(m,j)
            if None in (view,contact) or view<10 or abs(view-contact)>5:
                raise ValueError('check vessel cavity for '+meta['name'])
        for i in range(side,cases,2):
            items,j = scenario(meta,seed,i)
            reset(m,items,j)
            item = items[j]
            points = scan(m,j,'1080p',half_zone=.405)
            xyz = cloud(points,'1080p',seed,i,stream=j)
            obs = perceive(item.name,item.goal,xyz,baseline)
            moves = []
            reason = 'no_fit'
            if obs is not None:
                try:
                    moves = plan_pair(obs,xyz,j,baseline,previous,fixed_angle,overhead)
                    if not moves and item.name in opposed.MODELS:
                        reason = 'no_side_plan'
                except ValueError as e:
                    if str(e) not in ('outside vertical workspace','joint range'):
                        raise
                    reason = 'unreachable'
            for k,mode in enumerate(('grip','open')):
                row = dict(name=item.name,scene=i,side=SIDES[j],mode=mode,points=len(xyz),
                           strategy=moves[k].strategy if moves else 'blocked',
                           outcome=reason,lift=0,contact='',rise='',error='',collision='',**EMPTY_CLOSURE)
                if feedback:
                    row.update(effort_state='bypassed',extra_steps=0,max_adjustment_mm=0.)
                if moves:
                    row.update(execute(lib,m,j,item,moves[k],feedback and mode=='grip'))
                rows.append(row)
    return rows


def summarize(rows):
    grip = [r for r in rows if r['mode']=='grip']
    controls = [r for r in rows if r['mode']=='open' and r['strategy']!='blocked']
    outcomes = Counter(r['outcome'] for r in grip)
    hits = outcomes['success']
    seconds = len(grip)*CYCLE+sum(r.get("extra_steps",0) for r in grip)*DT
    return dict(requests=len(grip),successes=hits,misses=len(grip)-hits,
                outcomes=dict(outcomes),lifts=sum(r['lift'] for r in grip),
                simulated_cycle_seconds=round(seconds,6),correct_per_sim_min=60*hits/seconds,
                executed_controls=len(controls),open_lifts=sum(r['lift'] for r in controls),
                open_collisions=sum(r['outcome']=='collision' for r in controls),
                open_successes=sum(r['outcome']=='success' for r in controls))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--seed',type=int,default=984211)
    p.add_argument('--workers',type=int,default=4)
    p.add_argument('--cases',type=int,default=16,help='requests per model')
    p.add_argument('--cache',type=Path,default=CACHE)
    p.add_argument('--out',type=Path,default=Path('local/gazebo-test'))
    variant = p.add_mutually_exclusive_group()
    variant.add_argument('--overhead',action='store_true',help='disable opposed side entry on blocks, peg board, sugar box and skillet')
    variant.add_argument('--fixed-angle',action='store_true',help='use the previous fixed wrist angle and section')
    variant.add_argument('--effort',action='store_true',help='check simulated motor effort before lifting')
    variant.add_argument('--previous',action='store_true',help='use the rim improvements without cross-section grasps')
    variant.add_argument('--baseline',action='store_true',help='fixed tip depth and width-only clearance')
    p.add_argument('--only',nargs='+',help='exact model folder names')
    a = p.parse_args()
    if min(a.workers,a.cases)<1 or a.seed<0:
        p.error('expected positive workers and cases and nonnegative seed')
    manifest = json.loads((a.cache/'assets.json').read_text())
    models = {r['name']:r for r in manifest['assets']}
    if manifest['source']!=PIN or manifest['parent']!=PARENT or len(models)!=79:
        p.error('rebuild the pinned Gazebo cache')
    if a.only:
        if set(a.only)-models.keys():
            p.error('unknown model name')
        models = {k:models[k] for k in a.only}
    a.out.mkdir(parents=True,exist_ok=True)
    rows = []
    with TemporaryDirectory() as tmp, ProcessPoolExecutor(a.workers) as pool:
        job = partial(trials,lib=compile_trace(tmp),seed=a.seed,cases=a.cases,
                      cache=a.cache,baseline=a.baseline,previous=a.previous,feedback=a.effort,
                      fixed_angle=a.fixed_angle,overhead=a.overhead)
        for n,future in enumerate(as_completed([pool.submit(job,m) for m in models.values()]),1):
            batch = future.result()
            rows.extend(batch)
            print(f"{n}/{len(models)}",batch[0]['name'],summarize(batch)['successes'],flush=True)
    rows.sort(key=lambda r:(r['name'],r['scene'],r['mode']))
    with (a.out/'trials.csv').open('w') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    report = dict(source=PIN,seed=a.seed,baseline=a.baseline,previous=a.previous,cases=a.cases,engine=mj.__version__,overall=summarize(rows),
                  assets={k:summarize([r for r in rows if r['name']==k]) for k in models})
    if a.overhead:
        report["overhead"] = True
    if a.fixed_angle:
        report["fixed_angle"] = True
    if a.effort:
        report["effort"] = True
    (a.out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(report['overall'])
    if report['overall']['open_lifts'] or report['overall']['open_successes']:
        raise RuntimeError('no-squeeze control failed')


if __name__=='__main__':
    main()
