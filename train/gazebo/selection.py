"""Stereo-fitted, simulation-only grasp planning for the two known tool models."""
from dataclasses import dataclass, replace
from functools import lru_cache
import math

import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial import cKDTree

from sim.scene import GAP, SIDES, Item
from sim.control import targets
from train.v4.plan import Move, parked
from train.v4.timing import retime, CLOCK
from warpbench.native import PHASE
from train.plates.depth import X, BASE, MODES, scan
from .ggx import vertical
from .ggx_policy import TOOLS
from .world import load, model
from .bench import execute


def rot(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


SIDE_MODELS = frozenset({'ycb_004_sugar_box','ycb_005_tomato_soup_can',
                         'ycb_006_mustard_bottle','ycb_027_skillet',
                         'ycb_070-a_colored_wood_blocks','ycb_071_nine_hole_peg_test'})


ROUND_MODELS = frozenset({'ycb_019_pitcher_base','ycb_025_mug','ycb_028_skillet_lid',
                          'ycb_053_mini_soccer_ball'})


@lru_cache(maxsize=12)
def template(name):
    if name not in TOOLS | SIDE_MODELS | ROUND_MODELS:
        raise ValueError('unknown tool')
    asset = load(name)
    meta, vertices, triangles, _ = asset
    # Rasterize the object silhouette at 0.5 mm and subsample at 2 mm.
    half = max(320,4*int(np.ceil(np.max(abs(vertices[:,:2]))*500))+4)
    im = Image.new('1',(2*half,2*half))
    draw = ImageDraw.Draw(im)
    uv = np.rint(vertices[:,:2]*2000+half).astype(int)
    for tri in triangles:
        draw.polygon(uv[tri].ravel().tolist(), fill=1)
    pts = (np.argwhere(np.asarray(im)[::4,::4])[:,::-1]-half//4)*.002
    return asset, pts, cKDTree(pts)


def principal(x):
    u = np.linalg.eigh(np.cov(x.T))[1][:,1]
    return math.atan2(u[1], u[0])


def register(name, xyz):
    """Planar alignment using both signs of the major axis. No trial state."""
    asset, pts, tree = template(name)
    xy = xyz[:,:2]
    if len(xy)<100 or not np.isfinite(xyz).all():
        return None
    center = xy.mean(0)
    initial = principal(xy) - principal(pts)
    best = None
    for a in (initial, initial+np.pi):
        R = rot(a)
        t = center - R @ pts.mean(0)
        for _ in range(9):
            dist, idx = tree.query((xy-t)@R)
            # Use the silhouette boundary to refine alignment.
            use = dist > .001
            if use.sum() < 12:
                break
            x, y = pts[idx[use]], xy[use]
            xc, yc = x.mean(0), y.mean(0)
            cov = (x-xc).T@(y-yc)
            a = math.atan2(cov[0,1]-cov[1,0], np.trace(cov))
            R = rot(a)
            t = yc-R@xc
        error = np.sqrt(np.mean(tree.query((xy-t)@R)[0]**2))
        if best is None or error < best[0]:
            best = error, t, a
    return best if best[0]<.004 else None


@dataclass
class Proposal:
    source: str
    xy: np.ndarray
    yaw: float
    width: float
    cost: float
    arm: int


def candidates(obj, xyz, j, fit, poses, scores):
    meta = template(obj.name)[0][0]
    _, t, a = fit
    com = t+rot(a)@meta['com'][:2]
    gap = GAP[SIDES[j]]
    xy = xyz[:,:2]
    pool = []
    def add(p, yaw, source, penalty):
        across, along = ((xy-p)@rot(yaw)).T
        # The pads are 28 mm long. Include 1 mm of uncertainty on either side.
        mask = abs(along) < .015
        if mask.sum() < 16:
            return
        left, right = across[mask].min(), across[mask].max()
        w = right-left
        if not .009 < w < gap-.007:
            return
        mid = p+rot(yaw)[:,0]*((left+right)/2)
        distance = np.linalg.norm(mid-com)
        if distance>.034 or abs((left+right)/2)>.013:
            return
        # Prefer flat opposing faces with a short lever arm.
        parts = [across[mask & (along*sign>=0)] for sign in (-1,1)]
        if min(map(len, parts))<6:
            return
        slope = abs(parts[0].min()-parts[1].min()) + abs(parts[0].max()-parts[1].max())
        pool.append(Proposal(source,mid,yaw,w,distance+.75*slope+penalty,j))
    theta = principal(xy)+np.pi/2
    for yaw in theta+np.deg2rad(np.arange(-32,33,4)):
        for dy in np.arange(-.024,.0241,.004):
            add(com+rot(yaw)[:,1]*dy,yaw,'analytical',0.)
    if poses is not None:
        if (poses.shape != (100,4,4) or scores.shape != (100,) or
                not np.isfinite(poses).all() or not np.isfinite(scores).all()):
            raise ValueError('bad generator output')
        for k in np.argsort(-scores):
            pose = vertical(obj,xyz,SIDES[j],poses[k])
            if pose is not None:
                part, _ = pose
                add(np.array(part.xy),part.yaw,'ggx',.002*(1-float(scores[k])))
    return sorted(pool,key=lambda p:p.cost)


def shortlist(pool, limit):
    """Keep a diverse set of candidates, including the best of each family."""
    selected = []
    for source in ('analytical','ggx',None):
        for p in pool:
            if len(selected)>=limit:
                return selected
            if source and source != p.source:
                continue
            if all(np.linalg.norm(p.xy-q.xy)>.006 or
                   abs(math.sin(p.yaw-q.yaw))>.14 for q in selected):
                selected.append(p)
                if source:
                    break
    return selected


def path_pair(obj, j, fit, p, fast):
    arm = SIDES[p.arm]
    goal = np.asarray(obj.goal)+p.xy-fit[1]
    part = replace(obj,xy=tuple(p.xy),goal=tuple(goal),yaw=p.yaw,
                   size=(p.width,.028,obj.size[2]),kind='box')
    result = []
    for opened in (False,True):
        approach = targets(arm,part,opened,tip_height=.0017)
        # Preserve a finite gap even on the narrowest sections.
        approach[:,6:8] = np.maximum(approach[:,6:8],.0015)
        rest = np.tile(parked(SIDES[1-p.arm]),(len(approach),1))
        path = np.column_stack((rest,approach) if p.arm else (approach,rest))
        owners = ('',arm) if j else (arm,'')
        result.append(Move(retime(path) if fast else path,owners,p.source))
    return result


def forecast_scene(obj,j,fit,delta=(0.,0.),mu=.65):
    """Independent known CAD model at the observed pose with assumed friction."""
    asset = template(obj.name)[0]
    meta = asset[0]
    est = replace(obj,xy=tuple(fit[1]+delta),yaw=fit[2],size=tuple(meta['size']),
                  kg=meta['kg'],mu=mu)
    other = Item('distractor','box',(.04,.04,.05),.08,.8,(.48,(2*j-1)*.42),
                 (.48,(2*j-1)*.42),0.,(0.,0.),0.)
    return model(asset, [other,est] if j else [est,other],j), est


def refine(obj, j, xyz, fit):
    """Use a predicted stereo view to compensate for occluded tips and edges."""
    scene, _ = forecast_scene(obj,j,fit)
    u,v,z = scan(scene,j,'1080p',half_zone=.405).T
    if len(u)<100:
        return fit
    f = MODES['1080p'][2]
    xy = np.column_stack((X+v*z/f,-BASE/2+u*z/f))
    angle = principal(xyz[:,:2])-principal(xy)
    angle = (angle+np.pi/2)%np.pi-np.pi/2
    center = xyz[:,:2].mean(0)-rot(angle)@(xy.mean(0)-fit[1])
    if np.linalg.norm(center-fit[1])>.018 or abs(angle)>.1:
        return fit
    return fit[0], center, fit[2]+angle


def simulate(job):
    lib, scene, j, move, clock, grip_mode = job
    m,item = scene
    return execute(lib,m,j,item,move,True,clock=clock,monitor_tilt=True,grip_mode=grip_mode)


def candidate_pool(obj,xyz,j,fit,poses,scores,limit=4):
    pool = candidates(obj,xyz,j,fit,poses,scores)
    picks = shortlist(pool,limit)
    if j==1 and obj.name=='ycb_037_scissors':
        # Right-hand scissors grasps can exceed the 84 mm opening.
        wide = candidates(obj,xyz,0,fit,None,None)
        pool += wide
        picks = shortlist(wide,2)+picks[:limit-2]
    return pool,picks


def select(lib, executor, obj, xyz, j, poses=None, scores=None, limit=4, *,
           prefer_level=False, forecast_log=None, grip_mode=None):
    """Predict on separate estimated scenes, then commit to at most one attempt."""
    fit = register(obj.name,xyz)
    stats = dict(generated=0 if poses is None else len(poses), feasible=0,
                 evaluated=0, forecasts=0, wins=0, fit_mm='', width_mm='', cost_mm='')
    if fit is None:
        return None, stats
    fit = refine(obj,j,xyz,fit)
    stats['fit_mm'] = round(1000*fit[0],3)
    pool,picks = candidate_pool(obj,xyz,j,fit,poses,scores,limit)
    stats['feasible'] = len(pool)
    if not picks:
        return None,stats
    axis = rot(fit[2])[:,1]*.002
    scenes = [forecast_scene(obj,j,fit,delta,mu) for delta,mu in
              [(np.zeros(2),.72), (axis,.45), (-axis,1.05)]]
    best = None
    for fast,clock in ((True,CLOCK),(False,PHASE)):
        paths = []
        for p in picks:
            try:
                moves = path_pair(obj,j,fit,p,fast)
            except ValueError as e:
                if str(e) not in ('outside vertical workspace','joint range'):
                    raise
                continue
            paths.append((p,moves))
        jobs = [(lib,scene,j,moves[0],clock,grip_mode) for p,moves in paths for scene in scenes]
        outcomes = list(executor.map(simulate,jobs))
        stats['evaluated'] += len(paths)
        stats['forecasts'] += len(jobs)
        for k,(p,moves) in enumerate(paths):
            sample = outcomes[3*k:3*k+3]
            wins = sum(r['outcome']=='success' for r in sample)
            collision = any(r['collision'] for r in sample)
            if forecast_log is not None:
                rank = next(i for i,q in enumerate(picks,1) if q is p)
                forecast_log.append(dict(rank=rank,fast=int(fast),wins=wins,collision=collision))
            if wins<2 or collision:
                continue
            # For equally successful plans at the same speed, minimize rotation
            # under gravity. Use the median to tolerate one adverse forecast.
            tilt = np.median([r.get('tilt',np.pi) for r in sample]) if prefer_level else 0.
            key = (wins,-len(clock)-max(r['extra_steps'] for r in sample),-tilt,-p.cost)
            if best is None or key>best[0]:
                best = key,p,moves,clock
        if best is not None and best[0][0]==len(scenes):
            break
    if best is None:
        return None, stats
    key,p,moves,clock = best
    stats.update(wins=key[0],width_mm=round(1000*p.width,2),cost_mm=round(1000*p.cost,2))
    return (moves,clock), stats


class Selector:
    """Opt-in planning for the two tool labels. Reuse the executor and models."""

    def __init__(self, lib, executor, *, weights=None, device='cpu', prefer_level=False):
        self.lib = lib
        self.executor = executor
        self.models = None
        self.device = device
        self.prefer_level = prefer_level
        if weights is not None:
            from .ggx_proposals import samplers
            self.models = samplers(weights,device)

    def plan(self, obs, xyz, j, seed, index):
        """Return (grip/control pair, clock) and diagnostics, or None on rejection."""
        from .ggx_proposals import infer, nominal
        if obs is None:
            return None, {'reason':'no_fit'}
        obj = obs[0]
        if obj.name not in TOOLS:
            moves = nominal(obs,xyz,j)
            return ((moves,PHASE) if moves else None), {'source':'reference'}
        if len(xyz)<100 or not np.isfinite(xyz).all():
            return None, {'reason':'bad_cloud'}
        poses = scores = None
        elapsed = 0.
        if self.models is not None:
            poses,scores,elapsed = infer(xyz,SIDES[j],seed,obj.name,index,self.device,
                                         models=self.models)
        motion,stats = select(self.lib,self.executor,obj,xyz,j,poses,scores,
                              prefer_level=self.prefer_level)
        stats['inference_s'] = elapsed
        return motion,stats
