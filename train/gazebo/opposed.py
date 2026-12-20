"""Two-arm side entry for selected objects in the Gazebo suite."""
from dataclasses import replace

import numpy as np
from scipy.spatial import ConvexHull, QhullError

from sim.control import ik
from sim.scene import SIDES
from train.depth.observe import circle
from train.grip.env import ramp, STEPS
from train.v4.clearance import clear
from train.v4.plan import Move

BLOCKS = 'ycb_070-a_colored_wood_blocks'
BOARD = 'ycb_071_nine_hole_peg_test'
SKILLET = 'ycb_027_skillet'
SUGAR = 'ycb_004_sugar_box'
MODELS = frozenset((BLOCKS,BOARD,SKILLET,SUGAR))


def skillet_fit(obj,xyz):
    """Fit the pan below the handle, then recover heading from its extension."""
    rim = xyz[xyz[:,2]<.054,:2]
    if len(rim)<24 or not np.isfinite(xyz).all():
        return None
    try:
        edge = rim[ConvexHull(rim).vertices]
    except QhullError:
        return None
    if len(edge)<16:
        return None
    center = circle(edge)
    # The known 132 mm radius constrains the fit when part of the
    # silhouette is clipped. Reject narrow arcs and incompatible outlines.
    if not .112<np.median(np.linalg.norm(edge-center,axis=1))<.150:
        return None
    for _ in range(4):
        delta = edge-center
        radius = np.linalg.norm(delta,axis=1)
        if radius.min()<.050:
            return None
        center += np.linalg.lstsq(delta/radius[:,None],radius-.132,rcond=None)[0]
    delta = edge-center
    arc = delta[abs(np.linalg.norm(delta,axis=1)-.132)<.015]
    # Require support around the center regardless of camera-frame yaw.
    angles = np.sort(np.arctan2(arc[:,1],arc[:,0]))
    if len(arc)<12 or np.diff(np.r_[angles,angles[0]+2*np.pi]).max()>=np.pi:
        return None
    xy = xyz[:,:2]-center
    handle = xy[(xyz[:,2]>.060)&(np.linalg.norm(xy,axis=1)>.160)]
    if len(handle)<24:
        return None
    along = handle.mean(0)
    length = np.linalg.norm(along)
    if not .175<length<.310:
        return None
    along /= length
    across = np.array([-along[1],along[0]])
    if np.quantile(abs(handle@across),.95)>.040:
        return None
    # Nominal origin and mass offsets of this model in the handle frame.
    # The requested destination refers to the full object, not the pan.
    origin = .083*along-.014*across
    mass = .024*along+.022*across
    pan = replace(obj,xy=tuple(center),goal=tuple(np.asarray(obj.goal)-origin))
    return pan,np.arctan2(along[1],along[0]),mass


def _pair(obj,j,yaw,span,offset):
    """Adapt the research branch's opposed motion to the measured contact span."""
    if obj.name==SKILLET:
        height,lift,squeeze,gap = .013,.150,.022,.030
    elif obj.name==SUGAR:
        height,lift,squeeze,gap = .090,.145,.012,.035
    elif obj.name==BLOCKS:
        height,lift,squeeze,gap = obj.size[2]-.060,.175,.021,.040
    else:
        height,lift,squeeze,gap = .006,.145,.026,.040
    axis = np.array([np.cos(yaw),np.sin(yaw)])
    start = np.asarray(obj.xy)
    # Preserve the translation of the object when shifting the contact line.
    xy = start+offset+(np.asarray(obj.goal)-start)*ramp('carry')[:,None]
    z = height+lift*(ramp('lift')-ramp('lower'))+.002*ramp('lower')
    entry = 1-ramp('descend')
    if obj.name==SUGAR:
        # A lateral retreat can sweep the unused pad through a tall box
        # left at pickup. Withdraw vertically after releasing the load.
        z += .110*ramp('retreat')
    else:
        entry += ramp('retreat')
    owners = ('','LR') if j else ('LR','')
    moves = []
    for opened in (False,True):
        # Exterior pads extend 12 mm beyond each slide. Start 32 mm
        # clear of each face and approach horizontally to a 12 mm gap.
        reach = span/2+gap+.012+.012+.020*entry
        if not opened:
            reach -= (.012+squeeze)*(ramp('close')-ramp('release',.12,.78))
        path = np.full((STEPS,16),gap)
        for arm,side in enumerate(SIDES):
            p = np.column_stack((xy+(1-2*arm)*reach[:,None]*axis,z))
            path[:,8*arm:8*arm+6] = ik(side,p,yaw)
        moves.append(Move(path,owners,'clamp'))
    return moves


def _candidates(obj,xyz):
    if obj.name==SKILLET:
        fit = skillet_fit(obj,xyz)
        if fit is None:
            return
        pan,heading,mass = fit
        # Prefer a diagonal close to the mass axis. If reach or clearance
        # fails, the opposite diagonal can keep the arms uncrossed.
        for turn in (.60,.50,.75,-.45,-.55):
            yaw = (heading+turn)%np.pi
            tangent = np.array([np.sin(yaw),-np.cos(yaw)])
            # Center the contact chord on the projected load.
            yield pan,yaw,.261,tangent*(mass@tangent)
        return
    if obj.name==SUGAR:
        # The narrow faces are farther apart. Press on these ends to
        # resist tipping during carry instead of pinching across the waist.
        width,length,height = obj.size
        if (len(xyz)>=24 and np.isfinite(xyz).all() and .030<width<.060
                and .080<length<.105 and .160<height<.190):
            yield obj,(obj.yaw+np.pi/2)%np.pi,length,np.zeros(2)
        return
    # These profiles assume a full, upright object larger than one jaw.
    # Reject a truncated outline or an incompatible measured height.
    low,high = (.13,.19) if obj.name==BLOCKS else (.025,.060)
    if (obj.name not in MODELS or not low<=obj.size[2]<=high
            or not all(.115<w<.180 for w in obj.size[:2])
            or not np.isfinite(xyz).all()):
        return
    top = xyz[xyz[:,2]>obj.size[2]-.008,:2]
    if len(top)<24:
        return
    bias = top.mean(0)-obj.xy
    # Use the face normal closest to the line between the bases first.
    for k in sorted((0,1),key=lambda k: -abs(np.sin(obj.yaw+k*np.pi/2))):
        yaw = (obj.yaw+k*np.pi/2)%np.pi
        tangent = np.array([np.sin(yaw),-np.cos(yaw)])
        # Slide both pads toward the visible top center along the edge.
        # Keep their midpoint across the object centered on the outline.
        offset = tangent*np.clip(bias@tangent,-.014,.014)
        yield obj,yaw,obj.size[k],offset


def opposed_pair(obj,xyz,j):
    """Choose one collision-screened contact pair before running either rollout."""
    for target,yaw,span,offset in _candidates(obj,xyz):
        try:
            moves = _pair(target,j,yaw,span,offset)
        except ValueError as error:
            if str(error) not in ('outside vertical workspace','joint range'):
                raise
            continue
        if clear(moves[0].path,moves[1].path,check_self=True):
            return moves
    return []
