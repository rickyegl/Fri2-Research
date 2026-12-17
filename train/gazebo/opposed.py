"""Two-arm side entry for oversized rectangular objects in the Gazebo suite."""
import numpy as np

from sim.control import ik
from sim.scene import SIDES
from train.grip.env import ramp, STEPS
from train.v4.clearance import clear
from train.v4.plan import Move

BLOCKS = 'ycb_070-a_colored_wood_blocks'
BOARD = 'ycb_071_nine_hole_peg_test'
MODELS = frozenset((BLOCKS,BOARD))
HALF_GAP = .040


def _pair(obj,j,yaw,span,offset):
    """Adapt the research branch's opposed motion to the measured contact span."""
    tall = obj.name==BLOCKS
    height,lift,squeeze = (obj.size[2]-.060,.175,.021) if tall else (.006,.145,.026)
    axis = np.array([np.cos(yaw),np.sin(yaw)])
    start = np.asarray(obj.xy)
    # Preserve the translation of the object when shifting the contact line.
    xy = start+offset+(np.asarray(obj.goal)-start)*ramp('carry')[:,None]
    z = height+lift*(ramp('lift')-ramp('lower'))+.002*ramp('lower')
    entry = 1-ramp('descend')+ramp('retreat')
    owners = ('','LR') if j else ('LR','')
    moves = []
    for opened in (False,True):
        # Exterior pads extend 12 mm beyond each slide. Start 32 mm
        # clear of each face and approach horizontally to a 12 mm gap.
        reach = span/2+HALF_GAP+.012+.012+.020*entry
        if not opened:
            reach -= (.012+squeeze)*(ramp('close')-ramp('release',.12,.78))
        path = np.full((STEPS,16),HALF_GAP)
        for arm,side in enumerate(SIDES):
            p = np.column_stack((xy+(1-2*arm)*reach[:,None]*axis,z))
            path[:,8*arm:8*arm+6] = ik(side,p,yaw)
        moves.append(Move(path,owners,'clamp'))
    return moves


def opposed_pair(obj,xyz,j):
    """Choose one collision-screened face pair before running either rollout."""
    # These profiles assume a full, upright object larger than one jaw.
    # Reject a truncated outline or an incompatible measured height.
    low,high = (.13,.19) if obj.name==BLOCKS else (.025,.060)
    if (obj.name not in MODELS or not low<=obj.size[2]<=high
            or not all(.115<w<.180 for w in obj.size[:2])
            or not np.isfinite(xyz).all()):
        return []
    top = xyz[xyz[:,2]>obj.size[2]-.008,:2]
    if len(top)<24:
        return []
    bias = top.mean(0)-obj.xy
    # Use the face normal closest to the line between the bases first.
    for k in sorted((0,1),key=lambda k: -abs(np.sin(obj.yaw+k*np.pi/2))):
        yaw = (obj.yaw+k*np.pi/2)%np.pi
        tangent = np.array([np.sin(yaw),-np.cos(yaw)])
        # Slide both pads toward the visible top center along the edge.
        # Keep their midpoint across the object centered on the outline.
        offset = tangent*np.clip(bias@tangent,-.014,.014)
        try:
            moves = _pair(obj,j,yaw,obj.size[k],offset)
        except ValueError as error:
            if str(error) not in ('outside vertical workspace','joint range'):
                raise
            continue
        if clear(moves[0].path,moves[1].path):
            return moves
    return []
