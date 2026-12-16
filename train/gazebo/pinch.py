"""Select a vertical pinch from the measured edges under both pads."""
from dataclasses import replace

import numpy as np
from sim.scene import GAP


# Limit the search to graspable sections of each silhouette.
# These are empirical bounds on the measured width, in metres.
WIDTH_LIMITS = {
    'ycb_035_power_drill': .054,
    'ycb_037_scissors': .055,
    'ycb_042_adjustable_wrench': .055,
    'ycb_048_hammer': .055,
    'ycb_052_extra_large_clamp': .075,
    'ycb_073-g_lego_duplo': np.inf,
}
STRIP = .007  # Four adjacent strips cover a 28 mm pad.
ANGLES = np.deg2rad(np.arange(-36,37,4))
POSITIONS = np.arange(-8,9)


def pinch(obj,xyz,side):
    """Rank opposing edges by width variation and distance from the cloud center."""
    if obj.name not in WIDTH_LIMITS or len(xyz)<24 or not np.isfinite(xyz).all():
        return None
    points = xyz[:,:2]-obj.xy
    center = points.mean(axis=0)
    # Favor balance over edge straightness on heavy tools. The wrench
    # head biases the visible centroid along the fitted long axis. Move
    # another half pad toward it, independent of the axis sign.
    weight = .12
    if obj.name in ('ycb_042_adjustable_wrench','ycb_048_hammer'):
        weight = 1.
    if obj.name=='ycb_042_adjustable_wrench':
        axis = np.array([-np.sin(obj.yaw),np.cos(obj.yaw)])
        center += 2*STRIP*np.sign(center@axis)*axis
    max_width = min(GAP[side]-.009,WIDTH_LIMITS[obj.name])
    best_cost = np.inf
    best = None
    for yaw in obj.yaw+ANGLES:
        c,s = np.cos(yaw),np.sin(yaw)
        axes = np.array([[c,-s],[s,c]])
        across,along = (points@axes).T
        middle = center@axes[:,1]
        # Candidate centers span +/-56 mm. Include two strips beyond
        # each extreme to cover the pad at either end of the search.
        start = POSITIONS[0]-2
        bins = np.floor((along-middle)/STRIP).astype(int)-start
        count = len(POSITIONS)+3
        inside = (bins>=0)&(bins<count)
        lo = np.full(count,np.inf)
        hi = np.full(count,-np.inf)
        np.minimum.at(lo,bins[inside],across[inside])
        np.maximum.at(hi,bins[inside],across[inside])
        for k,position in enumerate(POSITIONS):
            left,right = lo[k:k+4],hi[k:k+4]
            # Missing strips and narrow slivers cannot support a reliable fit.
            if (right-left).min()<.006:
                continue
            width = right.max()-left.min()
            if width>max_width:
                continue
            offset = axes@[(left.min()+right.max())/2,middle+position*STRIP]
            distance = np.linalg.norm(offset-center)
            # Reject drill contacts with a long lever arm about the visible center.
            if obj.name=='ycb_035_power_drill' and distance>.040:
                continue
            cost = np.ptp(left)+np.ptp(right)+weight*distance
            if cost<best_cost:
                best_cost = cost
                best = yaw,offset,width
    if best is None:
        return None
    yaw,offset,width = best
    # The low fingertip approach is shared with flat utensils. Apply
    # the same offset at release so the requested translation is preserved.
    return replace(obj,xy=tuple(obj.xy+offset),goal=tuple(obj.goal+offset),
                   size=(width,4*STRIP,obj.size[2]),kind='utensil',yaw=yaw)
