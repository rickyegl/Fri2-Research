"""Per-step contact reductions and temporal scoring, resident on the selected device."""
import math
import warp as wp
from sim.trial import SCORE
from sim.scene import DT

TILT = wp.constant(float(math.cos(math.radians(SCORE['max_tilt_deg']))))
RADIUS = wp.constant(float(SCORE['target_m']))
SPEED = wp.constant(float(SCORE['max_speed_m_s']))
SPIN = wp.constant(float(SCORE['max_spin_rad_s']))
RELEASE = wp.constant(float(SCORE['max_release_height_m']))
MAX_MISSING = wp.constant(int(round(SCORE['max_unsupported_s'] / DT)))


@wp.kernel
def command(index: wp.array[int], path: wp.array3d[float], ctrl: wp.array2d[float]):
    w, j = wp.tid()
    ctrl[w, j] = path[index[0], w % path.shape[1], j]


@wp.kernel
def advance(index: wp.array[int]):
    index[0] += 1


@wp.kernel
def contacts(count: wp.array[int], worlds: wp.array[int], pairs: wp.array[wp.vec2i],
             types: wp.array[int], lookup: wp.array3d[int], flags: wp.array2d[int],
             collision: wp.array2d[int]):
    i = wp.tid()
    if i >= count[0] or (types[i] & 1) == 0:
        return
    w = worlds[i]
    a = pairs[i][0]
    b = pairs[i][1]
    for j in range(2):
        mask = lookup[a, b, j]
        if mask != 0:
            wp.atomic_or(flags, w, j, mask)
        if mask == 8:
            # Retain an actual offending geom pair, independent of processing order.
            wp.atomic_min(collision, w, j, a * lookup.shape[0] + b)


@wp.kernel
def measure(index: wp.array[int], phases: wp.array[int], bounds: wp.array2d[float],
            bodies: wp.array[int], targets: wp.array3d[float], flags: wp.array2d[int],
            xpos: wp.array2d[wp.vec3], xmat: wp.array2d[wp.mat33],
            q: wp.array2d[float], v: wp.array2d[float],
            counts: wp.array3d[int], stats: wp.array3d[float]):
    w, j = wp.tid()
    h = w % targets.shape[0]
    b = bodies[j]
    phase = phases[index[0]]
    mask = flags[w, j]
    flags[w, j] = 0
    p = xpos[w, b]
    rise = p[2] - targets[h, j, 2]
    stats[w, j, 0] = wp.max(stats[w, j, 0], rise)
    if phase == 1 and (mask & 3) != 0:
        counts[w, j, 0] = 1
    if phase == 2:
        counts[w, j, 1] += 1
        if (mask & 3) == 3 and (mask & 4) == 0:
            counts[w, j, 2] += 1
        stats[w, j, 1] = wp.min(stats[w, j, 1], rise)
    if phase == 3:
        if rise > RELEASE and (mask & 3) != 3:
            counts[w, j, 3] += 1
            if counts[w, j, 3] > MAX_MISSING:
                counts[w, j, 4] = 1
        else:
            counts[w, j, 3] = 0
    if phase == 4:
        k = 16 + 6 * j
        uv = wp.vec3(v[w, k], v[w, k+1], v[w, k+2])
        av = wp.vec3(v[w, k+3], v[w, k+4], v[w, k+5])
        delta = wp.vec2(p[0] - targets[h, j, 0], p[1] - targets[h, j, 1])
        if (mask == 4 and wp.length(delta) <= RADIUS and xmat[w, b][2, 2] >= TILT
                and wp.length(uv) <= SPEED and wp.length(av) <= SPIN):
            counts[w, j, 5] += 1
        else:
            counts[w, j, 5] = 0
    start = j * 8
    gap = q[w, start+6] + q[w, start+7]
    stats[w, j, 2] = wp.min(stats[w, j, 2], gap)
    speed = stats[w, j, 3]
    violation = stats[w, j, 4]
    for a in range(6):
        angle = q[w, start+a]
        speed = wp.max(speed, wp.abs(v[w, start+a]))
        violation = wp.max(violation, wp.max(bounds[a, 0] - angle, angle - bounds[a, 1]))
    stats[w, j, 3] = speed
    stats[w, j, 4] = violation
    # Both arms collectively cover every generalized position and velocity.
    for i in range(15):
        if not wp.isfinite(q[w, 15*j+i]):
            counts[w, j, 6] = 1
    for i in range(14):
        if not wp.isfinite(v[w, 14*j+i]):
            counts[w, j, 6] = 1
