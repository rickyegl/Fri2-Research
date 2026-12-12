"""One contextual action per arm for the entire reach, grasp and release."""
from concurrent.futures import ProcessPoolExecutor
from contextlib import contextmanager
from dataclasses import replace
from functools import partial
from tempfile import TemporaryDirectory

import numpy as np

from sim.control import PHASES, ik
from sim.scene import CATALOG, DT, SIDES, Y, TIP, sample
from sim.trial import initial
from warpbench.native import compile_trace, score_path

# Additional pickup height, additional jaw gap, touchdown correction (mm),
# fraction of release to wait before opening, fraction of release spent opening.
ACTIONS = {
    'original': (0, 0, 0, 0., 1.),
    'settle': (0, 0, -2, .25, .58),
    'light': (0, 12, -2, .16, .72),
    'clearance': (9, 0, -2, .17, .72),
    'high': (23, 0, -2, .22, .65),
    'high_light': (23, 12, -2, .16, .72),
    'early_open': (0, 0, 0, 0., .43),
    'soft_land': (4, 5, -4, .23, .56),
}
NAMES = tuple(CATALOG)
N = 2 * len(NAMES)
K = len(ACTIONS)
STEPS = sum(round(d / DT) for _,d in PHASES)
END = dict(zip((p for p,_ in PHASES), np.cumsum([round(d/DT) for _,d in PHASES])))


def state(arm, name):
    return 2*NAMES.index(name) + SIDES.index(arm)


def contexts(seed, worlds):
    return np.array([state(s, sample(seed,i,s).name) for i in range(worlds) for s in SIDES])


def smooth(x):
    x = np.clip(x,0.,1.)
    return x**3 * (10 + x*(-15 + 6*x))


def ramp(phase, delay=0., duration=1.):
    stop = END[phase]
    count = round(dict(PHASES)[phase]/DT)
    return smooth(((np.arange(1,STEPS+1) - (stop-count))/count-delay)/duration)


DOWN = ramp('descend') - ramp('lift')
PLACE = ramp('lower') - ramp('retreat')
CLOSE = ramp('close')


def adjust(arm, path, action, opened):
    """Only transform nominal commands. No object or contact ground truth."""
    if not 0 <= action < K:
        raise ValueError('unknown correction')
    if action == 0:
        return
    lift, gap, land, delay, duration = tuple(ACTIONS.values())[action]
    # Reconstruct the vertical tip path from the analytic solution in sim.control.
    yaw = path[0,0] - path[0,5]
    q1, q2, q3 = path[:,:3].T
    alpha = np.arctan2(.2845,.0535) - q2
    beta = np.arctan2(-.3425,.0775) - q2 - q3
    l1, l2 = np.hypot(.0535,.2845), np.hypot(.0775,.3425)
    r = .076 + l1*np.cos(alpha) + l2*np.cos(beta)
    z = .267 - TIP - .097 + l1*np.sin(alpha) + l2*np.sin(beta)
    dz = (DOWN*lift + PLACE*(lift+land)) * .001
    mask = dz != 0
    if mask.any():
        xyz = np.column_stack([r*np.cos(q1), Y[arm]+r*np.sin(q1), np.maximum(.0015,z+dz)])
        path[mask,:6] = ik(arm,xyz[mask],yaw)
    if not opened:
        pre = path[0,6]
        pinch = min(pre, path[END['close']-1,6] + gap*.0005)
        path[:,6:] = (pre+(pinch-pre)*(CLOSE-ramp('release', delay, duration)))[:,None]


def rollout(lib, seed, opened, difficulty, job):
    i, actions = job
    items = [sample(seed,i,s) for s in SIDES]
    # Ease in pose uncertainty only in training. Preserve sampled mass and friction.
    if difficulty != 1.:
        items = [replace(x,error=tuple(v*difficulty for v in x.error),
                         yaw_error=x.yaw_error*difficulty) for x in items]
    m,d,path = initial(items,opened)
    for j,(s,a) in enumerate(zip(SIDES,actions)):
        adjust(s,path[:,j*8:j*8+8],int(a),opened)
    if not np.isfinite(path).all() or not np.array_equal(path[0], d.ctrl):
        raise ValueError('invalid path or changed start state')
    rows = score_path(lib,seed,i,items,m,d,path)
    for r, a in zip(rows,actions):
        if r['outcome'] == 'unstable_simulation':
            raise RuntimeError(f'unstable simulation at {seed}/{i}')
        r['action'] = tuple(ACTIONS)[int(a)]
    return rows


@contextmanager
def simulator(workers):
    with TemporaryDirectory() as tmp:
        lib = compile_trace(tmp)
        with ProcessPoolExecutor(workers) as pool:
            def run(seed, actions, opened=False, difficulty=1.):
                actions = np.asarray(actions)
                if (actions.ndim != 1 or not actions.size or actions.size % 2
                        or actions.dtype.kind not in 'iu' or actions.min()<0 or actions.max()>=K
                        or not 0 <= difficulty <= 1):
                    raise ValueError('invalid actions or difficulty')
                fn = partial(rollout,lib,seed,opened,difficulty)
                jobs = enumerate(actions.reshape(-1,2))
                return [r for pair in pool.map(fn,jobs,chunksize=2) for r in pair]
            yield run
