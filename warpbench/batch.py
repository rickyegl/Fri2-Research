"""Capture one complete controller + physics + scoring step. Never read back inside a rollout."""
import time
from collections import defaultdict

import mujoco_warp as mjw
import numpy as np
import warp as wp

from sim.control import PHASES
from sim.scene import DT, LIMITS, SIDES, sample
from sim.trial import CYCLE, Score, contact_map, initial
from . import kernels as k

STEPS = round(CYCLE / DT)
PHASE = {'descend': 1, 'hold': 2, 'carry': 2, 'lower': 3, 'release': 3, 'rest': 4}
# Copy *compiled* parameters including mass-dependent weights and collision bounds.
FIELDS = ('qpos0 body_pos body_quat body_ipos body_iquat body_mass body_subtreemass '
          'body_inertia body_invweight0 dof_invweight0 geom_size geom_aabb geom_rbound '
          'geom_pos geom_quat geom_friction site_pos actuator_acc0').split()
NO_HIT = 2147483647


def layout(items):
    return tuple({'fold': 'box', 'cup': 'dish'}.get(x.kind, x.kind) for x in items)


def groups(seed, worlds):
    out = defaultdict(list)
    for i in range(worlds):
        out[layout([sample(seed, i, s) for s in SIDES])].append(i)
    return dict(out)


def setup(device):
    wp.init()
    wp.set_device(device)
    dev = wp.get_device()
    if device != 'cpu' and (not dev.is_cuda or not wp.is_conditional_graph_supported()):
        raise RuntimeError('CUDA with conditional graphs required. No CPU fallback.')
    return dev


def array(x, dtype=wp.float32):
    return wp.array(np.ascontiguousarray(x), dtype=dtype)


class Batch:
    def __init__(self, seed, indices, opened=False, worlds=None):
        self.seed, self.indices = seed, list(indices)
        self.items = [[sample(seed, i, s) for s in SIDES] for i in indices]
        size = len(indices)
        self.n = n = size if worlds is None else worlds
        if not size or n < size or len(set(map(layout, self.items))) != 1:
            raise ValueError('require one nonempty, compatible geometry group')
        models, data, paths = zip(*(initial(xs, opened) for xs in self.items))
        self.template = m = models[0]
        if (m.nq, m.nv, m.nu) != (30, 28, 16):
            raise ValueError('unexpected state layout')
        for other in models:
            for name in ('geom_type', 'geom_bodyid', 'jnt_qposadr', 'jnt_dofadr'):
                if not np.array_equal(getattr(m, name), getattr(other, name)):
                    raise ValueError('incompatible ' + name)
        self.model = a = mjw.put_model(m, batch_sizes={name: size for name in FIELDS})
        # The float32 backend clamps the XML tolerance when converting the model.
        if not np.allclose(a.opt.tolerance.numpy(), 1e-6, rtol=1e-5, atol=0) or a.opt.iterations != 40:
            raise RuntimeError('unexpected Warp convergence configuration')
        for name in FIELDS:
            dst = getattr(a, name)
            src = np.stack([getattr(x, name) for x in models]).astype(np.float32)
            dst.assign(src.reshape((size, m.ngeom, 2, 3)) if name == 'geom_aabb' else src)
        a.stat.meaninertia = array([x.stat.meaninertia for x in models])
        self.d = d = mjw.make_data(m, nworld=n, nconmax=64, njmax=256)
        self.q0 = array(np.stack([x.qpos for x in data])[np.arange(n) % size])
        self.path = array(np.stack(paths, axis=1).astype(np.float32))
        self.targets = array([[(*x.goal, x.size[2]/2) for x in xs] for xs in self.items])
        self.bounds = array(LIMITS)
        self.bodies = array([m.body(s+'item').id for s in SIDES], int)
        self.phases = array([PHASE.get(p, 0) for p, sec in PHASES for _ in range(round(sec/DT))], int)
        self.lookup = array(contact_map(m), int)
        self.index = wp.zeros(1, dtype=int)
        self.flags = wp.zeros((n, 2), dtype=int)
        self.collision = wp.empty((n, 2), dtype=int)
        self.counts = wp.zeros((n, 2, 7), dtype=int)
        self.stats = wp.empty((n, 2, 5), dtype=float)
        self.reset()
        self.step()  # materialize lazy kernels before capture
        with wp.ScopedCapture() as capture:
            self.step()
        self.graph = capture.graph
        self.reset()

    def reset(self):
        mjw.reset_data(self.model, self.d)
        wp.copy(self.d.qpos, self.q0)
        self.index.zero_()
        self.counts.zero_()
        self.flags.zero_()
        self.collision.fill_(NO_HIT)
        self.stats.assign(np.tile(np.array([0, 10, 10, 0, 0], np.float32), (self.n, 2, 1)))

    def step(self):
        d = self.d
        wp.launch(k.command, (self.n, 16), inputs=[self.index, self.path, d.ctrl])
        mjw.step(self.model, d)
        wp.launch(k.contacts, d.naconmax, inputs=[d.nacon, d.contact.worldid, d.contact.geom,
                  d.contact.type, self.lookup, self.flags, self.collision])
        wp.launch(k.measure, (self.n, 2), inputs=[self.index, self.phases, self.bounds, self.bodies,
                  self.targets, self.flags, d.xpos, d.xmat, d.qpos, d.qvel, self.counts, self.stats])
        wp.launch(k.advance, 1, inputs=[self.index])

    def run(self):
        self.reset()
        wp.synchronize_device()
        start = time.perf_counter()
        for _ in range(STEPS):
            wp.capture_launch(self.graph)
        wp.synchronize_device()
        elapsed = time.perf_counter() - start
        if self.index.numpy()[0] != STEPS or not np.allclose(self.d.time.numpy(), CYCLE, atol=0.0003):
            raise RuntimeError('incomplete physics rollout')
        if np.any(self.d.overflow.numpy()) or np.any(self.counts.numpy()[:, :, 6]):
            raise RuntimeError('overflow or unstable world, reject entire batch')
        return elapsed

    def rows(self):
        m = self.template
        counts, stats = self.counts.numpy(), self.stats.numpy()
        hit = self.collision.numpy()
        q = self.d.qpos.numpy()
        for w in range(self.n):
            h = w % len(self.indices)
            for j, s in enumerate(SIDES):
                early, frames, both, missing, dropped, stable, bad = map(int, counts[w, j])
                peak, low, gap, speed, excursion = map(float, stats[w, j])
                pair = ''
                if hit[w, j] != NO_HIT:
                    pair = '/'.join(m.geom(g).name or m.body(m.geom_bodyid[g]).name
                                    for g in divmod(int(hit[w, j]), m.ngeom))
                score = Score(rise=peak, hold_min=low, frames=frames, both=both,
                              stable=stable, collision=pair, min_gap=gap, early_touch=bool(early),
                              unsupported=missing, dropped=bool(dropped), peak_speed=speed,
                              peak_joint_excursion=excursion, bad=bool(bad))
                start = 16 + j * 7
                yield score.result(s, self.items[h][j], self.indices[h], self.seed, q[w, start:start+3])
