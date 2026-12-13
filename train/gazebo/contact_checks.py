"""Tests for support experiments and the opt-in rounded-object policy."""
from dataclasses import replace
import unittest

import mujoco as mj
import numpy as np

from .assets import CACHE
from .contact_audit import BOTTLE, HARD, footprint, scene, support_variant, variants
from .lateral_checks import box
from .round_bench import combine, VESSELS
from .selection import ROUND_MODELS, SIDE_MODELS
from .side_bench import round_options
from .side_policy import choose_transfer
from .world import load


class PolicyTests(unittest.TestCase):
    def test_opt_in(self):
        self.assertTrue(VESSELS < ROUND_MODELS)
        self.assertFalse(SIDE_MODELS & ROUND_MODELS)
        for name in ROUND_MODELS:
            ref = object()
            obj = replace(box(0),name=name)
            self.assertIs(choose_transfer(None,obj,None,0,ref)[0],ref)

    def test_sphere_from_partial_cap(self):
        obj = replace(box(0),name='ycb_053_mini_soccer_ball')
        a = np.linspace(.25,2.3,40)
        xyz = np.column_stack((.4+.04*np.cos(a),.28+.04*np.sin(a),
                               np.full(len(a),.063+np.sqrt(.063**2-.04**2))))
        paths = list(round_options(obj,xyz,0))
        self.assertEqual(len(paths),6)
        for _,_,build in paths:
            np.testing.assert_allclose(build.args[0].xy,obj.xy,atol=1.e-9)

    def test_label_selection_counts_losses(self):
        row = dict(name='ycb_025_mug',scene=0,outcome='success',collision='',selected='old',lift=1)
        failed = dict(row,outcome='rejected',selected='rejected',lift=0)
        self.assertEqual(combine([row],[failed],VESSELS)[0]['outcome'],'rejected')
        with self.assertRaises(ValueError):
            combine([row],[],VESSELS)

    def test_factorial(self):
        self.assertEqual(list(variants(BOTTLE)),[(0,0),(1,0),(0,1),(1,1)])
        self.assertEqual(list(variants(HARD[0])),[(0,0),(1,0)])


@unittest.skipUnless((CACHE/'assets.json').exists(),'run train.gazebo.assets first')
class ContactTests(unittest.TestCase):
    def test_support_is_bounded_and_nonmutating(self):
        original = load(BOTTLE)
        before = np.vstack(original[3])
        changed = support_variant(original)
        for k in range(3):
            self.assertIs(original[k],changed[k])
        np.testing.assert_array_equal(before,np.vstack(original[3]))
        after = np.vstack(changed[3])
        np.testing.assert_array_equal(before[:,:2],after[:,:2])
        delta = before[:,2]-after[:,2]
        self.assertTrue(np.all((delta>=0)&(delta<=.004)))
        self.assertEqual(np.count_nonzero(delta),13)
        self.assertLess(footprint(original)[2]['margin_mm'],0)
        self.assertGreater(footprint(original)[3]['margin_mm'],0)
        with self.assertRaises(ValueError):
            support_variant(load(HARD[0]))

    def test_legacy_is_isolated(self):
        _,a = scene(HARD[0],0,0,0)
        _,b = scene(HARD[0],0,1,0)
        self.assertEqual(a.opt.disableflags ^ b.opt.disableflags,
                         int(mj.mjtDisableBit.mjDSBL_NATIVECCD))
        np.testing.assert_array_equal(a.geom_friction,b.geom_friction)
        np.testing.assert_array_equal(a.body_inertia,b.body_inertia)
