"""Geometry, projection, matched inputs and contact checks."""
import tempfile
import unittest
import numpy as np
from .shapes import PROFILES, scenario, model
from .depth import scan, fit, cloud, MODES, HEIGHT, BASE, X
from .bench import case, MODES as RUNS
from warpbench.native import compile_trace


class PlateTests(unittest.TestCase):
    def test_physical_and_visible_shape(self):
        for i,p in enumerate(PROFILES):
            items,j = scenario(p,3,i)
            m = model(items,j,p)
            body = m.body(('L','R')[j]+'item')
            self.assertAlmostEqual(body.mass[0],items[j].kg,places=6)
            self.assertEqual(m.neq,0)
            np.testing.assert_array_equal(m.geom_group==5,m.geom_bodyid==body.id)
            rays = scan(m,j,'720p')
            self.assertLess(abs(HEIGHT-rays[:,2].min()-p.height/1000),.001)
            # Far edges can reveal vertical sides below the well. Check the central disk.
            u,v,z = rays.T
            xy = np.column_stack((v,u))*z[:,None]/MODES["720p"][2]+[X,-BASE/2]
            center = np.linalg.norm(xy-items[j].xy,axis=1)<.035
            self.assertTrue(center.any())
            np.testing.assert_allclose(HEIGHT-z[center],p.sections[0][1]/1000,atol=1e-6)
            a = fit(cloud(rays,'720p',3,i))
            self.assertLess(abs(a.diameter-items[j].size[0]),.005)
            self.assertLess(abs(a.height-items[j].size[2]),.006)
            self.assertLess(np.linalg.norm(a.xy-items[j].xy),.005)

    def test_sampling_and_missing_data(self):
        self.assertEqual(MODES['1080p'][2],MODES['2K'][2])
        self.assertAlmostEqual(HEIGHT**2/(BASE*MODES['1080p'][2]),.005,places=5)
        self.assertIsNone(fit(np.empty((0,3))))
        p = PROFILES[-1]
        items,j = scenario(p,4,1)
        m = model(items,j,p)
        rays = scan(m,j,'1080p')
        clean = cloud(rays,'1080p',4,1)
        np.testing.assert_array_equal(clean,cloud(rays,'1080p',4,1))
        degraded = cloud(rays,'1080p',4,1,True)
        self.assertLess(len(degraded),len(clean))
        self.assertLess(fit(degraded).diameter,fit(clean).diameter)

    def test_actual_transfer_and_controls(self):
        with tempfile.TemporaryDirectory() as tmp:
            lib = compile_trace(tmp)
            for i in (0,1):
                rows = case((PROFILES[1],i),lib,981207)
                self.assertEqual(tuple(r['mode'] for r in rows),RUNS)
                self.assertEqual(rows[0]['outcome'],'success')
                for r in rows:
                    if r['mode'].endswith('open'):
                        self.assertFalse(r['lift'])
                        self.assertNotEqual(r['outcome'],'success')
                    if r['outcome']=='success':
                        self.assertGreaterEqual(r['four_pad'],.9)
