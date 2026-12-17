import unittest

import numpy as np

from perception import drum_calibration as d


class Calibration(unittest.TestCase):
    def test_axis(self):
        for angle in (*d.ANGLES, 180):
            eye, forward, up = d.camera(angle)
            np.testing.assert_allclose(eye + forward * (d.DIST + d.R), 0, atol=1e-12)
            np.testing.assert_allclose(np.cross(forward, up), [0, 0, 1], atol=1e-12)
            self.assertAlmostEqual(np.linalg.norm(eye), 1.13)

    def test_perspective(self):
        uv = np.array([[0, 0], [0.01, 0], [0, 0.01]])
        xy, front = d.project(0, 1600, uv)
        self.assertTrue(front.all())
        self.assertAlmostEqual(xy[1, 0] - xy[0, 0], 16 / 1.1)
        self.assertLess(xy[2, 1], 800)
        self.assertFalse(d.project(180, 1600, uv)[1].any())

    def test_clip_and_back_are_distinct(self):
        self.assertEqual(d.outline(0, 4096, -0.035, 0.035, 0.035), (False, False))
        self.assertEqual(d.outline(60, 4096, -0.035, 0.035, 0.035), (False, True))
        self.assertEqual(d.outline(0, 4096, -0.035, 0.035, 0.25), (True, False))

    def test_module_pixel_counts(self):
        texel = (121 + 10 * d.v.ROW + 5) * 512 + 111 + 10 * d.v.COL + 5
        measured = d.metrics(0, 1600, texel.reshape(29, 29))
        self.assertEqual(measured["core_hit"], 441)
        self.assertEqual(measured["quiet_hit"], 400)
        self.assertEqual(measured["core_min_area"], 1)
        texel[100] = -1
        self.assertEqual(d.metrics(0, 1600, texel.reshape(29, 29))["quiet_min_rows"], 0)

    def test_off_axis_round_trip(self):
        uv = np.array([[-0.015, -0.005], [0.008, 0.011]])
        for angle in (-20, 0, 40):
            eye, forward, up = d.camera(angle)
            xy, front = d.project(angle, 4096, uv)
            self.assertTrue(front.all())
            offsets = (xy - 800) / 4096
            rays = forward + offsets[:, :1] * [0, 0, 1] - offsets[:, 1:] * up
            _, actual = d.m.cylinder(eye, rays, d.R, d.HALF)
            np.testing.assert_allclose(actual, uv, atol=1e-11)
