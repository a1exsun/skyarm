import unittest

import numpy as np

from perception import unwrap as u


class UnwrapTests(unittest.TestCase):
    def test_fit_from_partial_arc(self):
        axis = u.unit(np.array([1.0, 0.7, -0.12]))
        t, angle = np.meshgrid(np.linspace(-130, 130, 37), np.linspace(-1.3, 1.3, 25))
        centre = np.array([-46.0, 125.0, 84.0])
        normal = np.column_stack([np.cos(angle.ravel()), np.sin(angle.ravel())]) @ u.basis(axis)
        points = centre + t.reshape(-1, 1) * axis + normal * 42
        points[:, 2] = np.round(points[:, 2])
        reason, stats, _ = u.fit(points)
        self.assertEqual(reason, "accepted")
        self.assertAlmostEqual(stats["radius"], 42, delta=0.3)
        self.assertGreater(abs(stats["axis"] @ axis), 0.999)
        self.assertLess(stats["rms"], 0.5)
        points[:, 2] = 0
        self.assertEqual(u.fit(points)[0], "flat")

    def test_non_cylinder_and_sliver(self):
        x, y = np.meshgrid(np.arange(50), np.arange(20))
        p = np.column_stack([x.ravel() * 6, y.ravel() * 4, (abs(y - 9) * 3).ravel()])
        self.assertEqual(u.fit(p)[0], "residual")
        self.assertEqual(u.fit(p[:50])[0], "small")

    def test_visibility(self):
        p = np.array([[0.0, 0.0, 100.0], [0.0, 0.0, 100.0], [0.0, 0.0, 100.0], [0.0, 0.0, 115.0]])
        normals = np.array([[0.0, 0.0, 1.0], [0.0, 0.0, -1.0], [0.0, 0.995, 0.1], [0.0, 0.0, 1.0]])
        depth = np.full((1600, 1600), 1000, np.uint16)
        axis = np.array([1.0, 0.0, 0.0])
        native, scales = u.sample(p, normals, axis, depth, False)
        self.assertEqual(native[0], 800 * 1600 + 800)
        np.testing.assert_allclose(scales, [1.6, 0, 0, 0])
        depth.fill(0)
        self.assertFalse(u.sample(p, normals, axis, depth, False)[1].any())

    def test_oblique_and_holes(self):
        theta = np.radians(42)
        forward = np.array([[0.0, np.cos(theta), -np.sin(theta)]])
        point = [0, -950, 900] + forward * 1200
        depth = np.full((1600, 1600), 1200, np.uint16)
        index, scale = u.sample(point, -forward, np.array([1.0, 0.0, 0.0]), depth, True)
        self.assertAlmostEqual(scale[0], 1600 / 1200)
        self.assertLessEqual(abs(index[0] // 1600 - 800), 1)
        corners = [[2, 2], [8, 2], [8, 9], [2, 9]]
        source = np.zeros((10, 10), int)
        self.assertTrue(u.complete(corners, source))
        source[5, 5] = -1
        self.assertFalse(u.complete(corners, source))

    def test_strip_is_native_or_missing(self):
        # No side returns. A constant depth plane agrees only near the apex.
        mono = np.full((1600, 1600), 49, np.uint8)
        depth = np.full_like(mono, 1000, dtype=np.uint16)
        model = (np.array([0.0, 0.0, 80.0]), np.array([1.0, 0.0, 0.0]), 20.0, -50.0, 50.0)
        strip, src = u.flatten(model, mono, depth, mono, np.zeros_like(depth))
        valid = src >= 0
        self.assertTrue(valid.any() and (~valid).any())
        self.assertLess(src.max(), mono.size)
        np.testing.assert_array_equal(strip[valid], mono.ravel()[src[valid]])
        self.assertTrue(np.all(strip[~valid] == 127))
