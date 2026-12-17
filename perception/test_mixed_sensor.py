"""Small analytic controls, no dataset or graphics context."""

import unittest

import numpy as np

from perception import mixed_sensor as ms


class MixedSensor(unittest.TestCase):
    def test_rotating_drum_and_opposite_wall(self):
        origin = np.array([0.0, 1.0, 0.0])
        rays = np.array([[0.0, -1.0, 0.0]])
        for roll in (0.0, 0.6, np.pi):
            rot = ms.rotation(np.array([np.cos(roll / 2), 0.0, 0.0, np.sin(roll / 2)]))
            z, uv = ms.cylinder(origin @ rot.T, rays @ rot.T, 0.03, 0.21)
            self.assertAlmostEqual(z[0], 0.97)
            self.assertAlmostEqual(abs(uv[0, 1]), roll * 0.03)
            self.assertEqual(bool(abs(uv[0, 1]) < ms.SIDE / 2), roll < 1.0)
        with self.assertRaises(ValueError):
            ms.cylinder(origin, rays, 0.01, 0.21)

    def test_cap_hides_side(self):
        depth, uv = ms.cylinder(np.array([0.0, 0.0, 1.0]), np.array([[0.0, 0.0, -1.0]]), 0.03, 0.21)
        self.assertAlmostEqual(depth[0], 0.79)
        self.assertTrue(np.isinf(uv).all())

    def test_barycentric_material_point_follows_skin(self):
        tri = np.array([[-0.03, -0.03, -1], [0.03, -0.03, -1], [0, 0.03, -1.0]])
        material = tri[:, :2].copy()
        weights = np.array([0.25, 0.25, 0.5])
        for dz in (0.0, 0.08):
            tri[2, 2] = -1 + dz
            point = weights @ tri
            ray = point / -point[2]
            z, uv = ms.intersection(tri, ray, material)
            self.assertAlmostEqual(z, 1 - dz / 2)
            np.testing.assert_allclose(uv, weights @ material, atol=1e-12)

    def test_no_credit_for_conflict_or_neighbor(self):
        a, b = ms.CODES["box"], ms.CODES["letter"]
        both = ms.score({"texts": [a, b]}, "box")
        self.assertTrue(both["conflict"] and both["hit"])
        self.assertFalse(both["exclusive"])
        self.assertTrue(ms.score({"texts": [b]}, "box")["neighbor_only"])
        self.assertEqual(ms.score({"texts": ["bad"]}, "box")["unknown"], ["bad"])

    def test_off_axis_arc_and_cap_miss(self):
        # Sample a point 30 degrees around the barrel. Projected chord and material length differ.
        origin = np.array([0.0, 1.0, 0.0])
        point = 0.03 * np.array([0.5, np.sqrt(0.75), 0.0])
        rays = np.array([point - origin, [0.5, -1.0, 0.0]])
        depth, uv = ms.cylinder(origin, rays, 0.03, 0.21)
        self.assertAlmostEqual(depth[0], 1.0)
        self.assertAlmostEqual(uv[0, 1], 0.03 * np.pi / 6)
        self.assertTrue(np.isinf(depth[1]))

    def test_oblique_triangle_rejects_behind_and_outside(self):
        tri = np.array([[-1.0, -1.0, -2.0], [1.0, -1.0, -1.0], [0.0, 1.0, -1.0]])
        rays = np.array([[0.0, 0.0, -1.0], [0.0, 0.0, 1.0], [2.0, 2.0, -1.0]])
        depth, uv = ms.intersection(tri, rays, np.eye(3))
        self.assertAlmostEqual(depth[0], 1.25)
        self.assertTrue(np.isinf(depth[1:]).all())
        np.testing.assert_allclose(uv[0], [0.25, 0.25, 0.5])
