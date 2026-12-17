"""Synthetic geometry, no engine or archive."""

import unittest

import numpy as np

from sim import nero_soft_grip_faces as faces


class TriangleTest(unittest.TestCase):
    def setUp(self):
        self.t = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])

    def test_edge_and_vertex(self):
        p = np.array([[0.8, 0.8, 0.1], [1.1, -0.1, 0.1]])
        d, w, affine = faces.closest(np.stack([self.t, self.t]), p)
        np.testing.assert_allclose(w, [[0.0, 0.5, 0.5], [0.0, 1.0, 0.0]])
        np.testing.assert_allclose(d**2, [0.19, 0.03])
        self.assertTrue((affine.min(1) < 0).all())

    def test_crossed_edges(self):
        b = np.array([[0.6, -1, 0.2], [0.6, 1, 0.2], [2, 1, 0.2]])
        d, p, q = faces.separation(self.t, b)
        self.assertAlmostEqual(d, 0.2)
        np.testing.assert_allclose(q - p, [0.0, 0.0, 0.2], atol=1e-12)
        with self.assertRaises(ValueError):
            faces.separation(self.t, b - [0.0, 0.0, 0.2])

    def test_degenerate(self):
        with self.assertRaises(ValueError):
            faces.closest(np.zeros((1, 3, 3)), np.zeros((1, 3)))
