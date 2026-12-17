"""Algebraic checks, no model creation or step."""

import unittest

import numpy as np

from sim import nero_soft_grip_roll as roll


class RollTest(unittest.TestCase):
    def test_closed(self):
        p, f = roll.skin()
        edges = [(i, j) for t in f for i, j in zip(t, np.roll(t, 1), strict=True)]
        self.assertEqual(len(edges), len(set(edges)))
        self.assertEqual(set(edges), {(j, i) for i, j in edges})
        self.assertEqual(len(p) - len(edges) // 2 + len(f), 2)
        a, b, c = p[f].transpose(1, 0, 2)
        self.assertTrue(((np.cross(b - a, c - a) * a).sum(1) > 0).all())

    def test_clearance(self):
        points, _ = roll.skin()
        half = points.max(0)
        np.testing.assert_allclose(half - roll.FILM - [2 * roll.H + roll.R, roll.R, roll.R], [0.009, 0.011, 0.007])
        self.assertGreater(roll.H, 2 * roll.R)
        self.assertLess(roll.H - 0.011, 2 * roll.R)

    def test_inertia(self):
        mass, inertia = roll.sections()
        x = np.arange(-2, 3) * roll.H
        self.assertTrue((mass > 0).all())
        self.assertAlmostEqual(mass.sum(), 0.220)
        self.assertAlmostEqual(mass @ x, 0)
        self.assertAlmostEqual(inertia[:, 0].sum(), 0.220 * 0.030**2 * (0.875 / 2 + 0.125 * 2 / 5))
        self.assertAlmostEqual(
            inertia[:, 1].sum() + mass @ (x * x),
            0.220
            * (0.875 * (0.28**2 / 12 + 0.03**2 / 4) + 0.125 * (0.14**2 + 2 * 0.14 * 0.03 * 3 / 8 + 2 * 0.03**2 / 5)),
        )

    def test_no_twist_without_crossing(self):
        self.assertTrue((np.linalg.eigvalsh(roll.stiffness()) > 0).all())
        rows = [np.r_[d, np.cross(b, d)] for i, j, _, b, d in roll.links() if i == j]
        self.assertEqual(np.linalg.matrix_rank(rows), 3)
        self.assertTrue(np.all(np.array(rows)[:, 3] == 0))

    def test_outside(self):
        t = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
        self.assertAlmostEqual(roll.triangle_distance(t, np.array([1.0, 1.0, 0.0])), np.sqrt(0.5))
