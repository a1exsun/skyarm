"""Algebraic impulse and finite contact controls. No engine calls."""

import unittest

import numpy as np

from sim import nero_soft_grip_impulse as check


class ImpulseTest(unittest.TestCase):
    def test_unloaded_and_reverse(self):
        n = np.array([0.0, 0.0, 1.0])
        w = np.zeros(6)
        self.assertEqual(check.classify(-n, n, w), "reverse_zero")
        w[0] = 1e-20
        self.assertEqual(check.classify(-n, n, w), "reverse_loaded")
        self.assertEqual(check.classify(n, n, w), "forward_loaded")
        w[0] = np.nan
        self.assertEqual(check.classify(n, n, w), "invalid")

    def test_projection(self):
        t = np.array([[-0.01, -0.01, 0], [0.01, -0.01, 0], [0, 0.01, 0]])
        a = np.array([-0.05, 0.0, -0.030505])
        b = a + [0.1, 0, 0]
        gap, n = check.nearest(t, a, b)
        self.assertAlmostEqual(gap, 5e-6)
        np.testing.assert_allclose(n, [0, 0, 1], atol=1e-12)
        self.assertGreater(check.nearest(t, a, a + [0.01, 0, 0])[0], 0.001)
        self.assertEqual(check.nearest(t, np.array([0.0, 0.0, -0.02]), np.array([0.0, 0.0, 0.02]))[0], -0.0305)

    def test_reactions(self):
        v = np.zeros(39)
        v[2] = 1
        v[11] = -1
        v[12] = 5
        np.testing.assert_array_equal(check.totals(v, np.ones(8)), [[0, 0, 1], [0, 0, -1]])
