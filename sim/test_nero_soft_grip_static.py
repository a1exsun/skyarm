"""Synthetic topology checks without collision queries."""

import unittest

import numpy as np

from sim import nero_soft_grip_static as static


class SplitTest(unittest.TestCase):
    def test_split(self):
        t = np.array([[1.0, 2.0, 3.0], [4.0, 2.0, -1.0], [2.0, 5.0, 1.0]])
        v, f = static.partition(t, True)
        self.assertEqual(len(v), 6)
        a, b, c = v[f].transpose(1, 0, 2)
        np.testing.assert_allclose(np.cross(b - a, c - a), np.tile(np.cross(t[1] - t[0], t[2] - t[0]) / 4, (4, 1)))
        np.testing.assert_array_equal(np.bincount(f.ravel()), [1, 1, 1, 3, 3, 3])

    def test_original(self):
        t = np.eye(3)
        v, f = static.partition(t, False)
        np.testing.assert_array_equal(v[f[0]], t)
