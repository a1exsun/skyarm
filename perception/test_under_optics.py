"""Synthetic projection and obstruction tests without plant or images."""

import unittest

import numpy as np

from perception import under_optics as lens


class UnderTest(unittest.TestCase):
    def test_plane(self):
        p = lens.projection(np.array([0.3, 0, 0.223]), np.eye(3), np.array([[0, 0, 0.2]]), np.array([[1, 1, 0.25]]))
        self.assertGreater(p["margin_px"], 0)
        self.assertGreater(p["bar_px"], 3)
        self.assertGreater(p["belt_entry_mm"], 0)
        self.assertGreater(p["arm_gap_mm"], 0)
        with self.assertRaises(ValueError):
            lens.projection(np.array([0.3, 0, 0.1]), np.eye(3), None, None)

    def test_blocked(self):
        lo, hi = lens.bounds(
            np.array([[0.30, -0.425, 0.02]]),
            np.array([[[0, -1, 0], [1, 0, 0], [0, 0, 1]]]),
            np.array([[0, 0, 0, 0.04, 0.01, 0.03]]),
        )
        np.testing.assert_allclose(hi - lo, [[0.02, 0.08, 0.06]])
        self.assertLess(lens.gap(lo, hi, lens.SUPPORT), 0)
        self.assertLess(lens.projection(np.array([0.3, 0, 0.225]), np.eye(3), lo, hi)["arm_gap_mm"], 0)
