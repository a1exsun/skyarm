"""Synthetic projections and reversed contact order. No archives required."""

import unittest

import numpy as np

from sim import feed_slope_score as score


class Readback(unittest.TestCase):
    def test_grazing(self):
        center = np.array([0.0, 0.0, 0.03])
        q = np.array([np.cos(0.025), 0.0, np.sin(0.025), 0.0])
        rays = np.array([[0.0291, -0.275, 0.008], [0.0291, -0.275, 0.016]])
        np.testing.assert_allclose([score.intersect(o, center, q) for o in rays], [0.555, 0.245])
        level = np.array([1.0, 0.0, 0.0, 0.0])
        np.testing.assert_allclose([score.intersect(o, center, level) for o in rays], [0.245, 0.245])

    def test_load(self):
        t = dict(
            t=np.arange(3),
            contact_step=np.array([0, 2]),
            contact_geom=np.array([[0, 1], [1, 0]]),
            contact_frame=np.zeros((2, 9)),
            contact_force=np.zeros((2, 6)),
            contact_pos=np.zeros((2, 3)),
        )
        t["contact_frame"][:, 2] = [1.0, -1.0]
        t["contact_force"][:, 0] = [1.0, 4.0]
        normal, z, other, _ = score.support(t, np.array(["grade_B_3", "feed_000"]))
        np.testing.assert_array_equal(normal, [1.0, 0.0, 4.0])
        np.testing.assert_array_equal(z, normal)
        self.assertEqual(other, 0)
