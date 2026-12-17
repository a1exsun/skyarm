"""Synthetic curtain geometry. No plant or camera."""

import unittest

import numpy as np

from sim import nero_round as drum


def synthetic():
    x = drum.feed_sense.LONG_X + 0.01
    s, c = np.sin(0.09), np.cos(0.09)
    chord = np.sqrt(0.03**2 - 0.025**2)
    low = np.maximum((-chord - c * x) / s, (-0.21 + s * x) / c) - 0.08
    high = np.minimum((chord - c * x) / s, (0.21 + s * x) / c) - 0.08
    return np.where(low <= high, np.array([0.359 + low, 0.359 - high]), -1.0)


class TestDrum(unittest.TestCase):
    def test_rotated(self):
        center, angle = drum.estimate(synthetic())
        np.testing.assert_allclose(center, [-0.01, -0.08], atol=1e-10)
        self.assertAlmostEqual(angle, 0.09)

    def test_refuse(self):
        for bad in (-1.0, np.nan, 0.74, 0.58, -0.001):
            d = synthetic()
            d[:, np.argmin(abs(drum.feed_sense.LONG_X + 0.01))] = bad
            with self.assertRaises(ValueError):
                drum.estimate(d)

    def test_short(self):
        d = synthetic()
        d[d >= 0] += 0.01
        with self.assertRaises(ValueError):
            drum.estimate(d)

    def test_support(self):
        extent = drum.footprint(0.09)
        self.assertTrue(np.all(extent < [0.18 - 0.11, 0.27 - 0.035]))
        self.assertGreater(extent[0], 0.15 - 0.11)
        self.assertGreater(extent[1], 0.27 - 0.08)
