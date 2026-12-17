"""Pure k05 checks. No simulation or image acquisition."""

import unittest

import numpy as np

from sim import feed_brake as brake


class BrakeTest(unittest.TestCase):
    def test_latched(self):
        speeds = np.r_[0.15, brake.schedule("lost silhouette", "unload", "B", 0.0, 0.15)]
        self.assertEqual(len(speeds), 1251)
        self.assertTrue((np.diff(speeds) <= 0).all())
        self.assertTrue((speeds[250:] == 0).all())
        self.assertLessEqual(abs(np.diff(speeds)).max() / 0.002, 0.5625)
        self.assertAlmostEqual(speeds[1:].sum() * 0.002, 0.03735)

    def test_wrong_context(self):
        for i, bad in enumerate(("solver", "arm", "C", 0.01, 0.151)):
            args = ["lost silhouette", "unload", "B", 0.0, 0.15]
            args[i] = bad
            with self.assertRaises(ValueError):
                brake.schedule(*args)
        for speed in (0.0, -0.1, np.nan, np.inf):
            with self.assertRaises(ValueError):
                brake.schedule("lost silhouette", "unload", "B", 0.0, speed)

    def test_single_step(self):
        self.assertEqual([brake.unsupported(v, 0) for v in (1.03, 0, 4.04)], [False, True, False])
        self.assertFalse(brake.unsupported(0, 1.76))
        self.assertFalse(brake.unsupported(0.04, 0.06))
        with self.assertRaises(ValueError):
            brake.unsupported(np.nan, 1)
        self.assertEqual(brake.schedule("low deck load", "unload", "B", 0, 0.15)[-1], 0)

    def test_slope(self):
        for ease in (0.8, 1.2):
            for facet in (0.05, 0.1):
                z, chord, slope, _ = brake.transition(1.31 + ease, ease, facet)
                self.assertAlmostEqual(chord, z)
                self.assertAlmostEqual(2 * z + slope * (5 - 2 * ease), -0.38)
        z, chord, _, pitch = brake.transition(1.7475)
        self.assertLess(chord, z)
        self.assertAlmostEqual(brake.projected_edge(pitch), 0.000407142857)
        self.assertEqual(brake.projected_edge(0), 0)
        with self.assertRaises(ValueError):
            brake.transition(np.nan)
        with self.assertRaises(ValueError):
            brake.projected_edge(np.inf)
