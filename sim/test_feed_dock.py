"""Synthetic measurements only."""

import unittest

import numpy as np

from sim import feed_dock as d


def scan(x):
    rays = np.full(d.SHAPE, 0.555)
    rays[2, abs(d.GRID - x) <= 0.03] = 0.245
    return rays


class Dock(unittest.TestCase):
    def test_endpoints(self):
        for lane in "ABCDQ":
            x, z = 1.31, 0.0
            for a, b, length, angle in d.spans(lane):
                dx, dz = length / 2 * np.array([np.cos(angle), np.sin(angle)])
                np.testing.assert_allclose([a - dx, b - dz], [x, z], atol=1e-12)
                x, z = a + dx, b + dz
            self.assertAlmostEqual(x, d.ENTRY - 0.006)
            self.assertAlmostEqual(z, d.tail.level(lane))
        self.assertLessEqual(np.diff(d.GRID).max(), 0.02500001)

    def test_commands(self):
        self.assertEqual(d.schedule("empty", 2999), (0.6, 0.0))
        self.assertAlmostEqual(sum(d.schedule("seam", i)[1] for i in range(3500)) * 0.002, 0.716, delta=0.00016)

    def test_crossing(self):
        gate = d.Crossing()
        for step in range(0, 3500, 10):
            x = min(7.416, 6.70 + step * 0.0003)
            state = gate.check(step, np.zeros(30), scan(x), 0.15 if x < 7.416 else 0.0)
        self.assertEqual(state, "clear")

    def test_veto(self):
        for bad in (-1.0, np.nan, 0.6, 0.22):
            rays = scan(6.70)
            rays[0, 0, 0] = bad
            with self.assertRaises(ValueError):
                d.Crossing().check(0, np.zeros(30), rays, 0.0)
        for i in (0, 1, 2, 3):
            enc = np.zeros(30)
            enc[i] = 0.1
            with self.assertRaises(ValueError):
                d.Crossing().check(0, enc, scan(6.70), 0.0)
        with self.assertRaises(ValueError):
            d.Crossing().check(10, np.zeros(30), scan(6.70), 0.0)
        with self.assertRaises(ValueError):
            d.Crossing().check(0, np.zeros(30), scan(7.416), 0.0)
