"""Synthetic public curtains, no simulator."""

import unittest

import numpy as np

from sim import feed_sense as sense


def sample(center, y=0.0):
    d = np.full((2, len(sense.X)), -1.0)
    mask = np.abs(sense.X - center) < 0.031
    d[0, mask] = sense.Y + y - 0.03
    d[1, mask] = sense.Y - y - 0.03
    return d


class Arrival(unittest.TestCase):
    def test_edge_and_latch(self):
        for y in (-0.319, 0, 0.319):
            gate = sense.StopGate()
            for center in np.arange(-0.1, 0.01, 0.003):
                state = gate.update(sample(center, y))
            self.assertEqual(state, "stopped")
            self.assertEqual(gate.update(sample(-0.1)), "stopped")

    def test_timeout(self):
        gate = sense.StopGate()
        for _ in range(600):
            self.assertEqual(gate.update(sample(-1)), "waiting")
        self.assertEqual(gate.update(sample(-1)), "timeout")

    def test_occlusion(self):
        half = sample(-0.10)
        half[0, :] = -1
        bad = sample(-0.1)
        bad[:, 90] = 0.1
        for data, result in (
            (half, "occluded"),
            (bad, "ambiguous"),
            (sample(0), "untracked"),
            (np.full((2, 161), np.nan), "invalid"),
            (np.ones((2, 2)), "invalid"),
        ):
            self.assertEqual(sense.StopGate().update(data), result)
        gate = sense.StopGate()
        gate.update(sample(-0.1))
        self.assertEqual(gate.update(sample(-0.04)), "jump")
        gate = sense.StopGate()
        gate.update(sample(-0.1))
        self.assertEqual(gate.update(sample(-1)), "lost")

    def test_neighbor(self):
        for gap, status in ((0.070, "ambiguous"), (0.10, "tracking")):
            d = np.maximum(sample(-0.1), sample(-0.1 - gap))
            self.assertEqual(sense.StopGate().update(d), status)
