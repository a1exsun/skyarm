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


class Smooth(unittest.TestCase):
    def test_feedback(self):
        for target in (0.0, 0.30):
            for cruise in (0.18, 0.35):
                g = sense.RampGate(target, cruise)
                speeds = []
                x = -0.47
                for k in range(3600):
                    speeds.append(g.speed)
                    if k % g.every == 0:
                        d = np.full((2, len(sense.LONG_X)), -1.0)
                        d[:, np.abs(sense.LONG_X - x) < 0.031] = sense.Y - 0.03
                        g.update(d)
                    x += g.speed * g.dt
                    g.step += 1
                self.assertEqual(g.status, "stopped")
                self.assertAlmostEqual(x, target, delta=0.01)
                self.assertLess(np.max(np.abs(np.diff(speeds))) / g.dt, 1.32)
                self.assertLess(np.max(np.abs(np.diff(speeds, n=2))) / g.dt**2, 8.1)
                self.assertEqual(g.speed, 0)

    def test_loss(self):
        for target in (0.05, -0.3, float("nan")):
            with self.assertRaises(ValueError):
                sense.RampGate(target)
        g = sense.RampGate()
        for k in range(701):
            g.step = k * g.every
            g.update(np.full((2, len(sense.LONG_X)), -1.0))
        self.assertEqual(g.status, "timeout")
        self.assertEqual(g.brake, 3000)
        self.assertEqual(g.speed, 0.0)


def curtain(x, y=0.0):
    d = np.full((2, len(sense.LONG_X)), -1.0)
    d[:, np.abs(sense.LONG_X - x) < 0.031] = np.array([[sense.Y + y - 0.03], [sense.Y - y - 0.03]])
    return d


class Adaptive(unittest.TestCase):
    def test_deadline(self):
        for ratio, status in ((1, "stopped"), (0.33, "stopped"), (0.1, "timeout")):
            g = sense.AdaptiveGate(cruise=0.20)
            x = -0.49
            speeds = []
            for k in range(3600):
                speeds.append(g.speed)
                if k % g.every == 0:
                    g.update(curtain(x))
                x += g.dt * speeds[-1] * ratio
                g.step += 1
            self.assertEqual(g.status, status)
            self.assertEqual(g.boost is None, ratio == 1)
            self.assertLessEqual(max(speeds), 0.35)
            self.assertLess(np.max(np.abs(np.diff(speeds))) / g.dt, 1.32)
            self.assertLess(np.max(np.abs(np.diff(speeds, n=2))) / g.dt**2, 8.1)
