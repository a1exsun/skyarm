"""Synthetic curtain geometry. No plant or camera."""

import unittest

import numpy as np

from sim import nero_round_motion as motion


def synthetic():
    x = (np.arange(-110, 121) * 0.005) + 0.01
    s, c = np.sin(0.09), np.cos(0.09)
    chord = np.sqrt(0.03**2 - 0.025**2)
    low = np.maximum((-chord - c * x) / s, (-0.21 + s * x) / c) - 0.08
    high = np.minimum((chord - c * x) / s, (0.21 + s * x) / c) - 0.08
    return np.where(low <= high, np.array([0.359 + low, 0.359 - high]), -1.0)


def exposure():
    f = 400 / np.tan(np.pi / 8)
    i, j = np.indices((800, 1280))
    s, c = np.sin(0.09), np.cos(0.09)
    d = np.full(i.shape, 1.37)
    for _ in range(5):
        x, y = (j - 639.5) * d / f + 0.01, (399.5 - i) * d / f + 0.08
        d = 1.37 - np.sqrt(np.maximum(0, 0.03**2 - (c * x + s * y) ** 2))
    d[(abs(c * x + s * y) > 0.03) | (abs(c * y - s * x) > 0.21)] = 1.4
    return dict(depth=d, camera="feed_top", focal=f, t=0.012)


class TestMotion(unittest.TestCase):
    def setUp(self):
        self.receipt = dict(speed=0.0, status="stopped")
        self.tail = [synthetic() for _ in range(26)]

    def test_path(self):
        pose = motion.observe(exposure(), 5, self.receipt, self.tail)
        stages, path = motion.plan(pose)
        self.assertEqual(len(path), stages["stop"][1])
        self.assertEqual(np.diff(stages["hold"])[0], 5000)
        self.assertEqual(np.diff(stages["settle"])[0], 250)
        self.assertEqual(path[: stages["convey"][0], -1].max(), 0.0)
        self.assertAlmostEqual(path[:, -1].max(), 0.15)
        self.assertEqual(path[-1, -1], 0.0)

    def test_invalid(self):
        frame = exposure()
        for step, state, tail in (
            (4, self.receipt, self.tail),
            (5, dict(speed=0.1, status="stopped"), self.tail),
            (5, self.receipt, self.tail[:-1]),
        ):
            with self.assertRaises(ValueError):
                motion.observe(frame, step, state, tail)
        frame["depth"][:] = 1.4
        with self.assertRaises(ValueError):
            motion.observe(frame, 5, self.receipt, self.tail)

    def test_displacement(self):
        frame = exposure()
        self.tail[-1] = np.roll(self.tail[-1], 1, axis=1)
        with self.assertRaises(ValueError):
            motion.observe(frame, 5, self.receipt, self.tail)
        with self.assertRaises(ValueError):
            motion.observe(frame, 5, self.receipt, [self.tail[-1]] * 26)
