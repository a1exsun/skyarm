"""Synthetic observations only."""

import unittest

import numpy as np

from sim import feed_transfer as ft


def shadow(x=-0.6, length=0.06, width=0.06, layers=2, y=0.0):
    d = np.full((5, 2, len(ft.X)), -1.0)
    hit = abs(ft.X - x) < length / 2
    d[:layers, 0, hit] = ft.Y + y - width / 2
    d[:layers, 1, hit] = ft.Y - y - width / 2
    return d


class Transfer(unittest.TestCase):
    def test_stops(self):
        # Any size stops with its front edge near x = 0.03; a one-layer flat mailer stops too.
        for dims in [(0.06, 0.06, 2), (0.35, 0.25, 4), (0.4, 0.29, 3), (0.30, 0.20, 1), (0.08, 0.05, 2)]:
            target = min(0.0, 0.03 - dims[0] / 2)
            g = ft.Gate()
            x = -0.68
            for k in range(9000):
                v = g.speed
                if k % 10 == 0:
                    g.update(shadow(x, *dims))
                x += v * 0.002
                g.step += 1
                self.assertLess(x + dims[0] / 2, 0.09)
            self.assertEqual(g.status, "stopped")
            self.assertAlmostEqual(x, target, delta=0.01)

    def test_reject(self):
        blind = shadow()
        blind[0, 0] = -1
        invalid = shadow()
        invalid[0, 1, 0] = np.nan
        for d in (
            blind,
            invalid,
            shadow(layers=5),
            shadow(y=0.31),
            shadow(-0.02),
            np.maximum(shadow(), shadow(-0.8)),
            shadow(length=0.42, width=0.06),
            shadow(length=0.01),
        ):
            g = ft.Gate()
            g.update(d)
            g.step = 100
            g.update(shadow())
            self.assertIsNotNone(g.reason)
            self.assertEqual(g.speed, 0)

    def test_interrupted(self):
        g = ft.Gate()
        for i in range(100):
            g.step = 10 * i
            g.update(shadow() if i < 30 else shadow(-0.8))
        self.assertEqual(g.reason, "switch")
        self.assertEqual(g.speed, 0)

    def test_round_section(self):
        d = shadow()
        d[1, :, d[1, 0] >= 0] += 0.006  # a tube or bag narrows above its base: the footprint is the widest layer
        gate = ft.Gate()
        self.assertEqual(gate.update(d)["status"], "tracking")
        self.assertEqual(gate.bounds[2:], ft.profile(shadow())[1][2:])

    def test_no_motion(self):
        gate = ft.Gate()
        for k in range(0, 9300, 10):
            gate.step = k
            gate.update(shadow())
        self.assertEqual(gate.status, "timeout")
        self.assertEqual(gate.speed, 0)
