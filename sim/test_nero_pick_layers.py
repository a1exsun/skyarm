"""Synthetic, anonymous, opposed first returns only."""

import unittest

import numpy as np

from sim.nero_pick_layers import Watch, X, Y, Z, bottom


def rays(z):
    d = np.full((2, len(Z), len(X)), -1.0)
    d[:, (Z >= z) & (Z < z + 0.06)] = Y - 0.03
    return d


class LayerTest(unittest.TestCase):
    def test_first_returns(self):
        d = rays(0.072)
        self.assertAlmostEqual(bottom(d, (0, 0))[2], 0.072)
        d[0, :, :5] = 0.1
        self.assertIsNone(bottom(d, (0, 0)))
        self.assertIsNone(bottom(rays(0), (0, 0.2)))

    def test_drop(self):
        w = Watch((0, 0), 0.06)
        empty = np.full((2, 231), -1.0)
        for k, (phase, z) in enumerate([("raise", 0.01), ("hold", 0.072), ("observe", 0.062), ("observe", 0.057)]):
            w.sample(5 * k, phase, 0, "lost", empty, rays(z), 0.06)
        self.assertEqual(w.events["drop"]["step"], 15)
        self.assertEqual(w.events["drop"]["delivery"], 16)
        self.assertFalse(w.review([(0, 0)]))

    def test_return(self):
        for latch in ("lost", "jump", "unstable"):
            w = Watch((0, 0), 0.06)
            phases = ["raise", "raise", "hold", "observe", "lower", "release", "retreat", "home"] + ["rest"] * 16
            for i, phase in enumerate(phases):
                curtain = np.full((2, 231), -1.0 if 1 <= i <= 3 else 0.329)
                w.sample(5 * i, phase, 0, latch, curtain, rays(0.072 if 1 <= i <= 3 else 0), 0.1)
            self.assertTrue(w.review([(0, 0)]))
            self.assertFalse(w.review([]))
            self.assertFalse(w.review([(0.02, 0)]))
            w.sample(130, "rest", 0.1, latch, curtain, rays(0.2), 0)
            self.assertEqual(set(w.events), {"clock", "moving", "unseen"})
            self.assertFalse(w.review([(0, 0)]))

    def test_latch_and_invalid_return(self):
        w = Watch((0, 0), 0.06)
        d = np.full((2, 231), -1.0)
        w.sample(0, "raise", 0, "lost", d, rays(0.02), 0.06)
        d[:, 100] = np.nan
        w.sample(5, "lower", 0, "stopped", d, rays(0), 0.06)
        self.assertEqual(set(w.events), {"latch_changed", "invalid_curtain"})
        self.assertIsNone(w.back)
        self.assertFalse(w.review([(0, 0)]))
