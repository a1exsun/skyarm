"""Algebraic checks only. No arm or bag instances."""

import unittest

import numpy as np

from sim import nero_soft_grip as pb


class SoftGripTest(unittest.TestCase):
    def test_tip_frame(self):
        axes, tip = pb.pinch()
        np.testing.assert_allclose(axes.T @ axes, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(axes), 1)
        np.testing.assert_allclose(tip - pb.OPEN * axes[:, 2], [0.1125, 0, 0.0175])
        self.assertGreater((tip + pb.OPEN * axes[:, 2])[2], 0.0202)

    def test_minimum_level(self):
        parts = {1: np.array([[0.0, -0.04, 0.0], [0.0, 0.03, 0.0]])}
        _, center, edge = pb.end_clearance(parts, 0, 1)
        self.assertAlmostEqual(center, 0.05)
        self.assertAlmostEqual(edge, 0.04)

    def test_swivel_limit(self):
        self.assertLess(pb.wrist_bound(0.45, 0.10), 0.95)
        self.assertLess(pb.wrist_bound(0.64, 0), 0.95)
        self.assertGreater(pb.wrist_bound(0.64, 0.10), 0.98)

    def test_round_edge(self):
        self.assertAlmostEqual(pb.rounded_gap(0.0102), 0.0015)
        self.assertGreater(pb.rounded_gap(pb.HEIGHT), 0.0056)
        with self.assertRaises(ValueError):
            pb.rounded_gap(0.020)

    def test_weight(self):
        self.assertAlmostEqual(pb.demand(0.30), 2.943)
        with self.assertRaises(ValueError):
            pb.demand(0)
