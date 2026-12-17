"""Synthetic geometry only, independent of the large archive."""

import unittest

import numpy as np

from sim import nero_soft_grip_probe as probe


class ProbeTest(unittest.TestCase):
    def test_neighbor_does_not_repair_assigned_face(self):
        triangles = np.array([[[0, 0, 0], [1, 0, 0], [0, 1, 0]], [[1, 0, 0], [1, 1, 0], [0, 1, 0]]], float)
        nearest, assigned, actual, residual = probe.witness(triangles, np.array([0.8, 0.8, 0.1]), 0, 0.1)
        self.assertEqual(nearest, 1)
        self.assertAlmostEqual(actual, 0.1)
        self.assertGreater(assigned, 0.4)
        self.assertAlmostEqual(residual, assigned - 0.1)

    def test_mate_and_belt(self):
        # Outer corner of the active tip and inner corner of its mate at full opening.
        parts = {21: np.array([[0, 0, -0.057]]), 23: np.array([[0, 0, 0.05]])}
        primary, mate = probe.levels(parts, probe.CANDIDATE)
        self.assertGreater(primary, 0.010)
        self.assertGreater(mate, 0.029)
        self.assertLess(probe.levels(parts, (4.8, 0.025, 0.014))[1], 0.0202)
        self.assertLess(probe.levels(parts, (17, 0.027, 0.012))[0], 0.010)
