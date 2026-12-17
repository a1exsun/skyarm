"""Analytic r03 counterexamples without position queries."""

import unittest

import numpy as np

from sim.nero_soft_grip_branch import failures, reference


class BranchTest(unittest.TestCase):
    def test_edge(self):
        height, axis = reference(True, 0)
        self.assertLess(height, 0.0305)
        np.testing.assert_allclose(axis * 0.0305, [0, 0.003, height])
        self.assertAlmostEqual(np.linalg.norm(axis), 1)

    def test_reverse_at_touch(self):
        self.assertEqual(failures(0, [(0, -1, 0, 0)]), ["direction"])
        self.assertEqual(failures(0, []), [])

    def test_missing_and_bad_points(self):
        self.assertEqual(failures(-2e-10, []), ["missing"])
        self.assertEqual(failures(1e-9, [(0, 1, 0, 0)]), ["extra"])
        self.assertEqual(failures(0, [(0, 1, 0, 0.001001)]), ["point"])
        self.assertEqual(failures(0, [(0, np.nan, 0, 0)]), ["invalid"])
