"""Synthetic n01 readback controls."""

import unittest

import numpy as np

from sim import nero_soft_grip_native as native


class NativeTest(unittest.TestCase):
    def test_order(self):
        a = np.array([[92, 5], [92, 6]])
        self.assertIsNone(native.difference(a, a.copy()))
        self.assertIsNotNone(native.difference(a, a[::-1]))
        self.assertIsNotNone(native.difference(np.array([0.0]), np.array([-0.0])))

    def test_address(self):
        forces = native.nero_soft_grip_trial.forces(np.array([-1, 0]), np.array([1, 1]), np.array([1.5]))
        np.testing.assert_array_equal(forces[:, 0], [0, 1.5])

    def test_neighbor(self):
        tri = np.array([[[0, 0, 0], [1, 0, 0], [0, 1, 0]], [[1, 0, 0], [1, 1, 0], [0, 1, 0]]], float)
        err = native.residual(tri, np.array([[0.8, 0.8, 0.1]]), 0.1)
        self.assertGreater(err[0], 0.001)
        self.assertAlmostEqual(err[1], 0)
