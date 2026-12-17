"""Synthetic r04 reaction, frame and cancellation checks."""

import unittest

import numpy as np

from sim import nero_soft_grip_capsule as cap


class CapsuleTest(unittest.TestCase):
    def test_couple(self):
        point = np.array([0.01, 0, 0])
        wrench = np.array([[0, 0, 2], [0, 0, 0.001]])
        a = cap.reaction(np.zeros(3), point, wrench)
        b = cap.reaction(np.zeros(3), -point, -wrench)
        np.testing.assert_allclose(a, [0, 0.02, -0.001])
        np.testing.assert_allclose(a + b, [0, 0.04, 0])

    def test_principal(self):
        turn = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        np.testing.assert_allclose(cap.spin(np.array([1, 2, 3]), turn, turn, np.array([1, 0, 0])), [0, 2, 0])

    def test_zero(self):
        n = np.array([0, 0, 1])
        self.assertEqual(cap.classify(-n, n, np.zeros(6)), "reverse_zero")
        self.assertEqual(cap.classify(-n, n, np.full(6, 1e-30)), "reverse_loaded")
        v = np.arange(15)
        np.testing.assert_array_equal(cap.totals(v, np.ones(4)), [[9, 12, 15], [9, 10, 11]])
