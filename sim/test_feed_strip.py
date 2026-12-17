"""k03 pressure and half-ray counterexamples, with no model or dynamics."""

import unittest

import numpy as np

from sim import feed_strip as s


class Strip(unittest.TestCase):
    def test_matrix(self):
        self.assertEqual(len(s.CASES), 12)
        for case in s.CASES:
            values = np.broadcast_to(s.expected(case) * s.WEIGHT, (500, 5, 5)).copy()
            self.assertTrue(s.assess(case, values)["clean"])
        self.assertEqual(s.expected(("C", 0.5))[2].tolist(), [False, False, False, True, True])
        self.assertEqual(s.expected(("C", 1.1))[2].tolist(), [False, False, False, False, True])

    def test_cross_talk(self):
        case = ("C", 0.05)
        values = np.broadcast_to(s.expected(case) * s.WEIGHT, (500, 5, 5)).copy()
        values[10, 3:, 2:] = 0.594463
        self.assertEqual(s.assess(case, values)["first_stray"], [[10, 3, 2]])
        values.fill(0.0)
        values[0, 0, 0] = 0.011
        self.assertFalse(s.assess(s.CASES[0], values)["clean"])

    def test_pair(self):
        case = ("BC", 0.05)
        for bad in (0, 2 * s.WEIGHT):
            values = np.broadcast_to(s.expected(case) * s.WEIGHT, (500, 5, 5)).copy()
            values[499, 1, 2] = bad
            self.assertEqual(s.assess(case, values)["first_mismatch"], [[499, 1, 2]])
        values[0, 1, 2] = np.nan
        with self.assertRaises(ValueError):
            s.assess(case, values)

    def test_projection(self):
        centers = np.zeros((5, 3))
        centers[:, 2] = np.arange(-2, 3) * 0.38
        half = np.tile([0.0501, 0.2701, 0.02], (5, 1))
        axis = np.array([0.0, 0.0, 1.0])
        for sign, expect in ((1, [2, 3, 4]), (-1, [0, 1, 2])):
            mask = s.projected(np.zeros(3), sign * axis, centers, half)
            self.assertEqual(np.flatnonzero(mask).tolist(), expect)
        self.assertFalse(s.projected(np.array([0.051, 0, 0]), axis, centers, half).any())
