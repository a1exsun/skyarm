"""Pure checks on rotation windows, time scaling and grip bounds."""

import unittest

import numpy as np

from sim import nero_handover_analysis as analysis


class Diagnostics(unittest.TestCase):
    def test_breaks(self):
        np.testing.assert_equal(analysis.intervals([True, False, True, True]), [[0, 1], [2, 4]])
        self.assertEqual(analysis.intervals([False]).size, 0)

    def test_return(self):
        a = np.deg2rad([0, 4, -2])
        matrices = np.array([[[1, 0, 0], [0, np.cos(t), -np.sin(t)], [0, np.sin(t), np.cos(t)]] for t in a])
        np.testing.assert_allclose(analysis.summary(matrices, 0, 3), [4, 2, -2, 0, 0], atol=1e-10)

    def test_limits(self):
        np.testing.assert_allclose(analysis.quintic(6) / analysis.quintic(5), [5 / 6, 25 / 36, 25 / 36])
        with self.assertRaises(ValueError):
            analysis.b9(45)
        start, end, deficit = analysis.b9(70)
        self.assertLess(start, 0.015)
        self.assertGreater(end, 0.015)
        self.assertGreater(deficit, 0.08)
