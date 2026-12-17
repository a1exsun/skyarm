"""Only synthetic geometry and rate bounds."""

import unittest

import numpy as np

from sim import nero_round_parallel as parallel


class TestParallel(unittest.TestCase):
    def test_edge(self):
        checks = parallel.boundary([-0.01, -0.08, 0.09], 0.30)
        self.assertGreater(checks[-1], 0.08)
        self.assertGreater(checks[-2], 0.013)
        for x, travel in ((0, 0.29), (0.08, 0.30), (0, np.nan)):
            with self.assertRaises(ValueError):
                parallel.boundary([x, -0.08, 0.09], travel)

    def test_program(self):
        stages, path, rates, rows = parallel.plan([-0.01, -0.08, 0.09])
        self.assertLess(max(rates[:7]), 5.0)
        self.assertLess(rates[-1], 3.0)
        self.assertAlmostEqual(path[:, -1].sum() * 0.002, 0.3)
        self.assertEqual(np.diff(stages["hold"])[0], 5000)
        self.assertEqual(np.diff(stages["settle"])[0], 250)
        np.testing.assert_allclose(rows[-1][2], [0.34, -0.15, 0.03])
        self.assertEqual(rows[-1][3], -np.pi / 2)
