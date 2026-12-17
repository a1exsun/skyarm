"""Geometry and rejection cases without a running plant."""

import unittest

import numpy as np

from sim import nero_round_yaw as yaw


class TestYaw(unittest.TestCase):
    def test_fit(self):
        self.assertLess(yaw.support(0.18, -0.035, -np.pi / 2), 0)
        self.assertGreater(yaw.support(0.34, -0.15, -np.pi / 2), 0.013)
        self.assertLess(yaw.support(0.34, -0.15, 0), 0)
        self.assertLess(yaw.support(0.34, -0.15, -np.pi / 2, length=0.5), 0)
        self.assertLess(yaw.support(0.34, -0.15, -np.pi / 2, diameter=0.25), 0)

    def test_uncertainty(self):
        self.assertLess(yaw.support(0.325, 0, -np.pi / 2), 0)
        with self.assertRaises(ValueError):
            yaw.support(0.34, 0, np.nan)

    def test_ik(self):
        pose = [-0.01, -0.08, 0.09]
        with self.assertRaisesRegex(ValueError, "IK"):
            yaw.solve(pose, (0.34, -0.035), np.pi / 2)
        rows = yaw.solve(pose, (0.34, -0.15), -np.pi / 2)
        self.assertEqual(len(rows), 127)
        np.testing.assert_allclose(rows[-1][2], [0.34, -0.15, 0.03])
