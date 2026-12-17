"""Geometry-only regressions. No rendering or dynamics."""

import unittest

import numpy as np

from perception.station_projection import ANGLES, MODULE, RES, project


class Coverage(unittest.TestCase):
    def test_nominal_scale_and_axis(self):
        margin, width = project("bottom", 60, 0)
        focal = 1440 * np.sqrt(3)
        self.assertAlmostEqual(margin[0], 1440 - focal * 175 / 398.4)
        self.assertAlmostEqual(width[0], focal * MODULE / 398.4)
        self.assertLess(width[0], 3)
        self.assertGreater(margin.min(), 0)

    def test_bottom_turn_and_scale_tradeoff(self):
        for yaw in ANGLES:
            margin, width = project("bottom", 49, yaw)
            self.assertGreaterEqual(width.min(), 3)
            self.assertEqual(bool(margin.min() >= 0), yaw in (90, 270))
            _, wider = project("bottom", 50, yaw)
            self.assertLess(wider.min(), 3)

    def test_side_clipping_and_recentring(self):
        for yaw in ANGLES:
            margin, width = project("side", 55, yaw)
            self.assertLess(width.min(), 3)
            if yaw in (90, 270):
                self.assertLess(margin[0], 0)
            margin, width = project("side", 43, yaw, axis=500)
            self.assertGreater(margin.min(), 280)
            self.assertGreater(width.min(), 3.25)

    def test_native_resolution_preserves_clipping(self):
        for percent in (120, 125):
            resolution = RES * percent // 100
            for yaw in ANGLES:
                for camera, fovy in (("bottom", 60), ("side", 55)):
                    base = project(camera, fovy, yaw)
                    scaled = project(camera, fovy, yaw, resolution=resolution)
                    np.testing.assert_allclose(scaled, np.array(base) * (percent / 100))
                    if camera == "bottom":
                        self.assertEqual(bool(scaled[1].min() >= 3), percent == 125)
                    elif yaw in (90, 270):
                        self.assertLess(scaled[0].min(), 0)
