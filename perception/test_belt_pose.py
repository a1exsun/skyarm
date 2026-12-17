"""Analytic top-plane rays, no simulator or scene imports."""

import math
import unittest

import numpy as np

from perception.belt_pose import FOCAL, estimate

RGB = np.zeros((800, 1280, 3), np.uint8)


def plane(angle=0, x=0.3, y=0, a=0.35, b=0.25, h=0.2):
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    u = (np.arange(1280) - 639.5) * (1.4 - h) / FOCAL - x
    v = (399.5 - np.arange(800)[:, None]) * (1.4 - h) / FOCAL - y
    return np.where((abs(u * c + v * s) < a / 2) & (abs(v * c - u * s) < b / 2), 1.4 - h, 1.4).astype(np.float32)


class PoseTest(unittest.TestCase):
    def test_order_and_angle(self):
        for angle in (73, -27, 0, -89, 73):
            depth = plane(angle)
            p = estimate(RGB, depth, FOCAL)
            self.assertEqual(p, estimate(255 - RGB, depth, FOCAL))
            self.assertFalse(p["reasons"])
            self.assertLess(abs(p["yaw"] - angle), 0.5)
            self.assertLess(math.hypot(p["x"] - 0.3, p["y"]), 0.002)

    def test_square(self):
        for angle in (13, 37, 45, 68):
            p = estimate(RGB, plane(angle, -0.014, 0.033, 0.06, 0.06, 0.0602), FOCAL)
            self.assertFalse(p["reasons"])
            self.assertEqual(p["period"], 90)
            self.assertLess(abs((p["yaw"] - angle + 45) % 90 - 45), 1)

    def test_ambiguous(self):
        pair = np.minimum(plane(x=-0.033, a=0.06, b=0.06, h=0.06), plane(x=0.033, a=0.06, b=0.06, h=0.06))
        self.assertTrue(estimate(RGB, pair, FOCAL)["reasons"])
        joined = np.minimum(plane(x=-0.03, a=0.06, b=0.06, h=0.06), plane(x=0.03, a=0.06, b=0.06, h=0.06))
        np.testing.assert_array_equal(joined, plane(x=0, a=0.12, b=0.06, h=0.06))
        self.assertEqual(estimate(RGB, joined, FOCAL)["identity"], "unverified")

    def test_reject(self):
        depth = plane()
        depth[380:420, 850:910] = 1.4
        tilted = plane()
        tilted += np.where(tilted < 1.3, (np.arange(800)[:, None] - 400) * 0.0002, 0)
        for d in (depth, tilted, plane(y=0.232), plane(h=0.4), plane(h=0.012), plane(x=0.68)):
            self.assertTrue(estimate(RGB, d, FOCAL)["reasons"])

    def test_invalid(self):
        depth = plane()
        with self.assertRaises(ValueError):
            estimate(RGB, depth, FOCAL + 1)
        depth[400, 400] = np.nan
        self.assertEqual(estimate(RGB, depth, FOCAL)["reasons"], ["missing_depth"])
