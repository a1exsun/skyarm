"""Synthetic RGBD and visibility controls, no plant or label input."""

import unittest

import numpy as np

from perception import top_read as top


class SurfaceTest(unittest.TestCase):
    def setUp(self):
        self.depth = np.full((800, 1280), 1.4, np.float32)
        self.depth[378:422, 618:662] = 1.34
        self.depth[378:422, 700:744] = 1.34
        self.frame = dict(
            t=0.202,
            shot=1,
            camera="feed_top",
            focal=top.FOCAL["feed_top"],
            rgb=np.zeros((800, 1280, 3), np.uint8),
            depth=self.depth,
        )
        self.receipt = dict(
            status="stopped", speed=0.0, target=0.0, center=0.0, velocity=0.0, bounds=[-0.03, 0.03, -0.03, 0.03]
        )

    def test_ownership(self):
        mask = top._surface(self.depth, 640, 400)
        self.assertTrue(top.supported(mask, [[623, 382], [654, 415]]))
        for corners in ([[705, 382], [737, 415]], [[625, 382], [733, 415]], [[619, 380], [652, 415]]):
            self.assertFalse(top.supported(mask, corners))
        self.depth[395:405, 649:655] = 1.4
        mask = top._surface(self.depth, 640, 400)
        self.assertFalse(top.supported(mask, [[623, 382], [654, 415]]))

    def test_blank(self):
        review = top.review(self.frame, [640, 400], self.receipt, 100)
        self.assertTrue(review["matched"])
        self.assertEqual(review["associated"], [])
        self.assertEqual(review["reasons"], ["none"])
        self.assertLess(abs(review["pose"]["height"] - 0.06), 0.001)
        self.assertFalse(top.review(self.frame, [720, 400], self.receipt, 100)["matched"])
        self.assertFalse(top.review(self.frame, [640, 400], self.receipt | dict(status="tracking"), 100)["matched"])

    def test_sync(self):
        for change in (dict(focal=1000.0), dict(t=float("nan")), dict(camera="read_top")):
            with self.assertRaises(ValueError):
                top.review(self.frame | change, [640, 400], self.receipt, 100)

    def test_large_stop(self):
        focal = self.frame["focal"]
        x = (np.arange(1280) - 639.5) * 1.2 / focal
        y = (399.5 - np.arange(800)[:, None]) * 1.2 / focal
        self.depth[:] = np.where((abs(x + 0.30) < 0.175) & (abs(y) < 0.125), 1.2, 1.4)
        receipt = self.receipt | dict(center=-0.3, target=-0.3, bounds=[-0.475, -0.125, -0.125, 0.125])
        result = top.review(self.frame, [398, 400], receipt, 100)
        self.assertTrue(result["matched"])
        self.assertAlmostEqual(result["pose"]["x"], -0.30, delta=0.002)
        for change in (dict(velocity=None), dict(bounds=None), dict(target=0.0), dict(speed=0.001)):
            self.assertFalse(top.review(self.frame, [398, 400], receipt | change, 100)["matched"])


class RoundTopTest(unittest.TestCase):
    def test_tube_width_is_its_diameter(self):
        f, r = top.FOCAL["feed_top"], 0.03
        depth = np.full((800, 1280), 1.4, np.float32)
        y = (399.5 - np.arange(800))[:, None] * 1.34 / f
        lying = np.sqrt(np.clip(r * r - y * y, 0, None)) + r  # a 6 cm tube along x, seen from 1.4 m
        depth[:, 500:780] = np.where(abs(y) < r, 1.4 - lying, 1.4)[:, :1]
        foot = top._surface(depth, 640, 400, depth < 1.397)
        pose, reasons = top._pose(foot, depth, f, foot & (depth <= depth[foot].min() + 0.002))
        self.assertAlmostEqual(pose["height"], 2 * r, delta=0.002)
        self.assertAlmostEqual(pose["width"], 2 * r, delta=0.006)
        self.assertNotIn("incomplete", reasons)
