"""Synthetic observations only. No engine, rendering, or archives."""

import unittest

import numpy as np

from sim import feed_parallax_score as audit


class Geometry(unittest.TestCase):
    def test_clock_precision(self):
        stamps = np.full(3, 1.002)
        raw = np.full(410, 0.245)
        self.assertEqual(audit.check(1.0, stamps, raw, raw), "consistent")
        for shift in (-0.002, 0.000067, 0.002):
            self.assertEqual(audit.check(1.0, stamps + [0, shift, 0], raw, raw), "clock")
        for bias, label in ((0.5e-6, "consistent"), (2e-6, "residual")):
            self.assertEqual(audit.check(1.0, stamps, raw + bias, raw), label)
        for bad in (-1.0, np.nan, 0.0, np.inf):
            lost = raw.copy()
            lost[402] = bad
            self.assertEqual(audit.check(1.0, stamps, lost, raw), "lost")

    def test_overlap(self):
        points = np.array([[0.0, -0.275, 0.01], [0.0, 0.0, 0.15], [0.1, -0.275, 0.01]])
        rays = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])

        def echoes(y):
            return audit.distance(
                points, rays, np.array([0.0, y, 0.03]), np.array([1.0, 0.0, 0.0, 0.0]), np.full(3, 0.03)
            )

        one = echoes(0.0)
        np.testing.assert_allclose(one, [0.245, 0.09, np.inf])
        # A second solid beyond the first is invisible to both sampled views.
        np.testing.assert_array_equal(np.minimum(one, echoes(0.07)), one)
        self.assertLess(np.minimum(one, echoes(-0.07))[0], one[0])

    def test_tilt_and_loss(self):
        grid = np.zeros((5, 444, 2, 3))
        grid[1, 51] = [[0.0, -0.875, 0.008], [0.0, -0.875, 0.016]]
        line = np.full((273, 2), 0.555)
        line[51:54] = 0.245
        previous = line.copy()
        line[51, 1] = 0.555
        side, roof = audit.optics.origins(line, grid[1, :273])
        pts = np.vstack((side.reshape(-1, 3), roof.reshape(-1, 3)))
        rays = np.repeat([[0.0, 1.0, 0.0], [0.0, 0.0, -1.0]], [402, 8], axis=0)
        a = 0.015
        quat = np.array([np.cos(a / 2), 0.0, np.sin(a / 2), 0.0])
        center = np.array([0.03 / np.cos(a) + 0.018 * np.tan(a), -0.6, 0.03])
        raw = audit.distance(pts, rays, center, quat, np.full(3, 0.03))
        raw[:402] = np.minimum(0.555, raw[:402])
        ranges = np.full((2, 5, 444, 2), 0.555)
        ranges[:, 1, :273] = [previous, line]
        t = dict(
            ranges=ranges,
            origin=pts[None],
            direction=rays[None],
            distance=raw[None],
            sensordata=np.zeros((11, 55)),
            t=np.arange(11) * 0.002,
            post_time=np.full((1, 3), 0.022),
            xpos=np.tile(center, (11, 1, 1)),
            xquat=np.tile(quat, (11, 1, 1)),
        )
        t["xpos"][9, 0, 0] -= 0.0003
        report = audit.inspect({"grid": grid}, t, 0, 10, 0)
        self.assertEqual(report["geometry"], "consistent")
        self.assertEqual(report["diagnosis"], "tilt compatible")
        self.assertGreater(report["prior_pose_changed"], 0)
        self.assertNotEqual(report["roof_bias"][25], "tilt compatible")
        raw[200] = -1
        self.assertEqual(audit.inspect({"grid": grid}, t, 0, 10, 0)["geometry"], "lost")
        pts[0, 0] += 0.0001
        with self.assertRaises(AssertionError):
            audit.inspect({"grid": grid}, t, 0, 10, 0)
