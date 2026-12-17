"""Synthetic public exposures and command clocks only."""

import unittest

import numpy as np

from perception.belt_pose import FOCAL
from sim.nero_pick import alarm, commands, review


class PickTest(unittest.TestCase):
    def setUp(self):
        self.rgb = np.zeros((800, 1280, 3), np.uint8)
        self.depth = np.full((800, 1280), 1.4, np.float32)
        self.depth[378:422, 618:662] = 1.34
        d = np.full((2, 231), -1.0)
        d[:, 104:117] = 0.329
        self.r = dict(status="stopped", speed=0.0, target=0.0, center=0.0, velocity=0.0, distances=d)

    def pick(self, point=None):
        return review(self.rgb, self.depth, FOCAL, self.r, point)

    def test_select(self):
        self.assertEqual(self.pick()["reasons"], [])
        self.assertEqual(self.pick()["pose"]["identity"], "unverified")
        self.assertIn("background", self.pick([10, 10])["reasons"])
        self.r["status"] = "lost"
        self.assertFalse(self.pick()["confirmed"])

    def test_multiple(self):
        self.depth[378:422, 480:524] = 1.34
        self.assertIsNone(self.pick()["click"])
        self.assertIn("non_unique", self.pick([640, 400])["reasons"])

    def test_edge(self):
        self.depth[:] = 1.4
        self.depth[605:649, 618:662] = 1.34
        self.assertIn("near_edge", self.pick()["reasons"])

    def test_monitor(self):
        q = np.zeros(7)
        self.assertIsNone(alarm(q, [0.027, -0.033], -10, q, 0.06, True))
        self.assertEqual(alarm(q, [0.0, 0.0], 0, q, 0.06, True), "empty_or_lost")
        self.assertEqual(alarm(q, [0.0, 0.0], np.nan, q, 0.06, False), "signal_lost")
        self.assertEqual(alarm(q, [0.0, 0.0], 0, q + 1, 0.06, False), "tracking")

    def test_window(self):
        stroke = np.repeat(np.linspace(0.11, 0.012, 50)[:, None], 7, axis=1)
        hold = 0
        previous = np.zeros(7)
        for phase, q, opening, loaded in commands(np.zeros(7), stroke):
            self.assertLess(np.max(abs(q - previous)), 0.001)
            previous = q
            if phase == "hold":
                hold += 1
                self.assertTrue(loaded and opening == 0 and abs(q[0] - 0.092) < 1e-9)
        self.assertEqual(hold, 5000)
