"""Analytic foreground and opposed-ray controls."""

import unittest

import numpy as np

from perception.belt_pose import FOCAL
from perception.belt_select import clicks, select, synchronized


class SelectTest(unittest.TestCase):
    def setUp(self):
        self.rgb = np.zeros((800, 1280, 3), np.uint8)
        self.depth = np.full((800, 1280), 1.4, np.float32)
        self.depth[378:422, 618:662] = 1.34
        self.depth[378:422, 480:524] = 1.34
        self.d = np.full((2, 161), -1.0)
        self.d[:, 104:117] = 0.329
        self.d[:, 66:79] = 0.329
        self.receipt = dict(status="stopped", distances=self.d)

    def pick(self, u):
        return select(self.rgb, self.depth, FOCAL, [u, 400], self.receipt)

    def test_two(self):
        self.assertEqual(len(clicks(self.depth)), 2)
        self.assertTrue(self.pick(640)["confirmed"])
        self.assertFalse(self.pick(500)["confirmed"])
        self.assertIsNone(self.pick(550)["pose"])
        self.assertFalse(self.pick(618)["confirmed"])
        with self.assertRaises(ValueError):
            self.pick(-1)

    def test_receipt(self):
        for status in ("lost", "timeout", "untracked", "tracking"):
            self.receipt["status"] = status
            self.assertFalse(self.pick(640)["confirmed"])
        self.receipt["status"] = "stopped"
        self.d[0, 110] = -1
        self.assertFalse(self.pick(640)["confirmed"])
        self.d[:, 110] = 0.329
        self.d[:, 102] = 0.329
        self.assertFalse(self.pick(640)["confirmed"])

    def test_touching(self):
        self.depth[378:422, 574:618] = 1.34
        self.assertFalse(self.pick(640)["confirmed"])
        self.depth[378:422, 574:618] = 1.4
        # Equal-depth touching halves x=[618,640) and [640,662) produce identical measurements.
        self.assertEqual(self.pick(640)["pose"]["identity"], "unverified")

    def test_long_curtain(self):
        self.receipt["distances"] = np.pad(self.d, ((0, 0), (0, 70)), constant_values=-1)
        self.assertFalse(self.pick(640)["confirmed"])

    def test_timestamp(self):
        self.assertTrue(synchronized(1.002, 1.0))
        for value in (float("nan"), float("inf"), -1.0, 1.003):
            self.assertFalse(synchronized(value, 1.0))
            self.assertFalse(synchronized(1.002, value))
