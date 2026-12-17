"""Synthetic planes only, without a renderer or original scan data."""

import unittest

import numpy as np

from perception import paper_coverage as pc


class CoverageTest(unittest.TestCase):
    def setUp(self):
        self.pose = dict(x=0.0, y=0.0, height=0.06, length=0.06, width=0.06, yaw=45.0)
        self.d = np.full((800, 1280), 1.34, np.float32)
        self.quad = [[640, 300], [740, 400], [640, 500], [540, 400]]
        self.read = dict(status="ok", texts=["test"], errors=[], codes=[dict(text="test", corners=self.quad)])

    def test_polygon(self):
        # Within the bounding box, outside the face and the decoded diamond.
        self.d[306, 545] = 1.4
        r = pc.inspect(self.pose, 0.0, self.d, self.read, [])
        self.assertEqual(r["support"], [True])
        self.assertEqual(r["associated"], ["test"])
        self.assertFalse(pc.inspect(self.pose, 0.0, self.d, self.read, ["other"])["associated"])
        self.d[400, 640] = np.nan
        r = pc.inspect(self.pose, 0.0, self.d, self.read, [])
        self.assertEqual(r["support"], [False])
        self.assertFalse(r["associated"])

    def test_hidden_elsewhere(self):
        self.d[400, 754] = 1.25
        result = pc.inspect(self.pose, 0.0, self.d, self.read, [])
        self.assertEqual(result["support"], [True])
        self.assertFalse(result["visible"])
        self.assertFalse(result["associated"])

    def test_partial(self):
        pose = self.pose | dict(y=-0.285)
        self.read["codes"][0]["corners"] = [[640, 660], [660, 680], [640, 700], [620, 680]]
        r = pc.inspect(pose, -0.18, self.d, self.read, [])
        self.assertFalse(r["covered"])
        self.assertEqual(r["support"], [True])
        self.assertFalse(r["associated"])

    def test_invalid(self):
        for q in (
            self.quad[::-1][:3],
            [self.quad[k] for k in (0, 2, 1, 3)],
            [[0, 0]] * 4,
            [[640, 270], [780, 400], [640, 520], [500, 400]],
        ):
            self.read["codes"][0]["corners"] = q
            self.assertFalse(pc.inspect(self.pose, 0.0, self.d, self.read, [])["associated"])

    def test_banks(self):
        for h in (800, 1000):
            p = self.pose | dict(y=-0.285)
            self.assertLess(pc.choose(p, pc.OLD, h)[1], 0)
            self.assertEqual(pc.choose(p, pc.OVERLAP, h)[0], -0.28)
            for y in (0.0, 0.08, 0.22, 0.29, -0.08, -0.22, -0.29):
                self.assertGreater(pc.choose(p | dict(y=y), pc.OVERLAP, h)[1], 0)
