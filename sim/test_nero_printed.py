"""Static assemblies and public synthetic observations only."""

import unittest

import numpy as np

from sim import nero_printed as printed
from sim import nero_printed_trial as trial


def blank(step, shot):
    def trigger(camera, w, h):
        narrow = camera != "feed_top"
        rgb = np.zeros((h, w, 3), dtype=np.uint8)
        depth = np.full((h, w), 1.4, dtype=np.float32)
        radius = 89 if narrow else 22
        depth[400 - radius : 400 + radius, 640 - radius : 640 + radius] = 1.34
        focal = printed.top_read.FOCAL["read_top" if narrow else "feed_top"]
        return dict(camera=camera, rgb=rgb, depth=depth, focal=focal, shot=shot + int(narrow), t=(step + 1) * 0.002)

    receipt = dict(status="stopped", speed=0.0, target=0.0, velocity=0.0, center=0.0, bounds=[-0.03, 0.03, -0.03, 0.03])
    return printed.expose(trigger, receipt, step)


class Printed(unittest.TestCase):
    def test_envelope_matches_public_poses(self):
        for seed, face in ((10, "+z"), (33, "+y"), (0, "-y")):
            up, y, yaw = trial.envelope(seed)
            self.assertEqual(up, face)
            self.assertLessEqual(abs(y), 0.025)
            self.assertLessEqual(yaw, 15)
        self.assertTrue(trial.inside(10) and trial.inside(0))
        self.assertGreater(trial.envelope(590)[2], 30)  # round one review reject
        self.assertFalse(trial.inside(590))

    def test_paper(self):
        for i in range(4):
            _, model = trial.build(i)
            self.assertEqual(model.body("feed_000").mass[0], 0.18)
            self.assertEqual(model.ncam, 7)
            self.assertEqual(model.nu, 17)
            self.assertEqual(model.geom("feed_000_paper_0").contype[0], 0)

    def test_routes(self):
        result = dict(read=dict(texts=["x"], status="ok"), associated=["x"], reasons=[])
        for lane in "ABCDQ":
            self.assertEqual(printed.classify(result, lane), "single")
        result = dict(read=dict(texts=["x", "y"], status="conflict"), associated=[], reasons=["conflict"])
        self.assertEqual(printed.classify(result, "Q"), "conflict")
        for lane in "ABCDE":
            with self.assertRaises(ValueError):
                printed.classify(result, lane)
        with self.assertRaises(ValueError):
            printed.classify(result | dict(reasons=["unassigned", "conflict"]), "Q")

    def test_pair(self):
        obs = blank(0, 1)
        point = [640, 400]
        public = printed.publish(obs)
        self.assertEqual(public["narrow"]["associated"], [])
        self.assertEqual(public["narrow"]["reasons"], ["none"])
        self.assertEqual(len(public["wide"]["rgb"]), 3072000)
        self.assertNotIn("pose", public)
        self.assertFalse(printed.review(obs, 3, point))
        for p, lane in ((point, "B"), ([0, 0], "Q")):
            with self.assertRaises(ValueError):
                printed.select(obs, p, lane)
        first = printed.select(obs, point, "Q")
        with self.assertRaises(ValueError):
            printed.confirm(first, obs, point, "Q")
        later = blank(3000, 3)
        self.assertEqual(printed.confirm(first, later, point, "Q")[0], "Q")
        with self.assertRaises(ValueError):
            printed.confirm(first, later, [641, 400], "Q")
        with self.assertRaises(ValueError):
            printed.confirm(first | dict(texts=["old"]), later, point, "Q")
        with self.assertRaises(ValueError):
            printed.select(obs | dict(narrow=later["narrow"]), point, "Q")
