"""Synthetic arrays only. No physics, users, transport or rendering."""

import unittest

import numpy as np

from sim import nero_wait as wait


def sample(shot):
    def frame(n):
        return dict(
            camera="camera", shot=n, rgb=np.zeros((3, 4, 3), np.uint8), depth=np.ones((3, 4), np.float32), focal=42.0
        )

    read = dict(codes=[], errors=[], texts=[], status="none", ms=shot)
    return dict(
        wide=frame(shot),
        narrow=frame(shot + 1),
        result=dict(pose=dict(yaw=12.0), reasons=["none"], associated=[], read=read, wide=dict(read=read.copy())),
    )


class Wait(unittest.TestCase):
    def test_schedule(self):
        self.assertEqual([x * 0.002 for x in wait.OFFSETS], [0, 5, 30, 90, 179])
        self.assertTrue(wait.room(160 * 2**20 - 1))
        self.assertFalse(wait.room(160 * 2**20))

    def test_anchor(self):
        rays = np.full((5, 2, 299), 0.2)
        first = dict(status="stopped", bounds=[0.0, 0.0, 0.0, 0.0], speed=0.0)
        self.assertIsNone(wait.drift(first, first, rays, rays + 0.7e-9)[2])
        self.assertEqual(wait.drift(first, first, rays, rays + 1.4e-9)[2], "curtain")
        self.assertEqual(wait.drift(first, first | dict(bounds=[0.0, 1.01e-9, 0.0, 0.0]), rays, rays)[2], "receipt")
        self.assertEqual(wait.drift(first, first | dict(speed=1e-14), rays, rays)[2], "receipt")
        self.assertEqual(wait.drift(first, first | dict(bounds=None), rays, rays)[2], "missing bounds")
        for v in (np.nan, -1.0):
            bad = rays.copy()
            bad[0, 0, 0] = v
            self.assertEqual(wait.drift(first, first, rays, bad)[2], "curtain")

    def test_images(self):
        first = sample(1)
        self.assertTrue(wait.match(first, sample(9))["same"])
        for lens in ("wide", "narrow"):
            for key in ("rgb", "depth"):
                changed = sample(3)
                changed[lens][key][1, 2] += 1
                check = wait.match(first, changed)
                self.assertFalse(check["same"])
                self.assertEqual(check[lens][key + "_pixels"], 1)
            self.assertFalse(wait.match(first, sample(3) | {lens: None})["same"])
        changed = sample(5)
        changed["result"]["pose"]["yaw"] += 1e-6
        self.assertFalse(wait.match(first, changed)["same"])
        changed = sample(5)
        changed["result"]["read"]["texts"] = ["unexpected"]
        self.assertFalse(wait.match(first, changed)["same"])
