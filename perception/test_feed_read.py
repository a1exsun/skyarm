"""Public transfer observations only."""

import unittest

import numpy as np

from perception import feed_read as api


class TransferTest(unittest.TestCase):
    def setUp(self):
        rgb = np.zeros((800, 1280, 3), np.uint8)
        d = np.full((800, 1280), 1.4, np.float32)
        d[378:422, 618:662] = 1.34
        self.frame = dict(camera="feed_top", shot=1, t=0.202, rgb=rgb, depth=d, focal=api.top_read.FOCAL["feed_top"])
        self.receipt = dict(
            status="stopped", speed=0.0, velocity=0.0, target=0.0, center=0.0, bounds=[-0.03, 0.03, -0.03, 0.03]
        )
        self.scan = self.frame | dict(
            camera="scan_0_0", shot=2, depth=np.full_like(d, 1.34), focal=api.top_read.FOCAL["read_top"]
        )

    def test_reject(self):
        for change in (
            dict(status="incomplete"),
            dict(speed=0.05),
            dict(bounds=None),
            dict(bounds=[-0.03, 0.03, 0.08, 0.14]),
        ):
            result = api.locate(self.frame, self.receipt | change, 100)
            self.assertIsNone(result["lens"])
            with self.assertRaises(ValueError):
                api.associate(result, self.scan)

    def test_pair(self):
        request = api.locate(self.frame, self.receipt, 100)
        self.assertEqual(request["lens"], "scan_0_0")
        for change in (dict(camera="scan_1_0"), dict(t=float("nan")), dict(shot=3), dict(focal=1.0)):
            with self.assertRaises(ValueError):
                api.associate(request, self.scan | change)
        self.assertEqual(api.associate(request, self.scan)["reasons"], ["none"])
        self.scan["depth"][:] = 1.2
        self.assertIn("surface_mismatch", api.associate(request, self.scan)["reasons"])

    def test_offset(self):
        d = self.frame["depth"]
        d[:] = 1.4
        d[508:552, 618:662] = 1.34
        d[508:552, 675:719] = 1.34
        r = api.locate(self.frame, self.receipt | dict(bounds=[-0.03, 0.03, -0.21, -0.15]), 100)
        self.assertEqual(r["lens"], "scan_0_1")
        self.assertLess(abs(r["pose"]["x"]), 0.002)
