import unittest

import numpy as np

from sim import mix_flow as flow


class Mixed(unittest.TestCase):
    def setUp(self):
        self.scan = np.full((5, 2, 299), -1.0)
        self.scan[:2, :, 274:287] = 0.31
        self.view = dict(
            reasons=[],
            associated=["SA28371564"],
            pose=dict(x=0.0, y=0.025, height=0.06, width=0.06, length=0.09, yaw=88.0, period=180),
        )

    def test_receipt(self):
        self.assertEqual(flow.receipt([self.scan] * 6)[1], "")
        self.scan[:2, :, 210:270] = 0.25
        self.assertEqual(flow.leading(self.scan)[2], "spacing")
        self.scan[0, 1, 280] = -1
        with self.assertRaises(ValueError):
            flow.leading(self.scan)

    def test_changed(self):
        with self.assertRaises(ValueError):
            flow.plan(self.view, self.view, 2999)
        with self.assertRaises(ValueError):
            flow.plan(self.view, dict(self.view, associated=["SA18572643"]), 3000)
        with self.assertRaises(ValueError):
            flow.decode(dict(self.view, associated=[]))
        with self.assertRaises(ValueError):
            flow.decode(dict(self.view, pose=dict(self.view["pose"], width=0.12)))

    def test_early(self):
        self.scan[:2, :, 210:253] = 0.25
        self.assertEqual(flow.leading(self.scan)[2], "")
        self.assertEqual(flow.leading(self.scan, 0.155)[2], "spacing")

    def test_profile(self):
        self.scan[1, :, 275] = 0.305
        self.assertEqual(flow.leading(self.scan)[2], "profile")
        self.scan[1] = -1.0
        self.assertEqual(flow.leading(self.scan)[2], "thin")
        self.scan[0, 0, 0] = np.nan
        with self.assertRaises(ValueError):
            flow.leading(self.scan)
