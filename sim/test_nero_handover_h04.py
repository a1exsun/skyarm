"""Offline H04 command and clearance checks."""

import unittest

import numpy as np

from sim import nero_handover_h04 as h04


class H04(unittest.TestCase):
    def test_schedule(self):
        phases, plan = h04.plan()
        self.assertEqual(plan["ctrl"].shape, (15850, 16))
        for name, duration in h04.DURATION.items():
            start, end = phases[name]
            self.assertEqual(end - start, round(duration / 0.002))
        self.assertLess(abs(np.diff(plan["ctrl"], axis=0)).max(), 0.01)
        np.testing.assert_allclose(plan["ctrl"][phases["solo"][0], [7, 15]], [0.045, 0.019])
        np.testing.assert_allclose(plan["nominal"][-1, -1], 180)

    def test_geometry(self):
        model = h04.nero_outfeed.fixture(0.64)
        arm = h04.nero_press.Arm()
        rows = list(h04.path())
        self.assertEqual(len(rows), 570)
        for label, _, joints, cmd, center, state in rows:
            for i in range(2):
                q = joints[i * 9 : i * 9 + 7]
                for angles in (q, cmd[i * 8 : i * 8 + 7]):
                    self.assertGreater(np.minimum(angles - arm.low, arm.high - angles).min(), 0.09)
                if label == "share":
                    tip, turn, *_ = arm.pose(q)
                    self.assertAlmostEqual((tip - 0.005 * turn[:, 0])[0] + 0.64, (0.012, 0.014)[i], places=6)
            gaps = h04.nero_outfeed.clearance(model, joints, center, h04.HALF)
            if 0 < state[8] < 180:
                gaps["parcel"], gaps["finger"] = h04.trial.rotated_gap(model, joints, center, -state[8])
            self.assertGreater(gaps["arms"], 0.010)
            self.assertGreater(gaps["fixture"], 0.027)
            self.assertGreater(gaps["parcel"], 0.009)
            self.assertGreater(gaps["finger"], -1e-6)
