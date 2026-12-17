"""H03 offline path and scene checks. No time integration."""

import unittest

import numpy as np

from sim import nero_handover_trial as trial


class Trial(unittest.TestCase):
    def test_fixture(self):
        model = trial.nero.build(trial.scene(), trial.MOUNTS).compile()
        box = model.geom("feed_000")
        np.testing.assert_allclose(box.size, trial.HALF)
        self.assertEqual(box.priority[0], 1)
        self.assertAlmostEqual(box.friction[0], 0.52)
        self.assertAlmostEqual(model.body("feed_000").mass[0], 0.18)
        self.assertAlmostEqual(model.body("feed_000").pos[2], 0.0402)
        self.assertEqual(model.nq, 25)
        self.assertEqual(model.neq, 2)
        for i, side in enumerate(trial.nero.SIDES):
            np.testing.assert_allclose(model.body(side + "_base_link").pos, trial.MOUNTS[side][0])
            np.testing.assert_allclose(model.geom(f"post{i}").size, [0.065, 0.065, 0.575])

    def test_path(self):
        rows = trial.check()
        fixture, arms, parcel, finger, above, margin, jump = np.min(list(rows.values()), axis=0)
        self.assertGreater(fixture, 0.027)
        self.assertGreater(arms, 0.010)
        self.assertGreater(parcel, 0.015)
        self.assertGreater(finger, -1e-6)
        self.assertGreater(above, 0.25)
        self.assertGreater(margin, 0.078)
        self.assertGreater(jump, -0.056)

    def test_plan(self):
        phases, plan = trial.plan()
        self.assertEqual(plan["ctrl"].shape, (16000, 16))
        self.assertLess(np.max(abs(np.diff(plan["ctrl"], axis=0))), 0.01)
        at = phases["solo"][1] - 1
        np.testing.assert_allclose(plan["ctrl"][at, [7, 15]], [0.045, 0.019])
        np.testing.assert_allclose(plan["center"][at], [0, 0, 0.27])
        np.testing.assert_allclose(plan["center"][-1], [0, 0, 0.04])
        self.assertEqual(plan["nominal"][-1, -1], 180.0)
