"""Synthetic public inputs and static assembly only."""

import unittest

import numpy as np

from sim import nero_index as idx
from sim import nero_integrated as planner
from sim import nero_integrated_trial as trial


def sample(step=0, **changes):
    pose = dict(x=0.003, y=-0.012, height=0.061, length=0.061, width=0.061, period=90, yaw=15.0)
    return dict(click=[640, 406], matched=True, geometry_step=step, pose=pose | changes, reasons=[])


class Integrated(unittest.TestCase):
    def test_assembly(self):
        _, model = trial.build()
        self.assertEqual(model.nu, 17)
        self.assertEqual(model.ncam, 1)
        self.assertEqual(model.opt.timestep, 0.002)
        self.assertEqual(model.geom("feed_belt").size[1], 0.36)
        self.assertEqual(model.body("feed_000").mass[0], 0.18)
        self.assertLess(model.body("feed_000").pos[0], -0.3)

    def test_changed(self):
        for bad in (
            sample(3000, x=0.01),
            sample(3000, yaw=18),
            sample(3000, height=float("nan")),
            sample(3000, period=45),
            sample(3000, width=0.09),
            sample(3000) | dict(matched=False),
            sample(3000) | dict(click=[0, 0]),
            sample(3000) | dict(reasons=["incomplete"]),
            sample(2990),
        ):
            with self.assertRaises(ValueError):
                planner.confirm(sample(), bad)

    def test_route(self):
        enc = np.zeros(30)
        rays = np.full((5, 48), 0.555)
        for i, lane in enumerate(idx.LANES):
            enc[0] = idx.target(lane)
            rays[i, 0] = 0.20
            np.testing.assert_array_equal(trial.delivery(lane, enc, rays, 0.15), np.eye(5)[i] * 0.15)
            np.testing.assert_array_equal(trial.delivery(lane, enc, rays, 0), np.zeros(5))
            rays[i, 0] = 0.555
            rays[i - 1, 0] = 0.20
            np.testing.assert_array_equal(trial.delivery(lane, enc, rays, 0.15), np.zeros(5))
            rays[i - 1, 0] = 0.555
        with self.assertRaises(ValueError):
            idx.target("E")

    def test_motion(self):
        side, phases, path = planner.plan(sample(), sample(3000), False)
        self.assertEqual(side, 8)
        self.assertEqual(phases["hold"][0], phases["hold"][1])
        _, stages, control = planner.plan(sample(), sample(3000), True)
        a, b = stages["hold"]
        self.assertEqual(b - a, 5000)
        np.testing.assert_array_equal(np.vstack((control[:a], control[b:])), path)
        self.assertAlmostEqual(path[:, 33].sum() * 0.002, 0.3)
        self.assertAlmostEqual(path[:, 31].max(), 0.061 / 2 + 0.016)  # the measured span plus 16 mm a side
        # Recover the selected center and the closing axis independently in the right base.
        tip, axes, _, _ = planner.press.Arm().pose(path[phases["near"][1] - 1, 8:15])
        np.testing.assert_allclose(tip - 0.005 * axes[:, 0], [-0.628, 0.003, -0.108], atol=1e-6)
        np.testing.assert_allclose(axes[:, 2], [np.sin(np.pi / 12), -np.cos(np.pi / 12), 0], atol=1e-6)
        other, _, changed = planner.plan(sample(y=0.01), sample(3000, y=0.01), False)
        self.assertEqual(other, 0)
        self.assertFalse(np.array_equal(changed, path))
