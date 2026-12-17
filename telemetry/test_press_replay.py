"""Small pressure and drive fixtures without MuJoCo."""

import unittest

import numpy as np

import press_replay as replay


class Audit(unittest.TestCase):
    def test_support(self):
        report = {"geoms": {"0": "world", "1": "feed_000", "2": "left_gripper_link1", "3": "right_gripper_link2"}}
        z = {
            "t": [0, 0.002],
            "contact_geom": np.array([[0, 1], [1, 2], [3, 1]]),
            "contact_step": np.array([0, 1, 1]),
            "contact_frame": np.tile(np.eye(3), (3, 1, 1)),
            "contact_force": np.array([[0.0, 0.0, 24.0], [0.0, 60.0, -12.0], [0.0, 60.0, 12.0]]),
        }
        f = replay.support(z, report)
        np.testing.assert_array_equal(f[0, :, 2], [24, 0, 0])
        np.testing.assert_array_equal(f[1, :, 2], [0, 12, 12])
        np.testing.assert_array_equal(f[1, :, 1], [0, -60, 60])

    def test_timing(self):
        plan = {"target": 0.0, "cruise": 0.3}
        report = {"steps": 876, "brake_sample": 250, "stop_sample": 500, "status": "stopped"}
        speed = np.array([0.3 * replay.ramp(k) * (1 - replay.ramp(k - 250)) for k in range(877)])
        samples = np.arange(0, 876, 5)
        rows = [{"speed": speed[k + 1], "target": 0.0, "status": "stopped"} for k in samples]
        z = {
            "speed": speed[:-1],
            "sample_step": samples,
            "status": ["stopped"] * len(rows),
            "distances": np.zeros((len(rows), 2, 231)),
        }
        replay.drive(z, report, rows, plan)
        with self.assertRaisesRegex(ValueError, "sample_step"):
            replay.drive(dict(z, sample_step=samples + 1), report, rows, plan)
        with self.assertRaisesRegex(ValueError, "speed"):
            replay.drive(dict(z, speed=speed[1:]), report, rows, plan)
        rows[0]["speed"] = speed[0]
        with self.assertRaisesRegex(ValueError, "next speed"):
            replay.drive(z, report, rows, plan)

    def test_tamper(self):
        for name, delta in (
            ("xpos", 1e-6),
            ("qfrc_constraint", 0.01),
            ("contact_friction", 0.01),
            ("final_qvel", 0.001),
        ):
            expected = np.zeros(3)
            copy = expected.copy()
            copy[0] += delta
            with self.assertRaisesRegex(ValueError, name):
                replay.same(name, copy, expected, 3)
