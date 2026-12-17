"""Static tests: pure functions only. They import MuJoCo but never build a scene or step the simulation.

Usage: .venv/bin/python -m unittest test_static -v
"""

import unittest
from types import SimpleNamespace

import check_contacts
import experiments
import numpy as np
import runtime
import skills
import sweep


class Static(unittest.TestCase):
    def test_series_plan(self):
        trials = [experiments.perturbation(i) for i in range(10)]
        self.assertEqual(len(set(trials)), 10)
        self.assertEqual(set(y for y, _ in trials), {-0.005, 0.005})
        with self.assertRaises(ValueError):
            experiments.perturbation(10)
        self.assertEqual(experiments.coverage_angles(0.35)[:2], (90, -90))
        self.assertEqual(experiments.coverage_angles(0.22)[0], 0)
        self.assertAlmostEqual(experiments.rotation_deg(skills._Ry(np.radians(179)), skills._Ry(np.radians(-179))), 2.0)

    def test_series_limits(self):
        probe = experiments.Special.__new__(experiments.Special)
        probe.trial = 0
        probe.frames = 5
        probe.nearest = (2, "pad", "rim")
        for kind, angle, gap, expected in (
            ("B8", 3.0, 0.01, True),
            ("B8", 3.01, 0.01, False),
            ("B9", 0.0, 0.01, True),
            ("B9", 0.0, 0.00999, False),
        ):
            probe.angle, probe.gap = angle, gap
            report = {"scenario": kind + "_test", "success": True, "parcel_up_axis_z": -1}
            probe.finish(report, [])
            self.assertEqual(report["success"], expected)
        probe.frames = 0
        for camera in ("scan_side", "scan_bottom"):
            report = {"scenario": "B7_test", "success": True}
            probe.finish(report, [{"camera": camera, "status": "ok", "texts": ["SA77310429"]}])
            self.assertEqual(report["success"], camera == "scan_bottom")

    def test_rest(self):
        pos = np.zeros((501, 3))
        q = np.tile([1.0, 0, 0, 0], (501, 1))
        q[10] *= -1
        self.assertTrue(check_contacts.rest_window(pos, q, 0.002)["ok"])
        pos[1, 0] = 0.00002
        self.assertFalse(check_contacts.rest_window(pos, q, 0.002)["ok"])
        pos[1, 0] = 0
        q[-1] = [0, 1, 0, 0]
        self.assertFalse(check_contacts.rest_window(pos, q, 0.002)["ok"])
        with self.assertRaises(ValueError):
            check_contacts.rest_window(pos[:500], q[:500], 0.002)

    def test_depth(self):
        stat = experiments.Depth()
        stat.observe(1, 0.002, 1, 5, 0)
        self.assertFalse(stat.fails("right_pad_a"))
        self.assertTrue(stat.fails("right_finger_a_link"))
        for force in [2, 8]:
            stat.observe(2, 0.002, 1.01, force, -1)
        self.assertTrue(stat.fails("bin_A_floor"))
        self.assertEqual((stat.peak_t, stat.over_s, stat.duration_s, stat.peak_n), (0.002, 0.002, 0.004, 8))

    def test_minjerk_times_monotone_and_ends_at_T(self):
        t = skills._minjerk_times(10, 2.0)
        self.assertTrue(np.all(np.diff(t) > 0))
        self.assertAlmostEqual(t[-1], 2.0, places=6)

    def test_slerp_halfway_rotation(self):
        Rz = np.array([[0.0, -1, 0], [1, 0, 0], [0, 0, 1]])  # 90 deg about z
        half = skills._slerp(np.eye(3), Rz, 0.5)
        self.assertAlmostEqual(skills._log(half)[0], np.pi / 4, places=6)

    def test_traj_minjerk_single_segment(self):
        tr = runtime.Traj(0.0, np.array([0.0, 1.0]), np.array([[0.0] * 6, [1.0] * 6]))
        q, done = tr(0.5)
        self.assertAlmostEqual(q[0], 0.5, places=9)
        self.assertFalse(done)
        self.assertTrue(tr(1.5)[1])

    def test_tilt_ok_rejects_wrist_flip(self):
        down = np.array([0.0, 0, -1])
        flip = [np.array([np.sin(a), 0, -np.cos(a)]) for a in np.linspace(0, np.pi / 2, 5)] + [down]
        self.assertFalse(sweep.tilt_ok(np.array(flip), down, down))
        self.assertTrue(sweep.tilt_ok(np.array([down] * 6), down, down))

    def test_plain_converts_numpy(self):
        out = runtime._plain({"a": np.arange(3), "b": [np.float64(1.5)], "c": (np.int64(2),)})
        self.assertEqual(out, {"a": [0, 1, 2], "b": [1.5], "c": [2]})

    def test_grip_frame_right_handed(self):
        R = skills.grip_frame((-1, 0, 0), (0, 0, 1))
        self.assertAlmostEqual(np.linalg.det(R), 1.0, places=9)
        self.assertTrue(np.allclose(R[:, 2], [-1, 0, 0]))


class SweepGeometry(unittest.TestCase):
    """Static collision queries on the planning model (no stepping)."""

    @classmethod
    def setUpClass(cls):
        import scene

        cls.scene, cls.sw = scene, sweep.Sweep()

    def test_short_pitch_branch(self):
        # Commanded side-grasp pose from the failed 210 mm run. No physics state writes.
        q = np.array([3.12394806, -1.06959446, 2.25556484, -4.14917634, 0.01833879, 4.52649686])
        sim = SimpleNamespace(model=self.sw.m, data=SimpleNamespace(ctrl=q), arm_act={"left": slice(None)})
        events = []
        sim.event = lambda kind, arm, data: events.append(data)
        cell = skills.Cell(sim)
        arm = cell.ik["left"]
        p, R = arm.fk(q)
        target = skills._Ry(np.pi / 2) @ R
        self.assertIsNone(cell.linear_ik("left", p - [0.05, 0, 0], target))
        self.assertEqual(events[-1]["at"], 11 / 32)
        shifted = p + [0.04, 0, 0]
        seed, ok, *_ = arm.solve(shifted, R, q)
        self.assertTrue(ok)
        sim.data.ctrl = seed
        path, _, _ = cell.linear_ik("left", shifted - [0.05, 0, 0], target)
        self.assertLess(path[-1, 4], 0)
        cell.hold("left", (0.21, 0.17, 0.09), [0.025, 0, 0.045])
        self.assertIsNone(cell.sweep.check("left", path, np.array(self.scene.HOME["right"])))

    def test_home_is_clear(self):
        H = self.scene.HOME
        self.assertIsNone(self.sw.check("left", [np.array(H["left"])], np.array(H["right"])))

    def test_oversized_phantom_hits(self):
        H = self.scene.HOME
        self.sw.hold("left", (0.35, 0.25, 0.22), (0, 0, 0.30))  # bottom 0.41 m below the ready TCP: into the belt
        try:
            bad = self.sw.check("left", [np.array(H["left"])], np.array(H["right"]))
        finally:
            self.sw.hold("left", None)
        self.assertIsNotNone(bad)
        self.assertIn("phantom_left", bad["pair"])


if __name__ == "__main__":
    unittest.main()
