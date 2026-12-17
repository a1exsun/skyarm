"""Planning checks for the two-arm press. Models are compiled and posed on private data, never stepped."""

import unittest

import mujoco as m
import numpy as np

from sim import nero, nero_press


class Press(unittest.TestCase):
    def test_tools_mirror_and_face_the_box(self):
        arm = nero_press.Arm()
        for name in ("b7_mu052", "large_mu052"):
            length, width, _, _, height, _ = nero_press.BOXES[nero_press.RUNS[name][0]]
            goal = nero_press.plan(name)["goal"]
            at = round(8.5 / nero_press.DT)  # end of the press phase
            for side, sign, q in (("left", 1, goal[at, :7]), ("right", -1, goal[at, 8:15])):
                tip, turn, _, _ = arm.pose(q)
                want = np.array([nero_press.STOP, sign * width / 2, height]) - nero.MOUNTS[side][0]
                np.testing.assert_allclose(tip, nero_press.local(side, want), atol=1e-6)
                np.testing.assert_allclose(turn[:, 0], nero_press.local(side, (0, -sign, 0)), atol=1e-6)
                # A level slide keeps box weight off the 10 N finger drive.
                self.assertLess(abs(turn[2, 2]), 1e-6)
            self.assertLess(0.0535 + 0.0035, length / 2)

    def test_feedforward_balances_press_and_weight(self):
        arm, planned = nero_press.Arm(), nero_press.plan("b7_mu052")
        at = round(20 / nero_press.DT)  # inside the hold
        np.testing.assert_allclose(planned["press"][at], 60)
        np.testing.assert_allclose(planned["carry"][at].sum(), 2.5 * 9.81)
        for k, inward in ((0, -1), (8, 1)):
            q = planned["goal"][at, k : k + 7]
            _, _, jac, load = arm.pose(q)
            torque = arm.gain * (planned["ctrl"][at, k : k + 7] - q) - load
            side = nero.SIDES[k // 8]
            force = nero_press.local(side, np.array([0, inward * 60, 2.5 * 9.81 / 2]))
            np.testing.assert_allclose(torque, jac[:3].T @ force, atol=1e-9)

    def test_controls(self):
        free = nero_press.plan("b7_nopress")
        self.assertFalse(free["press"].any())
        drop = nero_press.plan("b7_withdraw")
        np.testing.assert_allclose(drop["press"][-1], [0, 60])
        same = round(12.5 / nero_press.DT)
        np.testing.assert_array_equal(drop["ctrl"][:same], nero_press.plan("b7_mu052")["ctrl"][:same])

    def test_only_fingertips_meet_the_box(self):
        """Sampled every 50 ms with the box on its planned path, nothing else touches box, belt or arm."""
        for name in ("b7_mu052", "large_mu052", "b7_withdraw"):
            planned = nero_press.plan(name)
            model = nero.Station(nero_press.scene(name)).model
            data = m.MjData(model)
            kind = nero_press.BOXES[nero_press.RUNS[name][0]]
            slots = [model.joint(f"{s}_joint{i}").qposadr[0] for s in nero.SIDES for i in range(1, 8)]
            fingers = [model.joint(f"{s}_gripper_joint{i}").qposadr[0] for s in nero.SIDES for i in (1, 2)]
            start = model.joint("feed_000_free").qposadr[0]
            for k in range(0, len(planned["goal"]), 25):
                arms = np.delete(planned["goal"][k], [7, 15])
                height = kind[2] / 2 + 0.0002 + planned["tip"][k, 1] - kind[4]
                data.qpos[slots] = arms  # policy: allow B2 private -- static pose only
                data.qpos[fingers] = 0.05, -0.05, 0.05, -0.05  # policy: allow B2 private -- static pose only
                data.qpos[start + 2] = height  # policy: allow B2 private -- static pose only
                m.mj_forward(model, data)
                for c in data.contact:
                    names = {model.body(model.geom_bodyid[g]).name for g in c.geom}
                    self.assertIn("feed_000", names, (name, k, names))
                    self.assertTrue(all(n in ("feed_000", "world") or "gripper_link" in n for n in names), names)
                    self.assertLess(-c.dist, 1e-4)

    def test_fingertip_face(self):
        turn, origin = np.eye(3), np.zeros(3)
        self.assertTrue(nero_press.on_face(np.array([0.01, 0.0009, 0.0035]), turn[1], origin, turn))
        self.assertFalse(nero_press.on_face(np.array([0.01, 0, 0.0035]), -turn[1], origin, turn))  # pulls
        self.assertFalse(nero_press.on_face(np.array([0.0108, 0.0008, 0.0035]), turn[1], origin, turn))  # past a corner
        self.assertFalse(nero_press.on_face(np.array([0.01, -0.02, 0.0035]), turn[1], origin, turn))  # finger side
        self.assertFalse(nero_press.on_face(np.array([0, 0, 0.0035]), turn[2], origin, turn))


if __name__ == "__main__":
    unittest.main()
