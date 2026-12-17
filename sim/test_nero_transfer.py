"""No stepping. Check the two belt volumes and all four precomputed command streams."""

import unittest

import numpy as np

from sim import nero_transfer as tr


class Transfer(unittest.TestCase):
    def test_fixture(self):
        for name in tr.CASES:
            model = tr.nero.build(tr.scene(name), tr.MOUNTS).compile()
            self.assertEqual((model.nq, model.nv, model.nu), (25, 24, 16))
            self.assertEqual(model.opt.timestep, 0.002)
            for side, (pos, _) in tr.MOUNTS.items():
                np.testing.assert_allclose(model.body(side + "_base_link").pos, pos)
            for label, x0, x1 in (("feed_belt", -20, 0.09), ("receive_C", 0.11, 1.31)):
                belt = model.geom(label)
                np.testing.assert_allclose(belt.pos[0] + np.array([-1, 1]) * belt.size[0], [x0, x1])
                self.assertAlmostEqual(belt.pos[2] + belt.size[2], 0)
            for i in range(2):
                post = model.geom(f"post{i}")
                self.assertAlmostEqual(post.pos[2] + post.size[2], 0.15)
                self.assertEqual(post.contype[0], 1)
            self.assertLess(model.body("feed_000").pos[0] + model.geom("feed_000").size[0], 0.09)

    def test_program(self):
        for name in tr.CASES:
            phases, plan = tr.plan(name)
            h = slice(*phases["hold"])
            self.assertEqual(len(plan["ctrl"][h]), 5000)
            self.assertEqual(len(plan["ctrl"][slice(*phases["settle"])]), 250)
            self.assertFalse(plan["speed"][: phases["convey"][0]].any())
            self.assertAlmostEqual(plan["speed"].sum() * tr.DT, 0.30)
            self.assertLess(np.max(abs(np.diff(plan["goal"], axis=0))), 0.01)
            self.assertEqual(plan["ctrl"].shape, plan["goal"].shape)
            if name in ("b7", "large"):
                np.testing.assert_allclose(plan["press"][h], 60)
                np.testing.assert_allclose(plan["carry"][h], tr.parcel(name)[3] * 9.81 / 2)
            else:
                self.assertFalse(plan["press"].any())
                self.assertFalse(plan["ctrl"][h, 7 if name == "left" else 15].any())

    def test_revision(self):
        for name in tr.CASES:
            phases, a = tr.plan(name, "t02")
            original, b = tr.plan(name)
            start = phases["raise" if name in tr.nero.SIDES else "release"][0]
            np.testing.assert_array_equal(a["ctrl"][:start], b["ctrl"][:start])
            for stage in ("hold", "release", "settle", "convey", "stop"):
                self.assertEqual(np.diff(phases[stage])[0], np.diff(original[stage])[0])
            speed = abs(np.diff(a["goal"], axis=0) / tr.DT).reshape(-1, 8)
            self.assertLess(speed[:, :7].max(), 5)
            self.assertLess(speed[:, 7].max(), 3)
            if name in tr.nero.SIDES:
                np.testing.assert_allclose(a["carry"][slice(*phases["hold"])], 0.18 * 9.81)
                self.assertFalse(a["press"].any())
            else:
                self.assertEqual(phases, original)
                target = a["goal"][phases["settle"][0], :7]
                before = b["goal"][phases["settle"][0], :7]
                arm = tr.press.Arm()
                np.testing.assert_allclose(arm.pose(target)[0] - arm.pose(before)[0], [0.01, 0, 0], atol=1e-6)
        points = np.array([[0, -0.005, 0], [0, -0.018061, 0], [0, -0.015555, 0]])
        np.testing.assert_array_equal(tr.pad(points, np.tile([0, 0, -1], (3, 1))), [True, False, False])


if __name__ == "__main__":
    unittest.main()
