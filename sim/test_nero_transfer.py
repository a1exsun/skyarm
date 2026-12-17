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


if __name__ == "__main__":
    unittest.main()
