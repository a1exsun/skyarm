"""Static compilation, no steps. Interlocks consume synthetic public readings."""

import unittest

import numpy as np

from sim import nero_index as idx


class Index(unittest.TestCase):
    def test_drive(self):
        model = idx.spec().compile()
        idx.validate(model)
        bad = idx.spec()
        bad.actuator(idx.DRIVE).target = "left_joint1"
        with self.assertRaises(ValueError):
            idx.validate(bad.compile())
        self.assertEqual(model.body("receiver_rack").mass[0], 100)
        self.assertAlmostEqual(model.geom("feed_belt").pos[0] + model.geom("feed_belt").size[0], 0.09)
        for lane in idx.LANES:
            g = model.geom("receive_" + lane)
            self.assertAlmostEqual(g.pos[1] + idx.target(lane), 0.0)
            self.assertAlmostEqual(g.pos[0] - g.size[0], 0.11)
            self.assertAlmostEqual(g.pos[2] + g.size[2], 0.0)
        data = idx.m.MjData(model)
        idx.m.mj_fwdPosition(model, data)
        np.testing.assert_allclose(idx.curtain(model, data, 0), 0.555)

    def test_gate(self):
        enc = np.zeros(30)
        rays = np.full((5, 48), 0.555)
        belts = np.zeros(5)
        self.assertEqual(idx.inhibit(enc, rays, False, belts), "")
        self.assertEqual(idx.request("C", "Q", enc, rays, False, belts), ("Q", ""))
        with self.assertRaises(ValueError):
            idx.controls("A", True, 3000, enc, rays, 124)
        for i, lane in enumerate(idx.LANES):
            enc[0] = idx.target(lane)
            rays[i, 4] = 0.3
            self.assertEqual(idx.inhibit(enc, rays, False, belts), "occupied")
            self.assertEqual(idx.request(lane, idx.LANES[i - 1], enc, rays, False, belts), (lane, "occupied"))
            self.assertTrue(idx.permit(lane, enc, rays, True, True))
            self.assertFalse(idx.permit(lane, enc, rays, False, True))
            self.assertFalse(idx.permit(lane, enc, rays, True, False))
            self.assertFalse(idx.permit(idx.LANES[i - 1], enc, rays, True, True))
            rays[i, 4] = 0.555
        enc[6] = 0.1
        self.assertEqual(idx.inhibit(enc, rays, False, belts), "arm")
        enc[6] = 0
        self.assertEqual(idx.inhibit(enc, rays, True, belts), "busy")
        rays[0, 0] = -1
        self.assertEqual(idx.inhibit(enc, rays, False, belts), "sensor")
        with self.assertRaises(ValueError):
            idx.target("X")

    def test_command(self):
        for lane in idx.LANES:
            phases, command, speed = idx.program(lane, True)
            self.assertEqual(phases["hold"][1] - phases["hold"][0], 5000)
            self.assertLessEqual(abs(command[:, 7]).max(), 0.0460001)
            self.assertLess(abs(np.diff(command[:, 7])).max() / idx.DT, 0.1)
            self.assertLess(abs(np.diff(command[:, 16])).max() / idx.DT, 0.57)
            self.assertAlmostEqual(command[-1, 16], idx.target(lane))
            self.assertFalse(speed[: phases["convey"][0]].any())
            np.testing.assert_allclose(speed.sum(0) * idx.DT, 0.3 * np.eye(5)[idx.LANES.index(lane)])
        _, denied, zero = idx.program("Q", False)
        np.testing.assert_array_equal(denied, command)
        self.assertFalse(zero.any())


if __name__ == "__main__":
    unittest.main()
