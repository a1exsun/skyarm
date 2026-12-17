import unittest

import numpy as np

from validation.pick import bits, layer_points, public, relative_motion, runs, section, surface, trigger


class Pick(unittest.TestCase):
    def test_disjoint_grips(self):
        self.assertEqual(runs([True, True, False, True]).tolist(), [[0, 2], [3, 4]])
        self.assertEqual(runs([False]).tolist(), [])

    def test_joint_turn(self):
        r = np.tile(np.eye(3), (2, 2, 1, 1))
        r[1] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
        x = np.zeros((2, 2, 3))
        x[0, 0, 0] = x[1, 0, 1] = 1
        self.assertEqual(relative_motion(x, r, [1]), dict(mm=[0], deg=[0]))
        r[1, 0] = np.eye(3)
        self.assertEqual(relative_motion(x, r, [1]), dict(mm=[0], deg=[90]))

    def test_trigger(self):
        event = dict(geometry_step=5, trigger_step=6, delivery_step=6)
        shot = dict(t=0.012, geometry_t=0.01)
        trigger(5, shot, event)
        with self.assertRaises(ValueError):
            trigger(5, shot, event | dict(delivery_step=7))
        with self.assertRaises(ValueError):
            trigger(5, shot | dict(geometry_t=0.012), event)

    def test_public(self):
        receipt = {"status", "speed", "distances", "velocity", "center", "target"}
        keys = {"rgb", "depth", "focal"}
        public(keys, receipt)
        with self.assertRaises(ValueError):
            public(keys | {"id"}, receipt)
        with self.assertRaises(ValueError):
            public(keys, receipt | {"qpos"})

    def test_bits(self):
        x = np.zeros((66, 3))
        y = x.copy()
        y[-1, 0] = -0.0
        self.assertFalse(bits(x, y))
        self.assertTrue(bits(y, y.copy()))

    def test_slice_not_translation(self):
        angle = 0.01
        turn = np.array([[np.cos(angle), 0, np.sin(angle)], [0, 1, 0], [-np.sin(angle), 0, np.cos(angle)]])

        def center(z):
            beams = section([0.001, 0, z], turn)
            hit = np.flatnonzero(beams[0] >= 0)
            return hit.mean()

        self.assertGreater(abs(center(0.0351) - center(0.034)), 2)

    def test_empty_not_identity(self):
        first = section([0, 0, 0.1], np.eye(3))
        second = section([0.05, 0.1, 0.1], np.eye(3))
        np.testing.assert_array_equal(first, second)
        self.assertTrue((first == -1).all())

    def test_nearest(self):
        tri = np.array([[-0.02, 0, 0.01], [0.02, 0, 0.01], [0, 0, 0.05]])
        mesh = np.stack([tri + [0, 0.1, 0], tri - [0, 0.2, 0]])
        np.testing.assert_allclose(surface(mesh)[:, 4, 3], [0.159, 0.259])
        np.testing.assert_equal(surface(mesh), surface(mesh[::-1]))

    def test_disjoint(self):
        a = np.full((1, 2, 31, 7), -1.0)
        a[:, :, 1, :3] = 0.33
        np.testing.assert_allclose(layer_points(a, 0), [[-0.016, 0, 0.007]])
        a[:, :, 1, 4:] = 0.33
        with self.assertRaises(ValueError):
            layer_points(a, 0)
        with self.assertRaises(ValueError):
            layer_points(a, 0.1)
