import unittest

import numpy as np

from validation.mixed import crossing, deformation, extent, obstructed, rotation, validate


class Audit(unittest.TestCase):
    def test_fake_soft(self):
        ref = np.array([[0.0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]])
        rot = rotation(np.array([[0.5, 0.5, 0.5, 0.5]]))[0]
        nodes = np.array([ref, ref @ rot - 0.1])
        core = np.array([[0.2, 0.3, 0.1]])
        cargo = np.vstack([core, core @ rot - 0.1])
        rms, rel, _ = deformation(nodes, cargo, 0)
        self.assertLess(max(rms.max(), rel.max()), 1e-9)
        nodes[1, 0, 2] -= 0.01
        self.assertGreater(deformation(nodes, cargo, 0)[0][1], 1)

    def test_moving_cargo(self):
        nodes = np.zeros((2, 4, 3))
        nodes[:, :3] = np.eye(3)
        rms, rel, _ = deformation(nodes, np.array([[0.0, 0, 0], [0.002, 0, 0]]), 0)
        self.assertAlmostEqual(rms.max(), 0)
        self.assertAlmostEqual(rel[1], 2)

    def test_crossing(self):
        self.assertEqual(crossing(np.array([0.0, 0.2, 0.1, 0.4])), 1)
        self.assertIsNone(crossing(np.array([0.3, 0.1, 0.2])))
        self.assertIsNone(crossing(np.array([0.1, 0.12])))

    def test_cylinder(self):
        rot = rotation(np.array([[0.5, 0.5, 0.5, 0.5]]))
        np.testing.assert_allclose(extent(rot, [0.03, 0.21]), [[0.21, 0.03, 0.03]])

    def test_tamper(self):
        with self.assertRaisesRegex(ValueError, "clock"):
            validate(dict(t=np.array([0, 0.002])))
        with self.assertRaisesRegex(ValueError, "quaternion"):
            rotation(np.array([[1.0, 0, 1, 0]]))

    def test_neighbour(self):
        half = np.array([0.1, 0.08, 0.05])
        target = np.array([0.0, 0.0, 0.01])
        self.assertTrue(obstructed(target, np.array([0.0, -0.2, 0.05]), np.eye(3), half))
        self.assertFalse(obstructed(target, np.array([0.15, -0.2, 0.05]), np.eye(3), half))
        self.assertFalse(obstructed(target, np.array([0.0, 0.2, 0.05]), np.eye(3), half))
