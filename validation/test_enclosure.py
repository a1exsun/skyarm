import unittest

import numpy as np

from validation.enclosure import distance, edge_evidence, intrusion, local, winding


def shell(top):
    """Cube with an adjustable inward fold on its roof."""
    p = np.array(
        [
            [-1, -1, -1],
            [1, -1, -1],
            [1, 1, -1],
            [-1, 1, -1],
            [-1, -1, 1],
            [1, -1, 1],
            [1, 1, 1],
            [-1, 1, 1],
            [0, 0.6, top],
        ],
        float,
    )
    faces = [[0, 2, 1], [0, 3, 2]]
    for i in range(4):
        j = (i + 1) % 4
        faces.extend([[i, j, j + 4], [i, j + 4, i + 4], [i + 4, j + 4, 8]])
    return p[faces]


class Enclosure(unittest.TestCase):
    def test_all_corners_inside_but_edge_out(self):
        tri = shell(0.65)
        h = np.array([0.8, 0.6, 0.8])
        data = edge_evidence(tri, h)
        np.testing.assert_allclose(data["corners"], 1)
        self.assertEqual(intrusion(tri, h).sum(), 3)
        self.assertEqual(len(data["outside"]), 1)
        self.assertGreater(data["outside"][0]["length_mm"], data["outside"][0]["midpoint_distance_mm"])

    def test_control_and_tangent(self):
        tri = shell(1)
        self.assertFalse(intrusion(tri, np.ones(3)).any())
        self.assertAlmostEqual(winding(tri, np.zeros(3)), 1)
        self.assertAlmostEqual(winding(tri, [3, 0, 0]), 0)
        self.assertAlmostEqual(distance(tri, np.array([0, 0, 1.2])), 0.2)

    def test_no_corner_or_edge_in_face(self):
        tri = np.array([[[-4, -3, 0], [4, -3, 0], [0, 4, 0]]], float)
        self.assertTrue(intrusion(tri, np.ones(3))[0])
        self.assertFalse(intrusion(tri + np.array([4.95, 4.95, 0]), np.ones(3))[0])

    def test_transform(self):
        p = np.array([[3.0, 4, 5]])
        q = np.array([[0.5, 0.5, 0.5, 0.5]])
        np.testing.assert_allclose(local(np.array([[[3.0, 5, 5]]]), p, q), [[[1, 0, 0]]])
