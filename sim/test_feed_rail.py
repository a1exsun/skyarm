"""Pure XML and geometry tests without simulation."""

import unittest
from xml.etree import ElementTree as ET

import numpy as np

from sim import feed_rail, feed_rail_score


class Rails(unittest.TestCase):
    def test_only_fixed_boxes(self):
        scene = '<mujoco><worldbody><geom name="belt" /><body name="parcel"><freejoint /></body></worldbody></mujoco>'
        root = ET.fromstring(feed_rail.guarded(scene))
        world = root.find("worldbody")
        for body, sign in zip(list(world)[-2:], (-1, 1), strict=True):
            self.assertEqual([child.tag for child in body], ["geom"])
            self.assertEqual(body[0].get("type"), "box")
            x, y, z = map(float, body.get("pos").split())
            a, b, c = map(float, body[0].get("size").split())
            self.assertEqual((x - a, x + a), (-20, 1))
            self.assertAlmostEqual(sign * y - b, 0.352)
            self.assertAlmostEqual(sign * y + b, 0.358)
            self.assertLess(sign * y + b, 0.359)
            self.assertAlmostEqual(z - c, 0.008)
            self.assertAlmostEqual(z + c, 0.045)
            self.assertLess(0.005, z - c)
            world.remove(body)
        self.assertEqual(ET.tostring(root, encoding="unicode"), scene)

    def test_optics(self):
        ray = feed_rail_score.blocked
        for x in np.arange(-110, 121) * 0.005:
            self.assertFalse(ray([x, -0.359, 0.005], [x, 0.359, 0.005]))
        for side in (-1, 1):
            for x in np.arange(-3, 4) * 0.008:
                levels = [
                    z
                    for z in [*range(2, 150, 5), 150]
                    if ray([x, 0.359 * side, z * 0.001], [x, -0.359 * side, z * 0.001])
                ]
                self.assertEqual(levels, [12, 17, 22, 27, 32, 37, 42])
        with self.assertRaises(ValueError):
            ray([0, 0.355, 0.015], [0, 0, 0])
        self.assertFalse(ray([0, 0, 1.4], [0, 0.350, 0]))
        self.assertTrue(ray([0, 0, 1.4], [0, 0.360, 0]))
        for x in (0.265, 0.335):
            for y in (-0.035, 0.035):
                self.assertTrue(ray([0.300, -0.402, 0.001], [x, y, 0.125]))

    def test_letter_under_rail(self):
        pos = np.array([[0, 0.270, 0.006], [0, -0.276, 0.006], [0, 0.27, 0.060]])
        rot = np.tile(np.eye(3), (3, 1, 1))
        np.testing.assert_allclose(feed_rail_score.low_edge(pos, rot), [0.3475, 0.3535, 0])
        rot[0] = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
        np.testing.assert_allclose(feed_rail_score.low_edge(pos, rot)[0], 0.276)
