"""Pure XML and geometry tests without simulation."""

import unittest
from xml.etree import ElementTree as ET

from sim import feed_rail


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
