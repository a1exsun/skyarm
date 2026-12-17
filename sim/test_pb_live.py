import unittest
from xml.etree import ElementTree as ET

import numpy as np

from sim import pb_live as pb


class Live(unittest.TestCase):
    def test_inputs(self):
        base = ET.fromstring(pb.scene(500, 1))
        fine = ET.fromstring(pb.scene(250, 1))
        self.assertEqual(fine.find("option").get("timestep"), ".00025")
        fine.find("option").set("timestep", ".0005")
        self.assertEqual(ET.tostring(base), ET.tostring(fine))
        world = ET.fromstring(pb.scene(500, 5))
        self.assertEqual(len(world.findall("worldbody/body")), 525)
        self.assertEqual(len(world.findall("deformable/flex")), 10)
        for t in world.findall("tendon/spatial"):
            self.assertEqual(len({s.get("site").rsplit("_", 1)[0] for s in t}), 1)
        for bad in ((250, 5), (1000, 1), (500, 4)):
            with self.assertRaises(ValueError):
                pb.scene(*bad)
        self.assertEqual([x[-1] for x in pb.PLAN.values()], [0, 0, 0, 0, 4])

    def test_witness(self):
        self.assertFalse(pb.identical(np.array([0.0]), np.array([-0.0])))
        tri = np.array([[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]])
        np.testing.assert_allclose(pb.face_distance(tri, np.array([[0.2, 0.2, 0.1]])), 0.1)
        np.testing.assert_allclose(pb.face_distance(tri, np.array([[2.0, 0.0, 0.0]])), 1.0)
        shell = np.array([[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]])
        nodes = np.array(
            [[0.0, 0.0, 0.0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [0.1, 0.1, 0.1], [0.2, 0.1, 0.1], [0.1, 0.2, 0.1]]
        )
        frames = np.stack([nodes, nodes, nodes])
        frames[1, 6, 1] = 2
        frames[2, 4:] += 2
        self.assertEqual(pb.crossed(frames, shell, np.array([[4, 5, 6]])).tolist(), [False, True, True])
