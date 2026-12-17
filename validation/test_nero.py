import unittest
from xml.etree import ElementTree as ET

import numpy as np

from validation.nero import WEIGHT, assess, check_model, contacts, lower_clearance, world_wrench


class Nero(unittest.TestCase):
    def setUp(self):
        n = 5500
        self.data = dict(
            start=250,
            clearance=np.zeros(n),
            position=np.zeros((n, 3)),
            relative=np.zeros((n, 3)),
            velocity=np.zeros((n, 3)),
            forces=np.zeros((n, 2, 3)),
            grip=np.zeros((n, 2)),
            table=np.full(n, WEIGHT),
            external=np.zeros(n, bool),
            neighbor=np.zeros(n, bool),
            depth=np.zeros(n),
        )
        self.data["clearance"][250:-250] = 0.03
        self.data["forces"][250:-250, :, 2] = WEIGHT / 2
        self.data["grip"][250:-250] = 4
        self.data["table"][250:-250] = 0

    def test_still_supported(self):
        self.assertFalse(assess(**self.data)["failures"])
        self.data["table"][250:] = WEIGHT
        self.assertIn("lifted", assess(**self.data)["failures"])

    def test_external_support(self):
        self.data["external"][2000] = True
        self.assertIn("external", assess(**self.data)["failures"])

    def test_neighbor(self):
        self.data["neighbor"][300] = True
        self.assertIn("neighbor", assess(**self.data)["failures"])

    def test_side_force(self):
        self.data["forces"][:, :, 2] = 0
        self.assertIn("load", assess(**self.data)["failures"])

    def test_contact_sign(self):
        basis = np.tile(np.eye(3), (2, 1, 1))
        f, m = world_wrench(basis, np.ones((2, 6)), np.array([0, 1]))
        np.testing.assert_equal(f[0], -f[1])
        np.testing.assert_equal(m[0], -m[1])

    def test_tilted_bottom(self):
        rot = np.array([[[1, 0, 0], [0, 1, -1], [0, 1, 1]]], float)
        rot[:, 1:] /= np.sqrt(2)
        for kind in ["box", "cylinder"]:
            self.assertAlmostEqual(lower_clearance(np.array([[0, 0, 0.06]]), rot, 0, kind)[0], 0.06 - 0.03 * np.sqrt(2))

    def test_slip_and_return(self):
        self.data["relative"][2500, 1] = 0.0011
        self.data["table"][-2] = 0
        self.assertEqual(assess(**self.data)["failures"], ["slip", "returned"])

    def test_stock_mutations(self):
        scene = """<mujoco><option timestep="0.002"/><worldbody>
          <geom name="feed_belt" type="box" pos="0 0 -.02" size="1 .36 .02" friction="1 .005 .0001"/>
          <body name="feed_000" pos="0 0 .0302"><freejoint name="feed_000_free"/>
          <geom name="feed_000" type="box" size=".03 .03 .03" mass=".18" friction="1 .005 .0001"/>
          </body></worldbody></mujoco>"""
        check_model(ET.fromstring(scene))
        for text in (
            '<actuator><motor joint="feed_000_free"/></actuator>',
            '<equality><connect body1="feed_000" anchor="0 0 0"/></equality>',
            '<contact><exclude body1="feed_000" body2="world"/></contact>',
        ):
            with self.assertRaises(ValueError):
                check_model(ET.fromstring(scene.replace("</mujoco>", text + "</mujoco>")))
        for source, target in [
            ("freejoint", "joint"),
            (".18", ".15"),
            (".03 .03 .03", ".04 .03 .025"),
            ("0 0 -.02", ".5 0 -.02"),
            ("</body>", '<inertial mass="1"/></body>'),
        ]:
            with self.assertRaises(ValueError):
                check_model(ET.fromstring(scene.replace(source, target)))

    def test_empty(self):
        self.data["grip"][:] = 0
        self.assertIn("both", assess(**self.data)["failures"])
        with self.assertRaises(ValueError):
            assess(**dict(self.data, position=self.data["position"][:-1]))

    def test_contact_roles(self):
        labels = ["feed_000", "left_gripper_link1", "left_link7", "feed_001", "feed_belt"]
        trace, _, _, _ = contacts(
            4,
            np.arange(4),
            np.array([[0, 1], [0, 2], [0, 3], [1, 4]]),
            np.zeros(4),
            np.tile(np.eye(3), (4, 1, 1)),
            np.ones((4, 6)),
            labels,
            "left",
            np.tile(np.eye(3), (4, 2, 1, 1)),
        )
        self.assertTrue(trace["external"].all())
        self.assertTrue(trace["neighbor"][2])
        self.assertFalse(trace["grip"].any())
