import unittest
from xml.etree import ElementTree as ET

import numpy as np

from validation.nero import (
    WEIGHT,
    assess,
    check_model,
    contacts,
    hold_metrics,
    lower_clearance,
    press_loads,
    press_motion,
    return_metrics,
    tip_face,
    world_wrench,
)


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


class Press(unittest.TestCase):
    def setUp(self):
        self.x = np.zeros((500, 7, 3))
        self.x[:, :, 2] = 0.21
        self.x[:, [2, 3], 1] = 0.125
        self.x[:, [5, 6], 1] = -0.125
        self.r = np.tile(np.eye(3), (500, 7, 1, 1))
        self.normal = np.full((500, 4), 20.0)
        self.support = np.zeros(500, bool)
        self.velocity = np.zeros((500, 3))

    def metrics(self):
        motion = press_motion(self.x, self.r, np.array([0.175, 0.125, 0.1]))
        return hold_metrics(
            motion, self.x[:, 0], self.normal, np.ones((500, 4)), self.support, self.velocity, 4, 1, 500
        )

    def test_tip_face(self):
        points = np.array([[0, 0, 0.003], [0, -0.01, 0.003], [0.012, 0, 0.003], [0, 0, 0.003]])
        normal = np.array([[0.0, 1, 0]] * 3 + [[0, -1, 0]])
        np.testing.assert_equal(tip_face(points, normal), [True, False, False, False])

    def test_press_roll(self):
        a = 0.02
        self.r[-1, 0] = [[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]]
        self.assertIn("slip", self.metrics()["failed"])

    def test_common_drift(self):
        self.x[-1, :, 2] -= 0.02
        m = self.metrics()
        self.assertLess(max(m["tip_wrist_mm"]), 1e-10)
        self.assertIn("clearance", m["failed"])

    def test_missing_tip(self):
        self.normal[45, 3] = 0
        self.assertIn("four_tips", self.metrics()["failed"])

    def test_release_penetration(self):
        self.normal[250:] = 0
        height = np.zeros(500)
        height[300] = -0.002
        result = return_metrics(
            height, np.zeros(500), self.x[:, 0], self.normal, np.ones(500), self.support, self.velocity, 250, 1
        )
        self.assertEqual(result["failed"], ["penetration"])

    def test_uneven_tips(self):
        self.x[:, 2, 2] += 0.01
        self.x[100, 2, 2] += 0.002
        self.x[100, 3, 2] -= 0.002
        self.assertIn("slip", self.metrics()["failed"])

    def test_press_wrench_and_palm(self):
        d = dict(
            contact_step=np.array([1, 2, 3]),
            contact_geom=np.array([[47, 1], [1, 47], [45, 1]]),
            contact_frame=np.array([[[0, 1, 0], [0, 0, 1], [1, 0, 0]], [[0, -1, 0], [0, 0, 1], [-1, 0, 0]], np.eye(3)]),
            contact_pos=np.tile([0.005, -0.125, 0.213], (3, 1)),
            contact_dist=np.zeros(3),
            contact_force=np.array([[10, 2, 0, 0, 0, 0], [10, -2, 0, 0, 0, 0], [7, 0, 0, 0, 0, 0]]),
            contact_friction=np.ones((3, 5)),
        )
        a = press_loads(d, self.x, self.r)
        np.testing.assert_allclose(a["lift"][1:3, 2], 2)
        np.testing.assert_allclose(a["moment"][1:3, 2], 0.05)
        self.assertEqual(a["forbidden"], [[45, 1]])
        self.assertFalse(a["push"][3].any())
