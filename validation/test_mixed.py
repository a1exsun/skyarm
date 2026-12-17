import unittest

import numpy as np

from validation.mixed import (
    arrival,
    attempts,
    check_motion,
    comparisons,
    crossing,
    deformation,
    diversity,
    extent,
    matched,
    obstructed,
    rotation,
    validate,
)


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

    def test_ledger(self):
        plan = dict(stem="s", status="planned")
        done = dict(stem="s", status="done")
        for events in ([plan, plan], [plan, done, done], [done]):
            with self.assertRaises(ValueError):
                attempts(events)
        a, b = attempts([plan, dict(stem="f", status="failed", error="outside")])
        self.assertEqual(a.keys() - b.keys(), {"s"})
        self.assertEqual(b["f"]["error"], "outside")

    def test_load(self):
        self.assertTrue(matched(6, 5.9))
        self.assertFalse(matched(6.08, 5.92))
        self.assertFalse(matched(12, 12))

    def test_snap(self):
        from xml.etree import ElementTree as ET

        xml = ET.fromstring('<mujoco><worldbody><body name="a"><freejoint/></body></worldbody></mujoco>')
        q = np.zeros((3, 7))
        q[:, 3] = 1
        d = dict(body_names=["a"], xpos=q[:, None, :3], xquat=q[:, None, 3:], qpos=q, qvel=np.zeros((3, 6)))
        self.assertEqual(check_motion(d, xml, 0.001), 0)
        q[0, 1] = 0.1
        with self.assertRaisesRegex(ValueError, "motion"):
            check_motion(d, xml, 0.001)
        q[0, 1] = 0
        q[0, 3:] = [0, 0, 0, 1]
        with self.assertRaisesRegex(ValueError, "motion"):
            check_motion(d, xml, 0.001)

    def test_duplicates_and_wrap(self):
        def sample(layout, yaw):
            row = dict(
                item="letter",
                entry_x=1,
                read_ms=10,
                entry_y=0,
                read_y=0,
                entry_yaw=yaw,
                read_yaw=yaw,
                entry_blocked=True,
                read_blocked=True,
            )
            return dict(layout=layout, substeps=1, arrival_ok=True, items=[row])

        result = diversity([sample("a", 0), sample("a", 70), sample("b", 180)])
        self.assertEqual(result["layouts"], 2)
        self.assertFalse(result["read"]["varied"])
        self.assertEqual(result["entry"]["span_mm_deg"]["letter"], [0, 0])

    def test_step_refinement(self):
        a = dict(layout="p", depth_mm=0.4, hold=dict(drop_mm=2))
        b = dict(layout="p", depth_mm=0.61, hold=dict(drop_mm=3.1))
        result = comparisons({"press_soft_500us": a, "press_soft_250us": b})["press_soft"]
        self.assertFalse(result["depth_ok"])
        self.assertFalse(result["drop_ok"])

    def test_partial_overhang(self):
        rot = rotation(np.array([[0.5, -0.5, 0.5, -0.5]]))
        edge = 0.34 + extent(rot, [0.03, 0.21])[0, 1]
        self.assertGreater(edge, 0.35)

    def test_ledger_order(self):
        events = [dict(stem="x", status=k) for k in ("planned", "started", "done", "audit")]
        self.assertIn("x", attempts(events)[1])
        with self.assertRaises(ValueError):
            attempts(events[:1] + events[2:])

    def test_false_arrival(self):
        force = np.ones(31)
        z = np.full(31, 0.03)
        edge = np.full(31, 0.2)
        bottom = np.zeros(31)

        def classify():
            return arrival(15, 1, force, 1, edge, bottom, z)

        self.assertEqual(classify(), "normal")
        force[15] = 0
        self.assertEqual(classify(), "bounce")
        force[15:] = 0
        self.assertEqual(classify(), "lost")
        edge[8] = 0.351
        self.assertEqual(classify(), "overhang")
        z[15] = -12.436
        self.assertEqual(classify(), "dropped")

    def test_width_is_case_specific(self):
        args = (12, 1, np.ones(25), 1, np.full(25, 0.352), np.zeros(25), np.full(25, 0.03))
        self.assertEqual(arrival(*args), "overhang")
        self.assertEqual(arrival(*args, 0.36), "normal")
