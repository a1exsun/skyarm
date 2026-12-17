import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nero_raw as nr  # noqa: E402


class TestNeroRaw(unittest.TestCase):
    def test_projection(self):
        view = ((0, 0, 0), (0, -1, 0), 1.6)
        pose = np.eye(4)
        row = nr.orientation(pose, view)
        np.testing.assert_allclose(row["bottom_px"], [[800, 490], [800, 530]])
        self.assertEqual(row["up_error_deg"], 180)
        pose[:3, :3] = nr.rot([0, 0, -1, 0])
        self.assertEqual(nr.orientation(pose, view)["up_error_deg"], 0)
        pose[:3, :3] = nr.rot([2**-0.5, 0, -(2**-0.5), 0])
        np.testing.assert_allclose(nr.orientation(pose, view)["bottom_world"], [1, 0, 0], atol=1e-12)
        np.testing.assert_equal(nr.margins(np.array([[24, -27], [1100, 500]])), [24, 500, -27, 400])
        with self.assertRaisesRegex(ValueError, "camera"):
            nr.sensor(((0, 0, 0), (0, 0, 1), 1))

    def test_follow(self):
        drum = (5, [0.03, 0.21, 0])
        points, faces = nr.silhouette(*drum)
        self.assertEqual(len(faces), 380)
        np.testing.assert_allclose(np.ptp(points, axis=0), [0.06, 0.06, 0.42])
        pose = np.eye(4)
        pose[:3, 3] = [0.2, -0.1, 0.5]
        view = nr.follow_view(pose, *drum, (1, 0, 0))
        np.testing.assert_equal(view[0], pose[:3, 3])
        old = nr.sensor((view[0], view[1], 0.46))[1]
        self.assertLess(nr.margins(points @ old + [800, 450]).min(), 0)
        self.assertGreater(nr.margins(points @ nr.sensor(view)[1] + [800, 450]).min(), 120)
        with self.assertRaisesRegex(ValueError, "parcel shape"):
            nr.silhouette(3, [1, 1, 1])
        with self.assertRaises(KeyError):
            nr.static_run("../")
        poses = np.tile(np.eye(4), (1, 3, 1, 1))
        poses[0, 1, 0, 3] = 0.3
        model = dict(
            geom_bodyid=[2, 1],
            geom_pos=np.zeros((2, 3)),
            geom_quat=[[1, 0, 0, 0]] * 2,
            geom_type=[6, 6],
            geom_size=[[0.03] * 3] * 2,
            name_body=["world", "right_link7", "feed_000"],
        )
        surface = nr.silhouette(6, [0.05] * 3)
        data = poses, None, model, {"arm": (*surface, None)}, {1: "arm"}, None
        self.assertEqual(nr.blockage(data, 0, (1, 0, 0), 32, parcel=0)["hidden"], 1)
        self.assertEqual(nr.blockage(data, 0, (-1, 0, 0), 32, parcel=0)["hidden"], 0)
        model["geom_pos"][0, 0] = 0.1
        with self.assertRaisesRegex(ValueError, "parcel offset"):
            nr.blockage(data, 0, (1, 0, 0), 32, parcel=0)

    def test_review_geometry(self):
        self.assertEqual(set(nr.REVIEW_NOTES), set(nr.REVIEW_STEPS))
        points = np.array([[0, 0, 0], [0.03, 0, 0.21], [0, 0, -0.22], [0.03, 0.03, 0]])
        np.testing.assert_allclose(
            nr.parcel_depth(points, 5, [0.03, 0.21, 0]), [0.03, 0, -0.01, 0.03 - 0.03 * np.sqrt(2)]
        )
        np.testing.assert_allclose(nr.parcel_depth(points, 6, [0.03, 0.03, 0.03]), [0.03, -0.18, -0.19, 0])
        with self.assertRaisesRegex(ValueError, "parcel shape"):
            nr.parcel_depth(points, 7, [0, 0, 0])
        with self.assertRaises(KeyError):
            nr.review_batch("late")

    def test_review(self):
        a = ([0, 0, 0], (1, 0, 0), 1.6)
        b = ([0.2, 0, 0], (0, 1, 0), 0.8)
        self.assertIsNone(nr.camera_jump(None, b))
        self.assertEqual(nr.camera_jump(a, b), dict(angle=90, zoom=2, pan_px=400))
        self.assertEqual(nr.camera_jump(a, a), dict(angle=0, zoom=1, pan_px=0))
        poses = np.tile(np.eye(4), (1, 2, 1, 1))
        m = dict(
            name_body=["world", "feed_000"],
            geom_bodyid=[0, 1],
            geom_type=[6, 6],
            geom_quat=[[1, 0, 0, 0]] * 2,
            geom_size=[[0.03, 0.04, 0.06], [0.03] * 3],
            geom_pos=np.array([[0.15, 0.0, 0.0], [0.0, 0.0, 0.0]]),
        )
        data = poses, None, m, {}, {}, None
        for eye, expected in [((1, 0, 0), 1), ((-1, 0, 0), 0)]:
            result = nr.blockage(data, 0, eye, 48, parcel=1, fixtures=True)
            self.assertEqual(result["fixture"], expected)
            self.assertEqual(result["hidden"], expected)
        m["geom_type"][0] = 5
        with self.assertRaisesRegex(ValueError, "fixture shape"):
            nr.blockage(data, 0, a[1], 48, parcel=1, fixtures=True)
        self.assertEqual(sum(map(len, nr.REVIEW_STEPS.values())) + 1, 12)
        with self.assertRaises(KeyError):
            nr.review_index("../")

    def test_depth(self):
        pts = np.array([[0.0, 0, 1], [4, 0, 1], [0, 4, 1], [0, 0, 2], [4, 0, 2], [0, 4, 2]])
        z = nr.raster(pts, [[0, 1, 2], [5, 4, 3], [0, 0, 0]], 5)
        self.assertEqual(z[1, 1], 2)
        self.assertEqual(z[4, 4], -np.inf)
        np.testing.assert_equal(nr.raster(pts - 9, [[0, 1, 2]], 5), np.full((5, 5), -np.inf))

    def test_contact_detail(self):
        for case, (_, shot, first, stable, last, _) in nr.J02_EDIT.items():
            rows = list(nr.j02_samples(case))
            actual = [k for k, name, _, _ in rows if name != "optical"]
            start = 10 * list(nr.J02_EDIT).index(case)
            batches = [nr.j02_batch(case, b) for b in range(start, start + 10)]
            self.assertEqual([k for batch in batches for k in batch], actual)
            self.assertEqual(list(map(len, batches)), [24] * 9 + [23])
            with self.assertRaises(ValueError):
                nr.j02_batch(case, 10 - start)
            for b, a in [(-1, 0), (20, 0), (1, 100), (1, "../"), (True, 0)]:
                with self.assertRaises(ValueError):
                    nr.j02_tag(b, a)
            self.assertTrue(np.all(np.diff(actual) > 0))
            self.assertEqual((actual[0], actual[-1]), (0, shot + 13550))
            self.assertEqual(sum(row[3] for row in rows), 275)
            for step in (first, stable):
                i = actual.index(step)
                self.assertEqual(actual[i - 8 : i + 16], list(range(step - 8, step + 16)))
            self.assertIn("合力向下", nr.j02_state(first + 2, [0, -1, 0.5], case))
            self.assertNotIn("向下", nr.j02_state(first + 2, [0, -1, 1.2], case))
            self.assertIn("指二向上", nr.j02_state(first + 2, [0, -1, 0.5], case))
            self.assertIn("再次", nr.j02_state(first + 3, [5, -1, -1], case))
            self.assertNotIn("持续", nr.j02_state(first + 3, [5, -1, -1], case))
            self.assertIn("持续", nr.j02_state(stable, [3, 0, 0], case))
            self.assertIn("独立", nr.j02_state(last + 1, [1, 0, 0], case))
            self.assertEqual(nr.j02_view("stop", [0, 0, 0]), nr.j02_view("rack", [0, 0, 0]))
            row = dict(shot="inlet", step=0, speed=4, t=0, forces=[0, 0, 0], state="进料", command=None)
            labels = nr.j02_layout(case, row, ["future"])
            for x, y, _, _, line in labels:
                self.assertNotIn("future", line)
                self.assertTrue(y < 84 or x >= 1600 or y >= 984)
            self.assertIn("待指定", [v[-1] for v in labels])
            lane = nr.J02_EDIT[case][0]
            row.update(command=lane, step=shot + 1)
            self.assertIn(f"指定 {lane}", [v[-1] for v in nr.j02_layout(case, row, [])])
        steps = nr.h_steps()
        self.assertEqual(len(steps), 216)
        self.assertTrue(np.all(np.diff(steps) > 0))
        np.testing.assert_equal(steps[169:193], np.arange(14083, 14107))
        self.assertEqual(steps[177], 14091)
        for j in range(216):
            self.assertGreater(nr.h_view(j)[1][0], 0)

    def test_clock(self):
        t = np.arange(12750) * 0.002
        nr.clock(t, 25.5)
        t[300] += 0.002
        with self.assertRaisesRegex(ValueError, "clock"):
            nr.clock(t, 25.5)

    def test_fixture(self):
        names = ["feed_belt", "receive_C", "post0", "post1", "feed_000"]
        pos = np.array([[-9.955, 0, -0.02], [0.71, 0, -0.02], [0, 0.64, -0.425], [0, -0.64, -0.425], [0, 0, 0]])
        size = np.array(
            [[10.045, 0.36, 0.02], [0.6, 0.27, 0.02], [0.065, 0.065, 0.575], [0.065, 0.065, 0.575], [0.2, 0.145, 0.07]]
        )
        xml = ET.fromstring("<mujoco><worldbody/></mujoco>")
        world = xml.find("worldbody")
        for i, key in enumerate(names):
            ET.SubElement(
                world if i < 4 else ET.SubElement(world, "body"),
                "geom",
                name=key,
                type="box",
                pos=" ".join(map(str, pos[i])),
                size=" ".join(map(str, size[i])),
            )
        m = dict(
            geom_pos=pos,
            geom_size=size,
            geom_type=[6] * 5,
            geom_bodyid=[0, 0, 0, 0, 1],
            geom_quat=np.tile([1, 0, 0, 0], (5, 1)),
            name_body=["left_base_link", "right_base_link"],
            body_pos=np.array([[0, 0.64, 0.15], [0, -0.64, 0.15]]),
        )
        self.assertEqual(nr.fixture(xml, m), names)
        m["geom_quat"][1] = [0, 0, 0, 1]
        with self.assertRaisesRegex(ValueError, "axes"):
            nr.fixture(xml, m)
        m["geom_quat"][1] = [1, 0, 0, 0]
        m["body_pos"][0, 1] = 0.45
        with self.assertRaisesRegex(ValueError, "base"):
            nr.fixture(xml, m)

    def test_surface_time(self):
        t = np.arange(4) * 0.002
        speed = np.array([0.0, 0.1, 0.15, 0.0])
        np.testing.assert_allclose(nr.belt_travel(t, 0.008, speed), [0, 0, 0.0002, 0.0005, 0.0005])
        for bad in (-speed, speed * 2, speed[:-1], speed[:, None], speed + np.nan):
            with self.assertRaises(ValueError):
                nr.belt_travel(t, 0.008, bad)
        with self.assertRaisesRegex(ValueError, "clock"):
            nr.clock(t, 0.006, 4)

    def test_film(self):
        steps = nr.film_steps()
        self.assertEqual((len(steps), steps[0], steps[-1]), (267, 0, 22167))
        self.assertTrue(np.all(np.isin(np.diff(steps), [83, 84])))
        self.assertEqual(steps[204], 17000)
        z = dict(
            contact_geom=np.array([[4, 26], [26, 4], [1, 4]]),
            contact_frame=np.tile(np.eye(3), (3, 1, 1)),
            contact_force=np.array([[0, 0, 2], [0, 0, 1], [0, 0, 11]]),
            contact_step=[0, 0, 0],
            t=[0, 1],
        )
        np.testing.assert_equal(nr.vertical(z, [26]), [-1, 0])
        np.testing.assert_equal(nr.vertical(z, [1]), [11, 0])

    def test_rotation(self):
        q = np.sqrt(0.5)
        np.testing.assert_allclose(nr.rot([q, 0, 0, q]) @ [1, 0, 0], [0, 1, 0], atol=1e-12)
        with self.assertRaisesRegex(ValueError, "quaternion"):
            nr.rot([0] * 4)

    def test_mesh(self):
        v, _ = nr.triangles(b"v 0 0 0\nv 2 0 0\nv 0 4 0\nf 1 2 3", ".obj")
        m = dict(geom_pos=np.array([[1, 2, 0]]), geom_quat=[[1, 0, 0, 0]], geom_aabb=[[0, 0, 0, 1, 2, 0]])
        self.assertEqual(nr.bounds(v, m, 0), 0)
        with self.assertRaisesRegex(ValueError, "geom"):
            nr.bounds(v + 0.001, m, 0)
        with self.assertRaisesRegex(ValueError, "stl"):
            nr.triangles(b"bad", ".stl")
