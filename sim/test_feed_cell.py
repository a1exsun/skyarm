"""Pure layout and XML tests. No simulator construction."""

import math
import unittest
from xml.etree import ElementTree as ET

from sim import feed_cell as cell


class FeedCell(unittest.TestCase):
    def test_fixture(self):
        root = ET.fromstring(cell.build(staged=True, belt_z=0.4))
        self.assertEqual(len(root.findall("worldbody/geom")), 1)
        belt = root.find("worldbody/geom")
        self.assertEqual(belt.get("name"), "feed_belt")
        self.assertEqual(float(belt.get("size").split()[1]), 0.36)
        self.assertEqual(set(map(float, belt.get("surfacevel").split())), {0})
        self.assertAlmostEqual(float(belt.get("pos").split()[2]) + 0.02, 0.4)
        body = root.find("worldbody/body")
        self.assertEqual(body.get("name"), "feed_000")
        self.assertIsNotNone(body.find("freejoint"))
        self.assertAlmostEqual(
            float(body.get("pos").split()[2]) - float(body.find("geom").get("size").split()[2]), 0.4002
        )
        self.assertEqual(root.find("option").attrib, {"timestep": ".002"})
        self.assertEqual(root.find("worldbody/camera").get("name"), "feed_top")
        for kind, shape, size in (("probe", "box", [0.03] * 3), ("cylinder", "cylinder", [0.03] * 2)):
            test = ET.fromstring(cell.build(kinds=[kind], staged=True))
            g = test.find("worldbody/body/geom")
            self.assertEqual(g.get("type"), shape)
            self.assertEqual(list(map(float, g.get("size").split())), size)
            self.assertEqual(float(g.get("mass")), 0.18)
        for tag in ("equality", "actuator", "keyframe", "sensor"):
            self.assertIsNone(root.find(tag))

    def test_reject(self):
        for kwargs in (
            dict(kinds=[]),
            dict(kinds=["typo"]),
            dict(kinds=["large"] * 31),
            dict(staged=True, kinds=["pb", "drum"]),
            dict(seed=True),
            dict(belt_z=math.nan),
        ):
            with self.assertRaises(ValueError):
                cell.build(**kwargs)

    def test_bounds(self):
        faces = set()
        near = set()
        orders = set()
        for seed in range(64):
            kinds = ("small", "medium", "large", "letter", "drum", "pb") * 5
            speed, rows = cell.layout(seed, kinds)
            self.assertEqual((speed, rows), cell.layout(seed, kinds))
            self.assertGreater(speed, 0)
            self.assertEqual(len(rows), 30)
            orders.add(rows[0]["kind"])
            front = cell.RIGHT
            for row in rows:
                x, y, z = row["pos"]
                a, b, c = row["half"]
                self.assertGreaterEqual(x - a, cell.LEFT)
                self.assertLessEqual(abs(y) + b, 0.350)
                self.assertGreaterEqual(front - x - a, 0.00199999)
                self.assertAlmostEqual(z - c, 0.0002)
                self.assertAlmostEqual(math.hypot(*row["quat"]), 1)
                front = x - a
                if abs(y) + b > 0.345:
                    near.add(math.copysign(1, y))
                if row["kind"] == "large":
                    faces.add(row["face"])
        self.assertEqual(len(orders), 6)
        self.assertEqual(len(faces), 6)
        self.assertEqual(len(near), 2)

    def test_layers(self):
        xml = cell.build(17, ("pb", "pb", "drum", "letter"))
        self.assertEqual(xml, cell.build(17, ("pb", "pb", "drum", "letter")))
        root = ET.fromstring(xml)
        self.assertEqual(len(root.findall("worldbody/geom")), 1)
        self.assertEqual(root.find("option").attrib, {"timestep": ".0005"})
        self.assertEqual(len(root.findall("worldbody/body/freejoint")), 2)
        self.assertEqual(len(root.findall("worldbody/body/geom[@type='cylinder']")), 1)
        nodes = {b.get("name"): b for b in root.findall("worldbody/body") if b.find("site") is not None}
        self.assertEqual(len(nodes), 210)
        sites = {b.find("site").get("name") for b in nodes.values()}
        self.assertEqual(len(sites), 210)
        for b in nodes.values():
            self.assertEqual(len(b.findall("joint[@type='slide']")), 3)
        flexes = root.findall("deformable/flex")
        self.assertEqual(len(flexes), 4)
        for f in flexes:
            ids = f.get("body").split()
            self.assertTrue(all(i in nodes and i.startswith(f.get("name")) for i in ids))
            self.assertAlmostEqual(
                sum(float(nodes[i].find("inertial").get("mass")) for i in ids), 0.03 if len(ids) == 70 else 0.15
            )
            self.assertEqual(f.find("contact").get("selfcollide"), "auto")
        springs = root.findall("tendon/spatial")
        self.assertEqual(len(springs), 664)
        for t in springs:
            a, b = (s.get("site") for s in t)
            self.assertIn(a, sites)
            self.assertIn(b, sites)
            self.assertEqual(a.rsplit("_", 1)[0], b.rsplit("_", 1)[0])

    def test_material(self):
        for kind in cell.CATALOG:
            old = cell.build(2, (kind,))
            self.assertEqual(old, cell.build(2, (kind,), material="legacy"))
            root = ET.fromstring(cell.build(2, (kind,), material="parcel_v2"))
            baseline = ET.fromstring(old)
            for path in ("worldbody/body/geom", "deformable/flex/contact"):
                for a, b in zip(root.findall(path), baseline.findall(path), strict=True):
                    self.assertEqual(a.attrib.pop("priority"), "1")
                    self.assertEqual(float(a.get("friction").split()[0]), 0.38 if kind == "pb" else 0.52)
                    a.set("friction", b.get("friction"))
            self.assertEqual(ET.tostring(root), ET.tostring(baseline))
        with self.assertRaises(ValueError):
            cell.build(material="unknown")
