"""Independent geometry and generator checks. No station imports."""

import math
import unittest
from collections import Counter
from itertools import combinations

from sim import mixed_feed as feed


class MixedFeed(unittest.TestCase):
    def test_closed_skin(self):
        points, faces = feed.skin()
        edges = Counter((a, b) for face in faces for a, b in zip(face, face[1:] + face[:1], strict=True))
        self.assertEqual(len(points), 54)
        for (a, b), count in edges.items():
            self.assertEqual((count, edges[b, a]), (1, 1))

    def test_placement(self):
        sectors = set()
        rejected = 0
        for seed in range(200):
            rows, speed = feed.arrivals(seed)
            self.assertEqual((rows, speed), feed.arrivals(seed))
            self.assertTrue(0.32 <= speed <= 0.85)
            for r in rows:
                x, y, _ = r["pos"]
                dx, dy = r["half"]
                self.assertLess(abs(y) + dy, 0.35)
                self.assertLess(x + dx, 0.2)
                sectors.add(math.floor(r["yaw"] * 4 / math.pi))
                for attempt in r["trials"][:-1]:
                    self.assertGreater(abs(attempt) + dy, 0.35)
                    rejected += 1
            for a, b in combinations(rows, 2):
                self.assertTrue(any(abs(a["pos"][i] - b["pos"][i]) > a["half"][i] + b["half"][i] for i in (0, 1)))
        self.assertEqual(len(sectors), 8)
        self.assertGreater(rejected, 0)

    def test_refuse_overlap(self):
        rows, _ = feed.arrivals(42)
        rows[1]["pos"] = rows[0]["pos"]
        with self.assertRaisesRegex(ValueError, "initial overlap"):
            feed.start(feed.build(True, rows))

    def test_v2_development(self):
        for seed in (42, 47, 101, 102):
            xml, rows, speed = feed.trial(seed, False, 1)
            self.assertEqual((xml, rows, speed), feed.trial(seed, False, 1))
            self.assertIn('solref=".002 1"', xml)
            if seed in (42, 47):
                self.assertEqual((rows, speed), feed.arrivals(seed))
            if seed in (101, 102):
                box = next(r for r in rows if r["name"] == "box")
                letter = next(r for r in rows if r["name"] == "letter")
                self.assertEqual(abs(box["pos"][0] - letter["pos"][0]) < 0.01, seed == 101)
                self.assertNotEqual(rows[0]["name"], "box")
                bag = next(r for r in rows if r["name"] == "bag")
                self.assertLess(abs(bag["bias"]) + bag["cargo_half"][0], 0.135)
        for n in (1, 2, 4):
            xml, _, _ = feed.trial(None, True, n)
            self.assertIn(f'timestep="{0.001 / n}"', xml)
            self.assertIn('forcerange="-6 6"', xml)

    def test_boundary_preserves_inputs(self):
        for seed in (47, 101):
            xml, _, _ = feed.trial(seed, False, 1)
            for mode in ("floor", "rails"):
                scene = feed.boundary(xml, mode)
                self.assertIn('name="floor"', scene)
                self.assertEqual(scene.count('name="rail_'), 2 if mode == "rails" else 0)
                self.assertEqual(
                    xml.split("<body", 1)[1].split("</body>")[:-1], scene.split("<body", 1)[1].split("</body>")[:-1]
                )

    def test_only_belt_width_changes(self):
        for seed in (47, 101):
            xml, _, _ = feed.trial(seed, False, 1)
            narrow = feed.boundary(xml, "rails")
            wide = feed.boundary(xml, "overlap")
            self.assertNotEqual(narrow, wide)
            self.assertEqual(narrow.replace('size="3 .35 .02"', 'size="3 .36 .02"'), wide)

    def test_partition_tiles(self):
        from xml.etree import ElementTree as tree

        for seed in (47, 101):
            original, _, _ = feed.trial(seed, False, 1)
            body = ".//body[@name='cargo']"
            src = tree.fromstring(original).find(body)
            half = list(map(float, src.find("geom").get("size").split()))
            mass = float(src.find("geom").get("mass"))
            for nx, ny in ((3, 2), (6, 4)):
                target = tree.fromstring(feed.partition(original, nx, ny)).find(body)
                self.assertEqual(src.attrib, target.attrib)
                inertia = target.find("inertial")
                self.assertEqual(float(inertia.get("mass")), mass)
                self.assertEqual(inertia.get("pos"), "0 0 0")
                for axis, value in enumerate(map(float, inertia.get("diaginertia").split())):
                    self.assertAlmostEqual(value, mass * sum(v * v for i, v in enumerate(half) if i != axis) / 3, 12)
                self.assertEqual(len(target.findall("geom")), nx * ny)
                for i in range(nx):
                    for j in range(ny):
                        cell = target.find(f"geom[@name='cell_{i}_{j}']")
                        size = list(map(float, cell.get("size").split()))
                        pos = list(map(float, cell.get("pos").split()))
                        for k, (index, n) in enumerate(((i, nx), (j, ny), (0, 1))):
                            for edge in (-1, 1):
                                expected = half[k] * ((2 * index + 1 + edge) / n - 1)
                                self.assertAlmostEqual(pos[k] + edge * size[k], expected, 11)

    def test_layer_isolation(self):
        from xml.etree import ElementTree as tree

        for kind, rigid in (("PB", False), ("PB", True), ("KP", True)):
            root = tree.fromstring(feed.layer_xml(kind, rigid))
            for spring in root.findall("tendon/spatial"):
                names = [node.get("site").split("_")[0] for node in spring]
                self.assertIn(names, [["inner", "inner"], ["outer", "outer"]])
            self.assertEqual(len(root.findall(".//freejoint")), int(rigid))
            mass = sum(float(node.get("mass")) for node in root.findall(".//inertial"))
            self.assertAlmostEqual(mass, 0.18 if kind == "PB" else 0.14)
            for flex, count in zip(root.findall("deformable/flex"), (70, 35), strict=True):
                self.assertEqual(len(flex.get("vertex").split()), 3 * count)
                self.assertTrue(all(b.startswith(flex.get("name")) for b in flex.get("body").split()))

    def test_level_xml(self):
        from xml.etree import ElementTree as tree

        for kind, rigid in (("PB", False), ("PB", True), ("KP", True)):
            xml = feed.layer_xml(kind, rigid)
            level = feed.level_xml(xml)
            root = tree.fromstring(xml)
            world = root.find("worldbody")
            world.remove(world.find("geom[@name='ridge']"))
            self.assertEqual(tree.tostring(root, encoding="unicode"), level)
            with self.assertRaises(ValueError):
                feed.level_xml(level)

    def test_ccd_choices(self):
        from types import SimpleNamespace

        for choice, expected in (("base", (1e-6, 35)), ("tolerance", (1e-10, 35)), ("iterations", (1e-6, 140))):
            m = SimpleNamespace(opt=SimpleNamespace(ccd_tolerance=1e-6, ccd_iterations=35))
            feed.switch_ccd(m, choice)
            self.assertEqual((m.opt.ccd_tolerance, m.opt.ccd_iterations), expected)
        with self.assertRaises(ValueError):
            feed.switch_ccd(m, "both")

    def test_solver_xml(self):
        from xml.etree import ElementTree as tree

        xml = '<mujoco><option ccd_tolerance="1e-10" /><worldbody /></mujoco>'
        self.assertEqual(feed.solver_xml(xml, "base"), xml)
        for case, key, value in (("cg", "solver", "CG"), ("dense", "jacobian", "dense")):
            alt = feed.solver_xml(xml, case)
            root = tree.fromstring(alt)
            self.assertEqual(root.find("option").attrib.pop(key), value)
            self.assertEqual(tree.tostring(root, encoding="unicode"), xml)
            with self.assertRaises(ValueError):
                feed.solver_xml(alt, "cg")
        with self.assertRaises(ValueError):
            feed.solver_xml(xml, "both")

    def test_grid_xml(self):
        from xml.etree import ElementTree as tree

        common = []
        for coarse, n in ((False, 35), (True, 15)):
            root = tree.fromstring(feed.grid_xml(coarse, 500))
            fast = tree.fromstring(feed.grid_xml(coarse, 1000))
            self.assertEqual(fast.find("option").get("timestep"), ".001")
            fast.find("option").set("timestep", ".0005")
            self.assertEqual(tree.tostring(root), tree.tostring(fast))
            bodies = root.findall("worldbody/body")
            self.assertEqual(len(bodies), 3 * n)
            common.append([bodies[i].get("pos") for i in feed.common_ids(coarse)])
            for f, count, mass in zip(root.findall("deformable/flex"), (2 * n, n), (0.03, 0.15), strict=True):
                names = f.get("body").split()
                self.assertEqual(len(names), count)
                self.assertAlmostEqual(
                    sum(float(b.find("inertial").get("mass")) for b in bodies if b.get("name") in names), mass
                )
                self.assertEqual(f.find("contact").get("selfcollide"), "auto")
            for spring in root.findall("tendon/spatial"):
                self.assertEqual(len({s.get("site").split("_")[0] for s in spring}), 1)
        self.assertEqual(common[0], common[1])
        self.assertEqual(len(set(common[0])), 27)
