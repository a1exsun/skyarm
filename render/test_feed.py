"""Synthetic tests only; no renderer, simulation or recordings required."""

import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import feed  # noqa: E402

XML = """<mujoco><option timestep=".001"/><worldbody>
<geom name="belt" type="box" size="3 .35 .02" pos="0 0 -.02"/>
<body name="ram"><geom name="plate" type="box" size=".08 .057 .005"/></body>
<body name="cargo"><geom name="cargo" type="box" size=".05 .03 .02"/></body>
<body name="shell"/></worldbody>
<deformable><flex body="shell" radius=".003" vertex="0 0 0 .1 0 0 0 .1 0 0 0 .1"
element="0 2 1 0 1 3 0 3 2 1 2 3"/></deformable></mujoco>"""


def synthetic():
    n = 1900
    c = np.zeros((99, 10))
    c[:, 0] = np.arange(1000, 1099)
    c[:, 1:5] = [1, -1, -1, 0]
    c[:, 6] = 6
    return dict(
        t=np.arange(n) * 0.001,
        speed=np.zeros(n),
        stroke=np.zeros(n),
        spin=np.zeros(n),
        body_names=["world", "ram", "cargo", "shell"],
        geom_names=["belt", "plate", "cargo"],
        xpos=np.zeros((n, 4, 3)),
        xquat=np.tile([1.0, 0, 0, 0], (n, 4, 1)),
        nodes=np.tile(np.vstack([np.zeros(3), np.eye(3) * 0.1]), (n, 1, 1)),
        contacts=c,
    )


def record(z):
    return feed.Record("synthetic", {}, ET.fromstring(XML), z)


class TestFeed(unittest.TestCase):
    def test_cut_clock(self):
        previous = {}
        times = []
        for i, (seed, shot, _, stride, count) in enumerate(feed.CUTS):
            frames = feed.cut_frames(i, f"v2/cells/{seed}_soft_1000us")
            self.assertEqual(len(frames), count)
            for k, (name, t) in enumerate(frames):
                ms = round(t * 1000)
                self.assertEqual(name, shot)
                self.assertGreater(ms, previous.get(seed, -1))
                if k:
                    self.assertEqual(ms - previous[seed], stride)
                previous[seed] = ms
                times.append((seed, ms))
        self.assertEqual(len(times), 162)
        self.assertIn((47, 510), times)
        self.assertIn((101, 1701), times)
        with self.assertRaisesRegex(ValueError, "wrong cut"):
            feed.cut_frames(1, "v2/dev/47_soft_1000us")

    def test_cells(self):
        half = np.array([0.0085, 0.009, 0.02])
        cells = {
            f"cell_{i}_{j}": (7, "box", half, half * [2 * i - 5, 2 * j - 3, 0]) for i in range(6) for j in range(4)
        }
        np.testing.assert_allclose(feed.cell_extent(cells, 7), [0.051, 0.036, 0.02])
        cells["cell_1_0"][3][0] += 1e-6
        with self.assertRaisesRegex(ValueError, "cell layout"):
            feed.cell_extent(cells, 7)
        del cells["cell_1_0"]
        with self.assertRaisesRegex(ValueError, "cell grid"):
            feed.cell_extent(cells, 7)

    def test_edges(self):
        # A triangle normal to +x cuts the four axial edges, but misses a displaced box.
        tri = np.array([[0.0, -3, -3], [0, 3, -3], [0, 0, 4]])
        faces = np.array([[0, 1, 2]])
        q = np.array([1.0, 0, 0, 0])
        self.assertEqual(feed.edge_crossings(tri, faces, [2, 0, 0], q, np.ones(3)), [])
        hits = feed.edge_crossings(tri, faces, np.zeros(3), q, np.ones(3))
        self.assertEqual(len(hits), 4)
        self.assertTrue(all(x["outward"] and x["fraction"] == 0.5 for x in hits))

    def test_paths(self):
        for name in ("", ".", "..", "/tmp", "v2/../../../unsafe"):
            with self.assertRaisesRegex(ValueError, "unsafe"):
                feed.read(name)
        for tag in ("", ".", "../unsafe", "/tmp", "a/b"):
            with self.assertRaisesRegex(ValueError, "unsafe"):
                feed.output(tag)

    def test_times_and_zero_load(self):
        r = record(synthetic())
        self.assertAlmostEqual(r.metrics["mean_N"], 5.94)
        self.assertEqual(r.frame(1.0502)["frame"], 1050)
        self.assertEqual(r.frame(1.099)["normal_N"], 0)
        self.assertLess(r.rms.max(), 1e-8)
        with self.assertRaises(ValueError):
            r.frame(1.9)

    def test_tampered_states(self):
        for field, index in (("nodes", (1, 1, 0)), ("t", 1), ("xquat", (0, 0, 0)), ("contacts", (0, 4))):
            with self.subTest(field=field), self.assertRaises(ValueError):
                z = synthetic()
                z[field][index] += 10
                record(z)

    def test_ledger(self):
        rows = [dict(stem="a", status=s, xml_sha256="x", npz_sha256="n") for s in ("planned", "started", "done")]
        hashes = {"xml": "x", "npz": "n"}
        feed.validate_ledger(rows, "a", hashes)
        for bad in (rows[:-1], rows + rows[-1:], rows[:-1] + [dict(rows[-1], npz_sha256="bad")]):
            with self.assertRaises(ValueError):
                feed.validate_ledger(bad, "a", hashes)

    def test_ray(self):
        q = np.array([1.0, 0, 0, 0])
        for x in (0.05, 0.2):
            self.assertEqual(feed.blocked(np.zeros(3), np.array([x, -0.3, 0]), q, [0.1] * 3), x < 0.1)

    def test_pair_limits(self):
        a, b = record(synthetic()), record(synthetic())
        a.rigid = False
        self.assertTrue(feed.paired(a, b))
        a.metrics["mean_N"] = 6.06
        self.assertFalse(feed.paired(a, b))
        a.z["stroke"][0] = 0.1
        with self.assertRaises(ValueError):
            feed.paired(a, b)


if __name__ == "__main__":
    unittest.main()
