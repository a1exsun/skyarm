import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nero_raw as nr  # noqa: E402


class TestNeroRaw(unittest.TestCase):
    def test_clock(self):
        t = np.arange(12750) * 0.002
        nr.clock(t, 25.5)
        t[300] += 0.002
        with self.assertRaisesRegex(ValueError, "clock"):
            nr.clock(t, 25.5)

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
