import unittest

import numpy as np

from perception import visibility as v


class Visibility(unittest.TestCase):
    def test_layout(self):
        self.assertEqual(v.CORE.sum(), 441)
        self.assertEqual(np.any(v.FINDERS, axis=0).sum(), 147)
        self.assertEqual((~v.CORE).sum(), 400)
        offsets = (121 + 10 * v.ROW + 5) * 512 + 111 + 10 * v.COL + 5
        np.testing.assert_array_equal(v.module(offsets), np.arange(841))
        self.assertEqual(v.module(120 * 512 + 111), -1)

    def test_mismatch(self):
        a = np.zeros((2, 2), np.uint16)
        for other in (a.astype(np.uint8), a + 1, a.T[:1]):
            with self.assertRaises(ValueError):
                v.compare(a, other)

    def test_union(self):
        state = np.maximum(np.arange(6), np.arange(6)[::-1])
        np.testing.assert_array_equal(state, [5, 4, 3, 3, 4, 5])
        hit = np.ones(841, bool)
        state = np.full(841, 5)
        state[v.FINDERS[1]] = 4
        row = v.summary("synthetic", "paper", "sync", hit, state, False)
        self.assertEqual(row["core_low"], 49)
        self.assertEqual(row["tr_adequate"], 0)
        self.assertEqual(row["tr_seen"], 49)

    def test_depth_coverage_and_facing(self):
        uv = v.CENTRES
        xyz = np.column_stack((uv, np.zeros(len(uv)))) + [-0.5, 0, 0.1]
        axes = np.tile(np.eye(3)[:2], (len(uv), 1, 1))
        audit = {
            "paper": np.ones((1, len(uv)), np.uint8),
            "texel": ((121 + 10 * v.ROW + 5) * 512 + 111 + 10 * v.COL + 5)[None, :],
            "distance": np.full((1600, 1600), 1.0),
        }
        xyz[0, 0] += 4
        axes[1, 1] *= -1
        audit["paper"][0, 2:4] = 0
        x, y = np.floor((uv[2] * [1, -1] + 0.5) * 1600).astype(int)
        audit["distance"][y, x] = 0.9
        axes[4] *= 0.2
        hit, state = v.classify(xyz, axes, False, audit, "box")
        np.testing.assert_array_equal(state[:6], [0, 1, 2, 3, 4, 4])
        self.assertEqual(hit.sum(), 839)
        axes[5] *= 2
        self.assertEqual(v.classify(xyz, axes, False, audit, "box")[1][5], 5)
