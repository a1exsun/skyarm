"""Pure geometry and infinitesimal strain controls."""

import unittest

import numpy as np

from sim import nero_soft_grip_beads as beads


class BeadTest(unittest.TestCase):
    def test_envelope(self):
        for case in (beads.A, beads.B):
            r = case[0]
            p = beads.sheet(case)
            np.testing.assert_allclose(np.ptp(p, axis=0) + 2 * r, [0.310, 0.222])
            np.testing.assert_allclose(p.mean(0), 0, atol=1e-14)

    def test_hole(self):
        self.assertGreater(beads.holes(beads.A)[0], 0)
        self.assertLess(beads.holes(beads.B)[0], 0)
        self.assertGreater(beads.holes(beads.B, 1.01)[0], 0)
        self.assertGreater(beads.holes(beads.B)[1], 0)

    def test_overlap(self):
        x, _, z = beads.geometry(beads.B)
        self.assertGreater(min(x, z), 2 * beads.B[0])
        self.assertLess(x * 0.98, 2 * beads.B[0])

    def test_modes(self):
        p, j = beads.prism()
        self.assertEqual(np.linalg.matrix_rank(j), 21)
        self.assertLess(np.linalg.matrix_rank(beads.prism(False)[1]), 21)
        u = np.cross([1.0, 2.0, 3.0], p) + [0.1, 0.2, 0.3]
        np.testing.assert_allclose(j @ u.ravel(), 0, atol=1e-14)
        self.assertGreater(np.linalg.norm(j[:, -1]), 0)
