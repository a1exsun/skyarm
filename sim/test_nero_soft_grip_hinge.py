"""Synthetic PB insert geometry and passive stiffness checks."""

import unittest

import numpy as np

from sim import nero_soft_grip_hinge as hinge


class HingeTest(unittest.TestCase):
    def test_mass_and_extents(self):
        for n, length, target in ((7, hinge.LENGTH, hinge.REFERENCE[0]), (5, hinge.WIDTH, hinge.REFERENCE[1])):
            c, w, m, q = hinge.cells(length, n, target)
            self.assertAlmostEqual(c @ m, 0)
            self.assertAlmostEqual(m.sum(), 1)
            self.assertAlmostEqual(q, target)
            self.assertAlmostEqual(w.sum() + hinge.GAP * (n - 1), length)
            self.assertTrue((m > 0).all())
            with self.assertRaises(ValueError):
                hinge.cells(length, n, length**2)

    def test_thick_inertia(self):
        thin = hinge.inertia(hinge.REFERENCE)
        thick = hinge.inertia(hinge.REFERENCE + [0, 0, hinge.HEIGHT**2 / 12])
        self.assertAlmostEqual(thin[0] + thin[1], thin[2])
        self.assertGreater(thick[0] + thick[1], thick[2])

    def test_corner_closure(self):
        self.assertGreater(hinge.seam(2)[0], 0)
        self.assertLess(hinge.seam(3)[0], 0)
        self.assertLess(hinge.seam(1, hinge.WIDTH / 5)[0], 0)
        self.assertAlmostEqual(hinge.bend(7, 0)[0], 0)

    def test_passive_seam(self):
        k = hinge.springs()
        np.testing.assert_allclose(k, np.diag(np.diag(k)), atol=1e-12)
        self.assertTrue((np.linalg.eigvalsh(k) > 0).all())
        self.assertAlmostEqual(k[0, 0], 900)
