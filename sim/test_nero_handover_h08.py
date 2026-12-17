"""Synthetic kinematic identities, contact counterexamples and H08 plan bounds."""

import unittest

import numpy as np

from sim import nero_handover_h08 as h08


class H08(unittest.TestCase):
    def test_gap_and_compliance(self):
        rates = np.array([[9, 9], [-0.1, 0.1], [-0.1, -0.1]])
        centers = np.array([[0, 0, 0], [0, 0, 0], [0.0001, 0, 0.0002]])
        rotations = np.repeat(np.eye(3)[None], 3, axis=0)
        axis = np.array([0, 0, -1])
        gap, mid, wrist, relative, angle = h08.decompose(rates, centers, rotations, axis)
        np.testing.assert_allclose(gap, [0, -0.0004, -0.0004])
        np.testing.assert_allclose(mid[:, 2], [0, 0, 0.0002])
        np.testing.assert_allclose(relative[-1], [0.0001, 0, 0])
        np.testing.assert_allclose(wrist, mid + relative)
        np.testing.assert_array_equal(angle, 0)
        with self.assertRaises(ValueError):
            h08.decompose(rates, centers, rotations, axis * 0)

    def test_rotation_about_stationary_contact(self):
        rotation = np.array([np.eye(3), [[0, -1, 0], [1, 0, 0], [0, 0, 1]]])
        center = np.array([[1, 0, 0], [0, 1, 0]])
        step, travel, _ = h08.sliding(center, rotation, np.zeros((1, 3)), np.array([0]), np.ones(1))
        np.testing.assert_array_equal(step, [0])
        np.testing.assert_allclose(travel, 0)
        *_, angle = h08.decompose(np.zeros((2, 2)), center, rotation, np.array([0, 0, 1]))
        self.assertAlmostEqual(angle[-1], 90)

    def test_sliding(self):
        center = np.array([[0, 0, 0], [1, 0, 1], [2, 0, 1]])
        rotation = np.repeat(np.eye(3)[None], 3, axis=0)
        args = center, rotation, np.zeros((4, 3)), np.array([0, 0, 1, 2])
        t, travel, vector = h08.sliding(*args, np.array([1, 3, 0, 2]))
        np.testing.assert_array_equal(t, [0])
        np.testing.assert_allclose(travel, [1])
        np.testing.assert_allclose(vector, [[1, 0]])
        with self.assertRaises(ValueError):
            h08.sliding(*args, np.array([1, 3, -1, 2]))

    def test_only_closing(self):
        original = np.zeros((17250, 16))
        mask = np.zeros_like(original, dtype=bool)
        for i, j in ((3950, 7), (7300, 15)):
            original[i - 1, j] = 0.045
            original[i + 499, j] = 0.021
            mask[i : i + 500, j] = True
        rows = h08.plan(original)
        np.testing.assert_array_equal(rows[~mask], original[~mask])
        for i, j in ((3950, 7), (7300, 15)):
            pos = rows[i - 1 : i + 500, j]
            np.testing.assert_allclose(pos[[0, 165, 325, 440, 500]], [0.045, 0.033, 0.027, 0.021, 0.021])
            speed = -np.diff(pos) / 0.002
            self.assertTrue(np.all((speed >= -1e-12) & (speed < 0.05625)))
            self.assertLessEqual(speed[165:325].max(), 0.02500001)
        with self.assertRaises(ValueError):
            h08.plan(original * 0)
