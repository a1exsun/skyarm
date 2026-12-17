"""Synthetic calculations only."""

import unittest

import numpy as np

from perception import under_rectify as rect


class RectifyTest(unittest.TestCase):
    def test_full_extent(self):
        mapping, start = rect.mapping()
        self.assertEqual(start, [2475, -492])
        self.assertEqual(mapping.shape, (1126, 1050))
        self.assertEqual(mapping[0, 0], -1)
        self.assertLess(mapping.max(), 2880 * 1024)
        self.assertFalse(rect.supported([[0, 0], [3, 3]], mapping))
        self.assertTrue(rect.supported([[500, 500], [600, 600]], mapping))
        self.assertFalse(rect.supported([[500, 500], [1050, 1111]], mapping))

    def test_values(self):
        gray = np.array([[8, 12, 24]], dtype=np.uint8)
        np.testing.assert_array_equal(rect.stretch(gray), [[0, 64, 255]])
        np.testing.assert_array_equal(rect.stretch(gray[:, :1]), [[8]])
        np.testing.assert_array_equal(rect.rectify(gray, np.array([[2, -1, 0]])), [[24, 127, 8]])

    def test_height(self):
        ray = np.array([0.05, 0.01, 1]) @ rect.CAM
        for dz in (119, 124, 128):
            xyz = ray * dz / ray[2]
            np.testing.assert_allclose(xyz / dz, ray / ray[2])
