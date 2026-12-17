import unittest

import numpy as np

from perception import drum_unwrap as u


class DrumTests(unittest.TestCase):
    def test_projection_and_depth_rejection(self):
        p = np.array([[10.0, 0.0, -1000.0], [0.0, 0.0, -1003.0], [0.0, 0.0, -1000.0]])
        n = np.array([[0.0, 0.0, 1.0], [0.0, 0.0, 1.0], [0.0, 0.0, -1.0]])
        d = np.full((1600, 1600), 1000, np.uint16)
        for f in (1300.0, 3200.0):
            ids = u.sample(p, n, np.array([1.0, 0.0, 0.0]), d, f)
            np.testing.assert_array_equal(ids, [800 * 1600 + 800 + int(f / 100), -1, -1])
        d.fill(0)
        self.assertTrue((u.sample(p, n, np.array([1.0, 0.0, 0.0]), d, 1700.0) == -1).all())

    def test_no_inpainting(self):
        gray = np.arange(1600 * 1600, dtype=np.uint8).reshape(1600, 1600)
        depth = np.full_like(gray, 900, dtype=np.uint16)
        model = np.array([0.0, 0.0, -946.0]), np.array([1.0, 0.0, 0.0]), 46.0, -120.0, 120.0
        strip, src = u.flatten(model, gray, depth, 2400.0)
        good = src >= 0
        self.assertTrue(good.any() and (~good).any())
        self.assertTrue(np.all(strip[~good] == 127))
        np.testing.assert_array_equal(strip[good], gray.ravel()[src[good]])

    def test_empty_depth_rejects(self):
        result, arrays = u.infer(np.zeros((16, 16), np.uint8), np.zeros((16, 16), np.uint16), 2500.0)
        self.assertEqual(result["reason"], "small")
        self.assertFalse(arrays)

    def test_reject_metadata_and_focal(self):
        from unittest.mock import MagicMock, patch

        packet = MagicMock()
        packet.__enter__.return_value = packet
        data = dict(
            gray=np.zeros((1600, 1600), np.uint8), depth=np.zeros((1600, 1600), np.uint16), focal=np.array(1600.0)
        )
        packet.__getitem__.side_effect = data.__getitem__
        path = u.ROOT / "input" / "00.npz"
        with patch.object(np, "load", return_value=packet):
            packet.files = list(data)
            self.assertEqual(u.read_packet(path)[2], 1600.0)
            packet.files.append("extra")
            with self.assertRaises(ValueError):
                u.read_packet(path)
            packet.files = list(data)
            data["focal"] = np.array(1600.1)
            with self.assertRaises(ValueError):
                u.read_packet(path)
