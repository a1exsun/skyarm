import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from perception import instances as m


class InstanceTests(unittest.TestCase):
    def test_depth_split_and_seam(self):
        depth = np.full((1600, 1600), 1100, np.uint16)
        depth[700:900, 600:1000] = 1030
        depth[700:900, 800:1000] = 1010
        ids = m.components(depth)
        self.assertEqual(ids.max(), 2)
        for x, want in ((700, 1), (800, 0), (900, 2)):
            q = np.array([[-40, -40], [40, -40], [40, 40], [-40, 40]]) + [x, 800]
            self.assertEqual(m.vote(q, depth, False, depth, ids), want)
        depth[700:900, 800:1000] = 1030
        self.assertEqual(m.components(depth).max(), 1)

    def test_oblique_registration_and_invalid_depth(self):
        depth = np.full((1600, 1600), 1100, np.uint16)
        depth[560:1040, 560:1040] = 1050
        ids = m.components(depth)
        q = np.array([[780, 780], [820, 780], [820, 820], [780, 820]])
        side = np.full_like(depth, 1274)
        for d, expected in ((1274, 1), (0, 0), (1090, 0)):
            side.fill(d)
            self.assertEqual(m.vote(q, side, True, depth, ids), expected)

    def test_packet_contract(self):
        path = m.ROOT / "input" / "00.npz"
        keys = ["top", "top_depth", "side", "side_depth"]
        packet = MagicMock()
        packet.__enter__.return_value = packet
        arrays = {key: np.zeros((1600, 1600), dtype=np.uint16 if key.endswith("depth") else np.uint8) for key in keys}
        packet.__getitem__.side_effect = arrays.__getitem__
        with patch.object(np, "load", return_value=packet):
            for fields in (keys + ["top"], keys + ["extra"], keys[:-1]):
                packet.files = fields
                with self.assertRaises(ValueError):
                    m.read_packet(path)
            packet.files = keys
            self.assertEqual(len(m.read_packet(path)), 4)
            for invalid in (np.zeros((2, 3), np.uint8), arrays["top_depth"]):
                arrays["top"] = invalid
                with self.assertRaises(ValueError):
                    m.read_packet(path)
            with self.assertRaises(ValueError):
                m.read_packet(m.ROOT / "audit" / "00.npz")
