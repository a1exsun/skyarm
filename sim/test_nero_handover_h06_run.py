"""Pure tests for the H06 interrupted-prefix format."""

import unittest

import numpy as np

from sim import nero_handover_h06_run as record


class Prefix(unittest.TestCase):
    def test_incomplete(self):
        hits = np.zeros((3, 35))
        hits[:, 0] = [0, 0, 1]
        rows = record.prefix({"index": np.arange(3)}, np.zeros((4, 10)), 1, hits)
        self.assertEqual(rows["integration"].shape, (2, 10))
        self.assertEqual(rows["contact_force"].shape, (2, 6))
        np.testing.assert_array_equal(rows["index"], [0])
        np.testing.assert_array_equal(rows["contact_step"], [0, 0])

    def test_no_steps(self):
        rows = record.prefix({}, np.zeros((2, 10)), 0, [])
        self.assertEqual(rows["integration"].shape, (1, 10))
        self.assertEqual(rows["contact_frame"].shape, (0, 9))
