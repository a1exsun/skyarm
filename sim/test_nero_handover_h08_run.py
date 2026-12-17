"""H08 preflight counterexamples without any simulation calls."""

import unittest

import numpy as np

from sim import nero_handover_h08_run as record


class Preflight(unittest.TestCase):
    def setUp(self):
        self.rows = np.zeros((17250, 16))
        for start, axis in ((3950, 7), (7300, 15)):
            self.rows[start - 1, axis] = 0.045
            self.rows[start + 499, axis] = 0.021
        self.new = record.profile.plan(self.rows)

    def test_only_two_profiles(self):
        record.check(self.rows, self.new)
        for i, j in [(3950, 8), (4450, 7), (7800, 15), (16000, 9)]:
            edited = self.new.copy()
            edited[i, j] += 1e-9
            with self.assertRaises(ValueError):
                record.check(self.rows, edited)

    def test_bad_closure(self):
        for i, value in [(3950, 0.044), (7400, np.nan), (7464, 0.032), (7799, 0.020), (4399, 0.022)]:
            edited = self.new.copy()
            edited[i, 7 if i < 4450 else 15] = value
            with self.assertRaises(ValueError):
                record.check(self.rows, edited)
