import math
import unittest

from validation.bench import bracket
from validation.reach import errors


class Reach(unittest.TestCase):
    def test_fk(self):
        identity = (1, 0, 0, 0, 1, 0, 0, 0, 1)
        angle = math.radians(0.51)
        c, s = math.cos(angle), math.sin(angle)
        mm, deg = errors((0.001, 0, 0), (c, -s, 0, s, c, 0, 0, 0, 1), (0, 0, 0), identity)
        self.assertEqual(mm, 1)
        self.assertAlmostEqual(deg, 0.51)

    def test_nonfinite(self):
        with self.assertRaises(ValueError):
            errors([0], [math.nan], [0], [1])


class Bench(unittest.TestCase):
    def test_resolution(self):
        row = bracket([(54, False), (66, True)], 60, 0.1)
        self.assertTrue(row["passed"])
        self.assertEqual(row["measured"], 60)
        self.assertFalse(bracket([(53, False), (67, True)], 60, 0.1)["passed"])

    def test_censored(self):
        for samples in ([], [(1, True)], [(1, False)]):
            row = bracket(samples, 1, 0.1)
            self.assertFalse(row["passed"])
            self.assertNotIn("measured", row)

    def test_first_failure(self):
        row = bracket([(40, False), (42, True), (44, True)], 50, 0.1)
        self.assertEqual(row["upper"], 42)
        self.assertAlmostEqual(row["error_pct"], 18)
        self.assertFalse(row["passed"])
