import math
import unittest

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
