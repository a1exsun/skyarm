"""No motion. Check the fixed order and stop conditions."""

import unittest

from sim import nero_wait_more as more


class Continuation(unittest.TestCase):
    def test_order(self):
        for i, expected in enumerate((("single", 0), ("conflict", 2), ("blank", 3))):
            existing = ["turn", "single", "conflict"][: i + 1]
            self.assertEqual(more.next_case(i, existing), expected)
            for bad in (existing[:-1], existing + [expected[0]], existing + ["other"]):
                with self.assertRaises(ValueError):
                    more.next_case(i, bad)
        for i in (-1, False, 3):
            with self.assertRaises(ValueError):
                more.next_case(i, ["turn"])

    def test_stop(self):
        shots = [dict(step=1950 + k, offset=k) for k in more.OFFSETS]
        report = dict(fixture=1, steps=91451, shots=shots, problem=None)
        limit = 160 * more.MIB
        more.check(report, 1, limit - 1)
        with self.assertRaises(ValueError):
            more.check(report, 1, limit)
        for change in (
            dict(fixture=2),
            dict(problem="solver warning"),
            dict(steps=91450),
            dict(shots=shots[:-1]),
            dict(shots=shots[::-1]),
        ):
            with self.assertRaises(ValueError):
                more.check(report | change, 1, 1)
