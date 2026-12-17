"""d01 static registration tests, without constructing a station."""

import unittest

from sim import feed_drum as drum


class Drum(unittest.TestCase):
    def test_distribution(self):
        entries = list(drum.cases())
        self.assertEqual(len(entries), 12)
        self.assertEqual(entries, list(drum.cases()))
        rows = [next(r for r in e["rows"] if r["kind"] == "drum") for e in entries]
        self.assertEqual(len({r["pos"] for r in rows}), 11)
        self.assertLess(min(r["yaw"] for r in rows), -1.5)
        self.assertGreater(max(r["yaw"] for r in rows), 1.5)
        for sign in (-1, 1):
            edge = max(sign * r["pos"][1] + r["half"][1] for r in rows)
            self.assertTrue(0.345 <= edge < 0.350)
        self.assertTrue(all(0.18 <= e["drive"]["cruise"] <= 0.35 for e in entries))

    def test_neighbor(self):
        pairs = [e for e in drum.cases() if e["gap"] is not None]
        self.assertEqual(len(pairs), 6)
        for other in ("probe", "letter"):
            group = [e for e in pairs if other in e["kinds"]]
            self.assertEqual({e["rows"][0]["kind"] for e in group}, {other, "drum"})
            self.assertTrue(any(0 < e["gap"] < 0.015 for e in group))
        self.assertGreater(max(e["nominal_gap_s"] for e in pairs), 0.2)
