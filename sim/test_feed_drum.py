"""d01 static registration tests, without constructing a station."""

import unittest

import numpy as np

from sim import feed_drum as drum
from sim import feed_drum_score as score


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

    def test_projection(self):
        h = np.sqrt(0.5)
        r = score.matrix(np.array([[1, 0, 0, 0], [h, h, 0, 0], [h, 0, h, 0]]))
        np.testing.assert_allclose(score.spans("drum", r), [[0.03, 0.03, 0.21], [0.03, 0.21, 0.03], [0.21, 0.03, 0.03]])
        np.testing.assert_allclose(score.spans("letter", r)[1], [0.115, 0.006, 0.0775])
        np.testing.assert_array_equal(
            score.on_surface("drum", np.array([[0, 0, 0.21], [0, 0.03, 0.211], [0, 0.03, 0.1]])), [True, False, True]
        )

    def test_assignment(self):
        line = np.full((2, 231), -1.0)
        line[:, 106:115] = 0.329

        def item(y):
            return ("probe", np.array([[0.0, y, 0.03]]), np.eye(3)[None])

        parts = [item(0), item(0.15)]
        self.assertEqual(score.component(line, parts, 0), "front")
        self.assertEqual(score.component(line, parts[::-1], 0), "neighbor")
        line[1, 106:115] -= 0.15
        self.assertEqual(score.component(line, parts, 0), "mixed")
        line[1, 110] = -1
        self.assertEqual(score.component(line, parts, 0), "unresolved")
