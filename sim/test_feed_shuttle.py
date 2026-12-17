"""K08 static geometry and interlock examples. No simulator imports."""

import math
import unittest
from dataclasses import replace

from sim import feed_shuttle as s


def reading(lane):
    return s.Reading(
        0,
        lane,
        lane,
        1,
        s.target(lane),
        0.0,
        0.0,
        1.7658,
        0.0,
        0.06,
        True,
        True,
        True,
        True,
        True,
        True,
        True,
        True,
        True,
    )


class Shuttle(unittest.TestCase):
    def test_geometry(self):
        for lane in s.LANES:
            offset = -s.target(lane)
            self.assertLessEqual(abs(offset), 1.2)
            for dy in (-0.12, 0.0, 0.12):
                for yaw in (0.0, math.pi / 4):
                    self.assertGreater(min(s.envelope(0.2, dy, 0.06, 0.06, yaw)), 0.047)
                for y in (dy, dy + offset):
                    self.assertGreater(s.visibility(0.15, abs(y) + 0.045, 0.065), 0.20)
        self.assertLess(s.envelope(0.2, 0.25, 0.06, 0.06, 0.0)[-1], 0)
        self.assertLess(s.visibility(0.2, 2.4, 0.06), 0)
        with self.assertRaises(ValueError):
            s.envelope(0.0, 0.0, 0.0, 0.1, 0.0)

    def test_limits(self):
        v, a, f, b = s.budget("Q")
        self.assertAlmostEqual(v, 0.1875)
        self.assertLess(a, 0.05)
        self.assertLess(f, 105)
        self.assertLess(b, 131)
        self.assertGreater(s.budget("Q", 2000)[3], 600)
        self.assertLess(s.stopping(0.2), 0.091)
        self.assertGreater(s.stopping(0.2), 0.02)
        with self.assertRaises(ValueError):
            s.budget("other")

    def test_reject(self):
        base = reading("A")
        for key in (
            "released",
            "arms_clear",
            "belts_still",
            "seams_clear",
            "downstream_free",
            "view_valid",
            "sweep_clear",
            "nonrolling",
            "brake_ready",
        ):
            self.assertEqual(s.ReturnProof("A").observe(replace(base, **{key: False})), "brake")
        for key, value in (
            ("request", "Q"),
            ("occupied", "B"),
            ("count", 2),
            ("load", 0.0),
            ("tick", 1),
            ("shift", 0.00101),
            ("margin", 0.019),
            ("force", 600.0),
            ("velocity", 0.18),
            ("y", math.nan),
        ):
            w = s.ReturnProof("A")
            self.assertEqual(w.observe(replace(base, **{key: value})), "brake")
            self.assertEqual(w.observe(base), "brake")

    def test_loaded_fault(self):
        for field, value in (
            ("velocity", -0.15),
            ("y", 1.19),
            ("load", 3.53),
            ("request", "Q"),
            ("view_valid", False),
            ("seams_clear", False),
            ("arms_clear", False),
            ("count", 2),
        ):
            w = s.ReturnProof("A")
            r = reading("A")
            for k in range(250):
                w.observe(replace(r, tick=k))
            self.assertEqual(w.state, "return")
            self.assertEqual(w.observe(replace(r, tick=250, **{field: value})), "brake")
            self.assertEqual(w.observe(replace(r, tick=251)), "brake")

    def test_return(self):
        for lane in s.LANES:
            w = s.ReturnProof(lane)
            r = reading(lane)
            for k in range(250):
                w.observe(replace(r, tick=k))
            self.assertEqual(w.state, "dock" if lane == "C" else "return")
            if lane != "C":
                for j in range(1, 6001):
                    u = j / 6000
                    y = r.y * (1 - 10 * u**3 + 15 * u**4 - 6 * u**5)
                    v = -r.y * 30 * u * u * (1 - u) ** 2 / 12
                    w.observe(replace(r, tick=249 + j, y=y, velocity=v))
            self.assertEqual(w.state, "dock")
            for _ in range(125):
                w.observe(replace(r, tick=w.last + 1, y=0.0))
            self.assertEqual(w.state, "handover")
            self.assertEqual(w.observe(replace(r, tick=w.last + 1, y=0.0, seams_clear=False)), "brake")
