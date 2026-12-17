"""Pure K06 geometry and public signal counterexamples."""

import math
import unittest

import numpy as np

from sim import feed_slope as s


class Entry(unittest.TestCase):
    def setUp(self):
        self.enc = np.zeros(55)
        self.enc[35] = 1.7658
        self.r = np.full(s.dock.SHAPE, 0.555)
        self.r[1, 39:41] = 0.245

    def test_facets(self):
        for case, (_, ease, pitch) in s.CASES.items():
            last = np.array([1.31, 0.0])
            for x, z, w, a in s.spans(case):
                half = w / 2 * np.array([math.cos(a), math.sin(a)])
                np.testing.assert_allclose([x, z] - half, last, atol=1e-12)
                last = [x, z] + half
                self.assertAlmostEqual(last[1], s.height(case, last[0]))
                self.assertLessEqual(abs(math.tan(a)), 0.38 / (5 - ease) + 1e-12)
                if x < 1.31 + ease:
                    self.assertAlmostEqual(half[0] * 2, pitch)
            np.testing.assert_allclose(last, [6.91, -0.38])
        self.assertEqual(list(s.spans("slow")), list(s.dock.spans("B")))

    def test_independent(self):
        for k, (speed, _, _) in s.CASES.items():
            w = s.Watch(k)
            for j in range(800):
                w.update(j, self.enc, self.r if j % 10 == 0 else None)
            self.assertEqual(w.speed, speed)
            self.enc[35] = 0
            w.update(800, self.enc, self.r)
            self.enc[35] = 1.7658
            self.r[1, 41, 1] = 0.245
            for j in range(801, 2051):
                v = w.speed
                w.update(j, self.enc, self.r if j % 10 == 0 else None)
                self.assertLessEqual(w.speed, v)
            self.assertEqual(w.first, [800, "low deck load"])
            self.assertEqual(w.alarms[1], [810, ["lost silhouette"]])
            self.assertTrue(w.done)
            self.assertEqual(w.speed, 0)
            self.r[1, 41, 1] = 0.555

    def test_optical(self):
        self.r[1, 41, 0] = 0.245
        w = s.Watch("fine")
        w.update(0, self.enc, self.r)
        self.assertEqual(w.first, [0, "lost silhouette"])
        self.assertEqual(w.speed, 0)
        self.r[1, 41, 0] = np.nan
        with self.assertRaises(ValueError):
            s.curtain(self.r)

    def test_reject(self):
        for i in (0, 35, 44):
            enc = self.enc.copy()
            enc[i] = np.nan if i == 35 else 1
            w = s.Watch("ease")
            with self.assertRaises(ValueError):
                w.update(0, enc, self.r)
            with self.assertRaises(ValueError):
                w.update(0, self.enc, self.r)
