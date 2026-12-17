"""Pure layout and indexed drive checks."""

import math
import unittest

import line


class LineTest(unittest.TestCase):
    def test_layout(self):
        sizes = [(0.34, 0.29, 0.2)] * 30
        xyz = line.positions(sizes, [0.05] * 30, 0.75)
        span = 0.34 * math.cos(0.05) + 0.29 * math.sin(0.05)
        self.assertAlmostEqual(xyz[0][0] + span / 2, -0.57)
        self.assertAlmostEqual(xyz[0][0] - xyz[1][0] - span, 0.1)
        self.assertGreater(xyz[-1][0] - span / 2, line.START)
        for bad in (sizes[:-1], [(0.36, 0.30, 0.1)] * 30, [(0.25, 0.35, 0.1)] * 30):
            with self.assertRaises(ValueError):
                line.positions(bad, [0.05] * len(bad), 0.75)

    def test_all_to_one(self):
        drive = line.Indexer()
        dt = 0.002
        v = 0.0
        for _ in range(30):
            self.assertFalse(drive.request(True, True, False, True))
            start = drive.travel
            for _ in range(2200):
                run = drive.request(drive.travel - start < 0.35, False, False, v == 0)
                v = max(0.0, min(0.15, v + (0.004 if run else -0.004)))
                drive.travel += v * dt
            self.assertIsNone(drive.stop_reason)
            self.assertEqual(v, 0.0)
            self.assertGreaterEqual(drive.travel - start, 0.56)
        self.assertLess(drive.travel + 0.285, line.LENGTH - 0.1)

    def test_jam(self):
        for held, end, occupied in ((True, False, False), (False, True, False), (False, False, True)):
            drive = line.Indexer()
            drive.request(True, True, False, True)
            self.assertTrue(drive.request(True, False, False, True))
            drive.travel = 0.57
            self.assertFalse(drive.request(occupied, held, end, True))
            self.assertTrue(drive.stop_reason)
            self.assertFalse(drive.request(False, False, False, True))
