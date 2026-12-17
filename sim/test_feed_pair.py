"""Synthetic public inputs only. No plant construction, camera or integration."""

import unittest

import numpy as np

from sim import feed_pair as p


def public(stock=False):
    enc = np.zeros(55)
    scan = np.full(p.dock.SHAPE, 0.555)
    if stock:
        enc[43:45] = 1.76
        scan[2, abs(p.dock.GRID - p.dock.ENTRY - 0.5) < 0.03] = 0.245
    return enc, scan


def beams(*centers):
    raw = np.full((5, 2, len(p.UP)), -1.0)
    for x in centers:
        raw[:2, :, abs(p.UP - x) < 0.0301] = 0.329
    return raw


class Pair(unittest.TestCase):
    def test_meter(self):
        self.assertEqual(len(p.approach(beams(-2.1, -0.5), True)), 2)
        for x in (-1.3, -0.8):
            with self.assertRaises(ValueError):
                p.approach(beams(x, -0.5), True)
        meter = p.Meter()
        for k in range(0, 5010, 10):
            ready = meter.update(k, beams(min(-0.7, -1.6 + 0.0002 * k)))
            if ready:
                break
        self.assertTrue(ready)
        self.assertEqual(meter.speed(k), 0)
        with self.assertRaises(ValueError):
            meter.update(k + 10, beams(-0.7, -0.3))

    def test_inventory(self):
        gate = p.Sweep("B")
        for k in range(0, 150, 10):
            ready = gate.check(k, *public(True), True, k >= 140)
            self.assertEqual(ready, k >= 130)
        for slot, value in ((40, 0.2), (43, 0.0), (44, 0.0), (39, 0.1), (37, float("nan"))):
            enc, scan = public(True)
            enc[slot] = value
            with self.assertRaises(ValueError):
                p.Sweep("B").check(0, enc, scan, True, False)
        for lane, stock in (("C", True), ("B", False)):
            with self.assertRaises(ValueError):
                p.Sweep(lane).check(0, *public(stock), True, False)

    def test_veto(self):
        for stop, move in ((False, False), (True, True)):
            with self.assertRaises(ValueError):
                p.Sweep("B").check(0, *public(True), stop, move)
        for slot in (2, 3, 35):
            gate = p.Sweep("B")
            enc, scan = public(True)
            enc[slot] = 1.0
            with self.assertRaises(ValueError):
                gate.check(0, enc, scan, True, False)
            with self.assertRaises(ValueError):
                gate.check(10, *public(True), True, False)
        with self.assertRaises(ValueError):
            p.Sweep("C").check(10, *public(), True, False)

    def test_handoff(self):
        for lane in ("B", "C"):
            watch = p.Unload(lane)
            for j, x in enumerate([6.70, 6.89, 6.915, 6.94, 6.98, 7.2] + [7.416] * 54):
                enc, scan = public(lane == "B")
                enc[0] = 0.6 if lane == "B" else 0
                scan[watch.i, abs(p.dock.GRID - x) < 0.03] = 0.245
                load = enc[30:].reshape(5, 5)[watch.i]
                if j <= 3:
                    load[0] = 1.0
                    load[1] = int(j > 0)
                if j >= 2:
                    load[2:] = [int(j < 5), 1.0, 1.0]
                state = watch.check(10 * j, enc, scan)
                if j == 3:
                    self.assertEqual(state, "overlap")
            self.assertEqual(state, "clear")

    def test_no_inferred_load(self):
        for x in (6.7, 7.416):
            enc, scan = public()
            scan[2, abs(p.dock.GRID - x) < 0.03] = 0.245
            with self.assertRaises(ValueError):
                p.Unload("C").check(0, enc, scan)
