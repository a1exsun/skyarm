"""Synthetic sensor traces only. No scene, replay or simulator imports."""

import unittest

from interlocks import Meter


class MeterTest(unittest.TestCase):
    def trace(self, boxes, gap=0.10):
        meter = Meter(0.06, 0.02, 0.62)
        # Rectangular pulses in encoder coordinates, not parcel states.
        intervals = []
        lead = 0.05
        for length, height in boxes:
            intervals.append((lead, lead + length, height))
            lead += length + gap

        def pulse(x):
            return next((h for lo, hi, h in intervals if lo <= x < hi), 0.0)

        x = y = v = w = 0.0
        result = []
        stopped = 0
        arrival = 0.67
        prev = False
        for _ in range(12000):
            eye = bool(pulse(x))
            if eye and not prev:
                arrival = y + 0.62
            prev = eye
            at = y >= arrival and stopped < 100
            if at or stopped:
                stopped += 1
            if stopped > 150:
                stopped = 0
                arrival = float("inf")
            feed, run, measurement = meter.update(x, y, pulse(x + 0.06), eye, at, not at, 100 <= stopped < 120, 0.002)
            if measurement:
                result.append(measurement)
            if meter.fault:
                self.assertFalse(feed or run)
                break
            if stopped and stopped < 140:
                self.assertFalse(feed)
            v = max(0, min(0.25, v + (0.004 if feed else -0.004)))
            w = max(0, min(0.25, w + (0.004 if run else -0.004)))
            x += v * 0.002
            y += w * 0.002
            if len(result) == len(boxes) and stopped > 130:
                break
        return result, meter.fault

    def test_continuous_infeed(self):
        for boxes in (
            [(0.337, 0.154), (0.272, 0.133), (0.264, 0.194)],
            [(0.338, 0.134), (0.328, 0.131), (0.278, 0.150)],
            [(0.215, 0.034), (0.210, 0.021), (0.308, 0.012)],
            [(0.35, 0.20), (0.35, 0.20), (0.35, 0.20)],
        ):
            result, fault = self.trace(boxes)
            self.assertIsNone(fault)
            self.assertEqual(len(result), len(boxes))
            for (length, h), (expected, height) in zip(result, boxes, strict=True):
                self.assertAlmostEqual(length, expected, delta=0.001)
                self.assertEqual(h, height)

    def test_reject_malformed_pulses(self):
        for length in (0.493, 0.490, 0.056):
            measured, reason = self.trace([(length, 0.15)])
            self.assertTrue(reason)
            self.assertFalse(measured)
        for gap in (0.0, 0.02, 0.04):
            self.assertTrue(self.trace([(0.22, 0.10), (0.22, 0.10)], gap)[1])

    def test_stopped_encoder_and_empty_belt(self):
        meter = Meter(0.06, 0.02, 0.62)
        for i in range(1000):
            self.assertEqual(
                meter.update(i * 0.0005, i * 0.0005, 0, False, False, True, False, 0.002), (True, True, None)
            )
        for _ in range(1000):
            self.assertEqual(meter.update(0.5, 0.5, 0.2, True, False, True, False, 0.002), (True, True, None))
        self.assertIsNone(meter.fault)
