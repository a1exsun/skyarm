"""Synthetic sensor traces only. No scene, replay or simulator imports."""

import unittest

from interlocks import Meter, VacuumWatch, VerticalPick, wrist_load


class MeterTest(unittest.TestCase):
    def trace(self, boxes, gap=0.10, gauge=None):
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
            seen = pulse(x + 0.06) if gauge is None else gauge(x + 0.06)
            feed, run, measurement = meter.update(x, y, seen, eye, at, not at, 100 <= stopped < 120, 0.002)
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

    def test_centre_line_gauge_on_yawed_items(self):
        # The eye sees 0.05..0.35; a yawed item covers the centre-line gauge only in the middle.
        def yawed(x):
            return 0.08 if 0.12 <= x < 0.28 else 0.0

        result, fault = self.trace([(0.30, 0.08)], gauge=yawed)
        self.assertIsNone(fault)
        self.assertEqual(result[0][1], 0.08)

        def split(x):  # belt under the gauge between two covered runs: two items side by side or a gap
            return 0.08 if 0.07 <= x < 0.18 or 0.21 <= x < 0.33 else 0.0

        self.assertEqual(self.trace([(0.30, 0.08)], gauge=split)[1], "height_invalid")

    def test_stopped_encoder_and_empty_belt(self):
        meter = Meter(0.06, 0.02, 0.62)
        for i in range(1000):
            self.assertEqual(
                meter.update(i * 0.0005, i * 0.0005, 0, False, False, True, False, 0.002), (True, True, None)
            )
        for _ in range(1000):
            self.assertEqual(meter.update(0.5, 0.5, 0.2, True, False, True, False, 0.002), (True, True, None))
        self.assertIsNone(meter.fault)


class PressureTest(unittest.TestCase):
    def primed(self):
        w = VacuumWatch()
        for i in range(151):
            ok = w.update(i * 0.002, [54.59] * 4)
            self.assertEqual(ok, i == 150)
        return w

    def test_stable_and_partial(self):
        self.assertIsNone(self.primed().reason)
        w = VacuumWatch()
        for i in range(450):
            self.assertFalse(w.update(i * 0.002, [54.3, 54.3, 2.8, 2.8]))
        self.assertIsNone(w.reason)

    def test_seating_pulse_cannot_unlock(self):
        w = VacuumWatch()
        for i in range(100):
            self.assertFalse(w.update(i * 0.002, [22.8, 20.7, 22.8 if i < 50 else 17.7, 18.6]))
        self.assertIsNone(w.reason)
        for i in range(150):
            self.assertFalse(w.update(0.2 + i * 0.002, [54.59] * 4))
        self.assertTrue(w.update(0.502, [54.59] * 4))

    def test_rapid_loss_latches(self):
        for pressure in (42.36, 10.92):
            w = self.primed()
            self.assertFalse(w.update(0.302, [pressure] * 4))
            self.assertEqual(w.reason, "loss")
            self.assertFalse(w.can_return([54.59] * 4))
            self.assertFalse(w.update(0.5, [54.59] * 4))

    def test_cut_requires_supported_return(self):
        w = self.primed()
        for i in range(1, 21):
            p = [54.59 - 2.7 * i * 0.002] * 4
            w.update(0.3 + i * 0.002, p)
        self.assertEqual(w.reason, "decay")
        self.assertTrue(w.can_return(p))
        self.assertFalse(w.can_return([43.91] * 4))
        w.update(0.342, [10] * 4)
        self.assertEqual(w.reason, "loss")

    def test_same_row_wrist_tare(self):
        # Recorded wrist force and nominal pressure from three independent healthy runs.
        for z, x, weight in [(256.25, -1.59, 9.81), (251.76, -2.52, 14.715), (242.1, 0.09, 24.525)]:
            held = wrist_load((x, 0, z), [54.59] * 4, 0.020, 27.5)
            self.assertAlmostEqual(held - 8.44, weight, delta=1.0)
        self.assertEqual(wrist_load((0, 0, -8.44), [2.8] * 4, 0.020, 27.5), 8.44)


class VerticalTest(unittest.TestCase):
    def guard(self, **overrides):
        values = dict(
            locked=True,
            stopped=True,
            present=True,
            gauge=(0.21, 0.012),
            size=(0.21, 0.15, 0.012),
            centre=(0.0, 0.0),
            reference=(0.0, 0.0),
            xy=(-0.025, 0.0),
            upright=True,
        )
        return VerticalPick.confirm(**(values | overrides))

    def test_require_stationary_confirmed_column(self):
        for bad in (
            dict(locked=False),
            dict(stopped=False),
            dict(present=False),
            dict(gauge=None),
            dict(gauge=(0.21, 0.021)),
            dict(gauge=(0.28, 0.012)),
            dict(reference=(0.003, 0.0)),
            dict(upright=False),
            dict(xy=(0.06, 0.0)),
        ):
            self.assertIsNone(self.guard(**bad))
        g = self.guard()
        self.assertTrue(g.vertical((-0.025, 0.0), True))
        self.assertFalse(g.vertical((-0.023, 0.0), True))
        self.assertFalse(g.vertical((-0.025, 0.0), False))

    def test_tracking_error_latches(self):
        g = self.guard()
        self.assertTrue(g.sample(0.006, True, True))
        self.assertFalse(g.sample(0.00599, True, True))
        self.assertFalse(g.sample(0.009, True, True))
        self.assertFalse(self.guard().sample(0.009, False, True))
        self.assertFalse(self.guard().sample(0.009, True, False))
