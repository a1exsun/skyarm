"""H05 pure schedule and weighing checks."""

import unittest

import numpy as np

from sim import nero_handover_h05 as h05


class H05(unittest.TestCase):
    def test_reference(self):
        phases, original = h05.h04.plan()
        schedule, first = h05.plan("A")
        self.assertEqual(phases, schedule)
        for key in original:
            if key != "ctrl":
                np.testing.assert_array_equal(original[key], first[key])
        arm = np.arange(16) % 8 != 7
        np.testing.assert_array_equal(original["ctrl"][:, arm], first["ctrl"][:, arm])
        np.testing.assert_allclose(first["ctrl"][7600:8100, 7::8], 0.021)
        self.assertLessEqual(abs(first["ctrl"] - original["ctrl"]).max(), 0.002000001)
        with self.assertRaises(ValueError):
            h05.plan("C")

    def test_descent(self):
        phases, first = h05.plan("A")
        schedule, second = h05.plan("B")
        self.assertEqual(len(second["ctrl"]), 17050)
        for key in first:
            np.testing.assert_array_equal(first[key][:13690], second[key][:13690])
            for label, (_, end) in phases.items():
                np.testing.assert_array_equal(first[key][end - 1], second[key][schedule[label][1] - 1])
        for label in ("lower", "unload", "open"):
            a, b = phases[label]
            times = h05.source_ticks(label, b - a)
            self.assertTrue(np.all(np.diff(times) > 0))
            self.assertLessEqual(np.diff(times).max(), 1.0000001)
        self.assertTrue(np.isfinite(second["ctrl"]).all())
        self.assertLess(abs(np.diff(second["ctrl"], axis=0)).max(), 0.01)

    def test_support(self):
        sample = np.column_stack((2 * np.arange(51), np.ones(51) * 0.5, np.ones(51) * (h05.WEIGHT - 0.5)))
        self.assertTrue(h05.supported(sample))
        self.assertFalse(h05.supported(sample, release=True))
        sample[:, 1:] = [h05.WEIGHT, 0]
        self.assertTrue(h05.supported(sample, release=True))
        for row in ([0, h05.WEIGHT, 0], [50, 0, h05.WEIGHT], [50, 1.8, -0.3], [50, np.nan, 0], [50, 1.6, 0]):
            sample[25] = row
            self.assertFalse(h05.supported(sample))
