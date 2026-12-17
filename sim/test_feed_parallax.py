"""Synthetic K07 sensor checks. No solver or archived states."""

import unittest

import numpy as np

from sim import feed_parallax as p


def sample(d=1):
    line = np.full((273, 2), 0.555)
    for j in (1, 2):
        line[51 + d * j] = 0.245
    previous = line.copy()
    if d == 1:
        previous[51] = 0.245
    fan = np.where(d * (p.FAN[:, None] - np.array([-0.000055, 0.000065])) > 0, 0.245, 0.555)
    line[51] = fan[100]
    roof = np.repeat((0.10 + d * 0.015 * p.INSET)[:, None], 2, axis=1)
    return line, previous, fan, roof


class Parallax(unittest.TestCase):
    def test_edges(self):
        for d in (1, -1):
            line, prior, fan, roof = sample(d)
            self.assertEqual(p.classify(line, prior, fan, roof), "tilt compatible")
            grid = np.zeros((273, 2, 3))
            grid[51, :, 0] = 1.3975
            side, top = p.origins(line, grid)
            np.testing.assert_array_equal(side[100], grid[51])
            self.assertTrue((d * (top[:, :, 0] - 1.3975) > 0).all())

    def test_faults(self):
        for sensor, index, value in (
            (0, (48, 0), 0.24),
            (1, (51, 0), 0.555),
            (2, (100, 0), 0.555),
            (2, (150, 0), 0.555),
            (2, (131, 1), 0.20),
            (3, (2, 1), 0.11),
            (3, (0, 0), np.nan),
        ):
            arrays = sample()
            arrays[sensor][index] = value
            self.assertNotEqual(p.classify(*arrays), "tilt compatible")
        arrays = sample()
        arrays[3][:] = 0.1
        self.assertEqual(p.classify(*arrays), "unresolved tilt")

    def test_stop(self):
        r = np.full((5, 444, 2), 0.555)
        r[1, 51:54] = 0.245
        w = p.Latch()
        self.assertIsNone(w.observe(0, 0.10, r))
        self.assertEqual(w.observe(1, 0), (1, "low deck load"))
        self.assertEqual(w.observe(2, 1.7), (1, "low deck load"))
        self.assertIsNotNone(p.Latch().observe(0, 1.7))
        self.assertIsNotNone(p.Latch().observe(1, 1.7))
        r[1, :273] = sample()[0]
        self.assertEqual(p.Latch().observe(0, 1.7, r), (0, "lost silhouette"))
        self.assertEqual(p.Latch().observe(0, 0, r), (0, "low deck load"))
        r[0, 30] = 0.25
        self.assertEqual(p.Latch().observe(0, 1.7, r), (0, "other occupancy"))

    def test_matrix(self):
        self.assertEqual(
            {(v, p.peak_acceleration(k)) for k, (v, _) in p.PROFILES.items()},
            {(v, a) for v in (0.075, 0.15) for a in (0.28125, 0.5625)},
        )
