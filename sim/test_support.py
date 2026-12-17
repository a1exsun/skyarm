"""Twin load channel interlock tests, without a physics process."""

import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from support import Bearing, Forks, spacing


class SupportTests(unittest.TestCase):
    def test_preload_and_loss(self):
        b = Bearing(10.0)
        for _ in range(29):
            self.assertFalse(b.sample([4.0, 4.0], 0.002, False))
        self.assertFalse(b.sample([7.0, 0.1], 0.002, False))
        for _ in range(29):
            self.assertFalse(b.sample([4.0, 4.0], 0.002, False))
        self.assertTrue(b.sample([4.0, 4.0], 0.002, False))
        self.assertFalse(b.sample([3.0, 3.0], 0.002, True))
        self.assertTrue(b.failed)
        self.assertFalse(b.sample([4.0, 4.0], 0.002, True))

    def test_invalid_inputs(self):
        for weight in (None, False, float("nan"), 0.0, 31.0):
            with self.assertRaises(ValueError):
                Bearing(weight)
        for loads, dt in (
            ([8.0], 0.002),
            ([4.0, 4.0, 4.0], 0.002),
            ([4.0, 4.0], 0.06),
            ([4.0, 4.0], 0.001),
            ([float("nan"), 4.0], 0.002),
            ([4.0, -1.0], 0.002),
            (None, 0.002),
        ):
            b = Bearing(10.0)
            self.assertFalse(b.sample(loads, dt, False))
            self.assertTrue(b.failed)

    def test_speed_limit(self):
        b = Bearing(10.0)
        self.assertAlmostEqual(b.follow(0.05, 0.0, 0.002), 0.05006)
        self.assertAlmostEqual(b.follow(0.05, 40.0, 0.002), 0.04994)

    def test_insertion_alarm_stops_once(self):
        sim = Mock(estop=False, pick_watch=SimpleNamespace(reason="loss"))
        sim.model.opt.timestep = 0.002
        sim.sensor.return_value = [0.0]
        f = Forks(sim)
        f.mode = "insert"
        f.tick()
        f.tick()
        sim.trigger_estop.assert_called_once()
        sim.set_holding.assert_not_called()
        self.assertEqual(f.mode, "failed")

    def test_spread(self):
        for size in ((0.21, 0.205, 0.021), (0.308, 0.199, 0.012)):
            self.assertEqual(spacing(size, 0.0, 0.0), 0.051)
            self.assertIsNone(spacing(size, -0.025, 0.0))
            self.assertIsNone(spacing(size, 0.0, 0.02))
        self.assertIsNone(spacing((0.20, 0.205, 0.021), 0.0, 0.0))
        self.assertIsNone(spacing((0.0, 0.0, 0.1), 0.0, 0.0))
        self.assertEqual(spacing((0.13, 0.10, 0.062), 0.0, 0.0), 0.0)
        self.assertEqual(spacing((0.264, 0.208, 0.194), -0.025, 0.0), 0.0)
