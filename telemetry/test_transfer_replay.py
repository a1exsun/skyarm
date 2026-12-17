"""Synthetic t01 tamper cases without engine or renderer."""

import unittest

import numpy as np

import transfer_replay as replay


class Audit(unittest.TestCase):
    def test_target(self):
        z = {k: np.array([float(i)]) for i, k in enumerate(("goal", "ctrl", "press", "carry"))}
        pin = replay.hashlib.sha256(np.arange(4, dtype=float).tobytes()).hexdigest()
        replay.targets(z, pin)
        with self.assertRaisesRegex(ValueError, "planned inputs"):
            replay.targets(dict(z, goal=z["ctrl"]), pin)

    def test_speed(self):
        t = np.arange(1, 1251) * 0.002
        u = np.clip(np.minimum(t, 2.5 - t) / 0.5, 0, 1)
        v = np.zeros(1510)
        v[10:1260] = 0.15 * (u**3 * (10 - 15 * u + 6 * u * u))
        replay.belt_program(v, 10)
        v[500] += 1e-6
        v[501] -= 1e-6
        with self.assertRaisesRegex(ValueError, "speed"):
            replay.belt_program(v, 10)

    def test_frame(self):
        stamp = dict(shot="place", step=17125, t=34.25, receive_travel_m=0.0)
        replay.frame_stamp(stamp, 17125, 34.25, 0.0)
        for change in ({"step": 17126}, {"shot": "raise"}, {"t": 34.252}, {"receive_travel_m": 0.001}):
            with self.assertRaisesRegex(ValueError, "frame"):
                replay.frame_stamp(stamp | change, 17125, 34.25, 0.0)
