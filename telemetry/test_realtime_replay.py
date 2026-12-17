"""Negative fixtures for the frozen script recording. No runtime or renderer."""

import unittest

import numpy as np

import realtime_replay as replay


class Audit(unittest.TestCase):
    def test_heartbeat(self):
        beats = [100, 200, 300]
        with self.assertRaisesRegex(ValueError, "heartbeat evidence"):
            replay.heartbeat(beats)
        with self.assertRaisesRegex(ValueError, "heartbeat evidence"):
            replay.heartbeat(beats[::-1])

    def test_exposure(self):
        events = [
            dict(shot=i, sha256=str(i), geometry_step=k, trigger_step=k + 1, delivery_step=k + 1)
            for i, k in enumerate((1405, 4625, 19875), 1)
        ]
        replay.fresh(events)
        for altered in (
            events[:2],
            events[:2] + [dict(events[2], sha256="1")],
            events[:2] + [dict(events[2], geometry_step=4625)],
        ):
            with self.assertRaises(ValueError):
                replay.fresh(altered)

    def test_terminal(self):
        z = dict(final_t=39.752, final_qpos=np.zeros(25), final_qvel=np.zeros(24), final_ctrl=np.zeros(16))
        replay.terminal(z, True)
        for field in z:
            with self.assertRaisesRegex(ValueError, "missing terminal"):
                replay.terminal({key: value for key, value in z.items() if key != field}, True)
