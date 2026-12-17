"""No-engine negative fixtures for compact evidence."""

import unittest

import numpy as np

import pick_replay as replay


class Audit(unittest.TestCase):
    def test_segment(self):
        a = np.arange(6)
        original = replay.segment(0, {"contact_step": a})
        for start, rows in ((500, a), (0, a[::-1]), (0, a[:-1]), (0, a.astype(float))):
            self.assertNotEqual(original, replay.segment(start, {"contact_step": rows}))

    def test_terminal(self):
        z = dict(final_qpos=[], final_qvel=[], final_t=0, final_ctrl=[])
        replay.terminal(z, True)
        for key in z:
            with self.assertRaisesRegex(ValueError, "missing terminal"):
                replay.terminal({k: v for k, v in z.items() if k != key}, True)

    def test_control(self):
        for name in ("ctrl", "distances"):
            a = np.zeros((2, 3))
            b = a.copy()
            b[1, 2] += 1e-6
            with self.assertRaisesRegex(ValueError, name):
                replay.same(name, b, a, 1)
