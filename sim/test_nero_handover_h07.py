"""Synthetic instrument packets only. No stepping, kinematics or parcel data."""

import unittest

import numpy as np

from sim import nero_handover_h07 as h07


def send(g, deck=1.5, press=3, speed=0, delay=0, emergency=False, fingers=None):
    lift = g.weight - deck
    return g.next_command(
        [g.clock - 1 - delay, deck, lift, press, press, lift if fingers is None else fingers, speed, 0], emergency
    )


def waiting(weight=2.0, start=200):
    phases = {"unload": [start, start + 60], "open": [start + 60, start + 120], "leave": [start + 120, start + 870]}
    rows = np.zeros((start + 870, 16))
    rows[start:, 9:11] = [0.01, -0.005]
    g = h07.Commands(phases, rows)
    g.next_command(None)
    while g.cursor < start:
        g.next_command([g.clock - 1, weight, 0, 0, 0, 0, 0, 0])
    return g


def trimmed():
    g = waiting()
    # The scale-only samples must first leave the 51-packet preload window.
    for _ in range(50 + 60 + 1):
        send(g)
    if g.wait != 1 or g.trim != h07.STEP:
        raise AssertionError("fixture did not reach the first correction")
    return g


class H07(unittest.TestCase):
    def test_release_and_retreat(self):
        g = trimmed()
        self.assertEqual(g.trim, h07.STEP)
        for _ in range(50):
            self.assertEqual(send(g, 1.94)[0], 259)
        self.assertEqual(send(g, 1.94)[0], 260)
        previous = g.applied
        while g.cursor < 1070:
            _, command = send(g, 2, 0)
            self.assertLessEqual(abs(previous - g.applied), h07.STEP)
            np.testing.assert_allclose(command[9:11], [0.01 + g.applied, -0.005 - g.applied / 2])
            self.assertEqual(command[15], 0)
            previous = g.applied
        self.assertEqual(g.applied, 0)
        self.assertIsNone(g.reason)

    def test_measured_reference_and_reset(self):
        g = waiting(4)
        for _ in range(60):
            send(g, 3)
        for _ in range(50):
            send(g, 3.88)
        send(g, 3.79)
        for _ in range(50):
            self.assertEqual(send(g, 3.88)[0], 259)
        self.assertEqual(send(g, 3.88)[0], 260)
        send(g, 3.79, 0)
        self.assertEqual(g.reason, "lost deck")

    def test_timeout_and_hold(self):
        g = trimmed()
        for _ in range(998):
            previous = g.trim
            _, last = send(g)
            self.assertTrue(0 <= g.trim - previous <= h07.STEP + 1e-16)
        self.assertEqual(g.trim, h07.LIMIT)
        self.assertIsNone(g.reason)
        np.testing.assert_array_equal(send(g)[1], last)
        self.assertEqual(g.reason, "timeout open")
        for _ in range(501):
            np.testing.assert_array_equal(send(g)[1], last)
        self.assertTrue(g.stationary_window)
        send(g, speed=0.011)
        self.assertEqual(g.rest, 0)
        send(g, 2, 0, emergency=True)
        self.assertEqual(g.reason, "timeout open")
        self.assertNotIn("open", g.cleared)

    def test_rebound_and_disagreement(self):
        for bad, reason in [
            ({"deck": 2.01}, "rebound"),
            ({"deck": 0}, "lost preload"),
            ({"press": 0}, "lost preload"),
            ({"fingers": 0}, "inconsistent load"),
            ({"deck": 1.99, "fingers": -0.01}, "rebound"),
            ({"deck": np.nan}, "invalid"),
        ]:
            g = trimmed()
            _, last = send(g)
            np.testing.assert_array_equal(send(g, **bad)[1], last)
            self.assertEqual(g.reason, reason)
            for _ in range(60):
                np.testing.assert_array_equal(send(g, 2)[1], last)
            self.assertNotIn("open", g.cleared)

    def test_late_and_stale(self):
        g = waiting()
        for i in range(20):
            self.assertEqual(send(g, delay=i + 1)[0], 199)
        for _ in range(50):
            self.assertEqual(send(g)[0], 199)
        self.assertEqual(send(g)[0], 200)
        g = trimmed()
        _, last = send(g)
        for i in range(21):
            np.testing.assert_array_equal(send(g, delay=i + 1)[1], last)
        self.assertEqual(g.reason, "stale")

    def test_emergency_and_rest_reset(self):
        g = waiting(start=14500)
        for i in range(501):
            self.assertEqual(send(g, 0, emergency=i == 0)[0], 14499)
        self.assertTrue(g.stationary_window)
        send(g, 0, 0)
        self.assertEqual(g.rest, 0)
        self.assertEqual(g.reason, "emergency")
        self.assertFalse(g.cleared)
