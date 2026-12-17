"""No stepping. Model comparison, calibrated sensor vectors and synthetic interlock cases."""

import unittest

import numpy as np

from sim import nero_handover_h06 as policy
from sim import nero_handover_h06_trial as trial


def packet(gate, deck=2.0, wrist=0.0, press=3.0, speed=0.0):
    return [gate.clock - 1, deck, wrist, press, press, wrist, speed, 0.0]


class H06(unittest.TestCase):
    def test_instruments(self):
        m = trial.instruments()
        h04 = trial.nero_handover_h05.h04
        base = trial.nero.build(h04.trial.scene(), h04.MOUNTS).compile()
        self.assertEqual((m.nq, m.nv, m.nu, m.neq, m.nsensordata), (25, 24, 16, 2, 46))
        for field in ("qpos0", "jnt_range", "actuator_gainprm", "actuator_forcerange", "eq_data", "dof_damping"):
            np.testing.assert_array_equal(getattr(m, field), getattr(base, field))
        for field in ("size", "pos", "friction", "solref", "solimp", "priority"):
            np.testing.assert_array_equal(getattr(m.geom("feed_belt"), field), getattr(base.geom("feed_belt"), field))
        for name in trial.BODIES:
            for field in ("mass", "inertia", "ipos", "quat"):
                np.testing.assert_array_equal(getattr(m.body(name), field), getattr(base.body(name), field))
        self.assertEqual(m.body("deck").jntnum[0], 0)
        reader = trial.Reader()
        raw = np.zeros(46)
        raw[2] = 0.4
        axes = reader.arm.pose(np.zeros(7))[1][2] @ np.array(reader.rotations)
        cells = raw[3:21].reshape(3, 6)
        cells[:, 3:] = 9.81 * axes
        cells[0, :3] = axes[0] * (9.81 * reader.mass.sum() + 1.6)
        cells[1:, :3] = axes[1:] * (9.81 * 0.025 + 0.8)
        cells[1:, 2] -= 3
        np.testing.assert_allclose(reader.read(10, raw), [10, 0.4, 1.6, 3, 3, 1.6, 0, 0], atol=1e-5)
        self.assertIsNone(reader.read(10, raw[:-1]))

    def test_normal_and_late(self):
        for case in ("normal", "late"):
            c = trial.Commands(case)
            g = c.gate
            self.assertEqual(c.next_command(None)[0], 0)
            np.testing.assert_allclose(c.rows[0, 7::8], 0.00005)
            self.assertTrue(np.all(np.diff(c.rows[:200, 7::8], axis=0) >= 0))
            start = c.phases["unload"][0]
            for _ in range(18000):
                if g.cursor < start - 80 or g.cursor > c.phases["open"][0]:
                    sample = packet(g, press=0)
                elif g.cursor <= start:
                    sample = packet(g, 0.5, 1.5)
                else:
                    sample = packet(g)
                index, _ = c.next_command(sample)
                if index == start:
                    self.assertEqual(g.clock - 1, start + (70 if case == "late" else 0))
                if g.stationary_window:
                    break
            self.assertEqual(g.cursor, len(c.rows))
            self.assertEqual(g.cleared, {"unload", "open", "leave"})
            self.assertTrue(g.stationary_window)
            self.assertIsNone(g.reason)

    def test_brake(self):
        c = trial.Commands("brake")
        c.next_command(None)
        g = c.gate
        while g.clock < 14500:
            c.next_command(packet(g))
        for _ in range(20):
            index, command = c.next_command(packet(g, 0, 2, speed=0.11))
            self.assertEqual(index, 14499)
            np.testing.assert_array_equal(command, c.rows[14499])
        self.assertEqual(g.reason, "emergency")
        self.assertEqual(g.rest, 0)
        for _ in range(500):
            c.next_command(packet(g, 0, 2))
        self.assertFalse(g.stationary_window)
        c.next_command(packet(g, 0, 2))
        self.assertTrue(g.stationary_window)
        c.next_command(packet(g, 0, 0, 0))
        self.assertFalse(g.stationary_window)
        self.assertFalse(g.cleared)

    def test_rejections(self):
        phases = {"unload": [200, 300], "open": [300, 400], "leave": [400, 500]}

        def waiting():
            g = policy.Interlock(phases)
            g.tick(None)
            while g.cursor < 200:
                g.tick(packet(g, press=0))
            return g

        g = waiting()
        for _ in range(policy.TIMEOUT):
            self.assertEqual(g.tick(packet(g, 0.0, 2)), 199)
        self.assertEqual(g.reason, "timeout unload")
        for bad in (None, [np.nan] * 8, [500] * 8):
            g = waiting()
            g.tick(bad)
            self.assertEqual(g.reason, "invalid")
        g = waiting()
        for _ in range(21):
            g.tick([1, 2, 0, 3, 3, 0, 0, 0])
        self.assertEqual(g.reason, "stale")
        g = waiting()
        for _ in range(51):
            g.tick(packet(g, 0.5, 1.5))
        self.assertIn("unload", g.cleared)
        g.tick(packet(g, 0, 2))
        self.assertEqual(g.reason, "lost preload")
        g = waiting()
        for _ in range(51):
            g.tick(packet(g, 0.5, 1.5))
        while g.cursor < 300:
            g.tick(packet(g, 0.5, 1.5))
        for _ in range(50):
            self.assertEqual(g.tick(packet(g)), 299)
        self.assertEqual(g.tick(packet(g)), 300)
        g.tick(packet(g, 0, 0, 0))
        self.assertEqual(g.reason, "lost deck")
        self.assertNotIn("leave", g.cleared)
