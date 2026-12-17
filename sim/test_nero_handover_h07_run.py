"""Synthetic delivery, evidence and stop bounds. Never start a station."""

import unittest

import numpy as np

from sim import nero_handover_h07_run as record


def schedule(case):
    phases = {"unload": [15150, 15600], "open": [15600, 16500], "leave": [16500, 17250]}
    rows = np.zeros((17250, 16))
    rows[:, 9] = np.arange(len(rows)) * 1e-6
    return record.Delivery(case, phases, rows)


def sample(step):
    deck = 2 if step < 1000 else 1.5
    return [step - 1, deck, 2 - deck, 3, 3, 2 - deck, 0, 0] if step else None


class Recorder(unittest.TestCase):
    def test_delivery(self):
        for case, first in (("normal", 15150), ("late", 15220)):
            program = schedule(case)
            for step in range(first + 1):
                raw = sample(step)
                index, command = program.next_command(raw)
                if step == 15149:
                    raw[0] = -1
                if 15150 <= step < first:
                    self.assertEqual(index, 15149)
                    self.assertEqual(command[9], 15149 * 1e-6)
                    self.assertEqual(program.delivered[0], 15148 if step < 15170 else step - 1)
                    self.assertFalse(program.gate.cleared)
            self.assertEqual(index, 15150)
            self.assertEqual(program.gate.cleared, {"unload"})
            self.assertIsNone(program.gate.reason)
            self.assertFalse(program.emergency)

    def test_emergency(self):
        program = schedule("brake")
        for step in range(15002):
            index, command = program.next_command(sample(step))
            if step >= 14500:
                self.assertEqual(program.emergency, step == 14500)
                self.assertEqual(index, 14499)
                self.assertEqual(command[9], 14499 * 1e-6)
        self.assertEqual(program.gate.reason, "emergency")
        self.assertTrue(program.gate.stationary_window)
        program.next_command(None)
        self.assertFalse(program.gate.stationary_window)
        self.assertEqual(program.gate.reason, "emergency")
        with self.assertRaises(ValueError):
            schedule("all")

    def test_signed_margins(self):
        q = np.zeros((1, 25))
        q[0, [14, 15, 23, 24]] = [0.051, -0.03, 0.01, 0.001]
        command = np.zeros((1, 16))
        force = command.copy()
        command[0, [7, 15]] = [0.021, 0.045]
        force[0, [7, 15]] = [-10, -10.1]
        np.testing.assert_allclose(
            record.margins(q, command, force)[0],
            [0.051, 0.03, 0.01, -0.001, -0.001, 0.02, 0.04, 0.051, 0.021, 0.045, 0, -0.1],
        )

    def test_partial_and_stop(self):
        log = {"gate": np.zeros((3, 9)), "trim": np.zeros((3, 3)), "emergency": np.zeros(3, bool)}
        log["gate"][1:, 6] = 1
        log["trim"][2, 1] = 1e-6
        states = np.arange(12).reshape(4, 3)
        partial = record.archive.prefix(log, states, 2, [])
        self.assertEqual(record.first_events(partial)["unload"], 1)
        self.assertIsNone(record.first_events(partial)["trim"])
        np.testing.assert_array_equal(partial["integration"][-1], states[2])
        self.assertFalse(record.finished(26000, None, True))
        self.assertFalse(record.finished(2509, 10, True))
        self.assertTrue(record.finished(2510, 10, True))
        self.assertFalse(record.finished(5009, 10, False))
        self.assertTrue(record.finished(5010, 10, False))
