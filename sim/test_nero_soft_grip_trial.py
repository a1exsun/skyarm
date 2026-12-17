"""Pure synthetic evidence and clock controls."""

import unittest

import numpy as np

from sim import nero_soft_grip_score as score
from sim import nero_soft_grip_trial as trial


class PairedTest(unittest.TestCase):
    def test_window(self):
        self.assertEqual(trial.STEPS, 37000)
        self.assertEqual(sum(round(trial.PHASES[k] / trial.DT) for k in ("approach", "close", "load", "lift")), 18000)
        self.assertEqual(round(trial.PHASES["hold"] / trial.DT), 1000)
        for seconds in trial.PHASES.values():
            self.assertEqual(round(seconds / trial.DT) % trial.BLOCK, 0)

    def test_force(self):
        actual = trial.forces(np.array([1, -1, 5]), np.array([3, 3, 1]), np.arange(6.0))
        np.testing.assert_array_equal(actual, [[1, 2, 3, 0, 0, 0], [0] * 6, [5, 0, 0, 0, 0, 0]])

    def test_pad(self):
        p = np.array([[0.009, 0, 0], [0.011, 0, 0], [0, 0, 0.0002], [0, 0, 0]])
        n = np.array([[0.0, 0.0, -1]] * 3 + [[0.0, 1.0, 0.0]])
        np.testing.assert_array_equal(score.pad(p, n), [True, False, False, False])

    def test_frame(self):
        q = np.array([[1.0, 0, 0, 0], [0, 0, 1, 0]])
        a, b = score.rotations(q)
        np.testing.assert_array_equal(a, np.eye(3))
        np.testing.assert_array_equal(b, np.diag([-1, 1, -1]))
