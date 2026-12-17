"""No-solver counterexamples for handover evidence."""

import unittest

import numpy as np

import handover_replay as replay


class Audit(unittest.TestCase):
    def test_exposure(self):
        center = np.array([0.0, 0.0, 0.04])
        rot = np.diag([-1.0, 1.0, -1.0])
        frame = replay.stamp(15999, 32.0, center, rot)
        self.assertEqual(frame["normal"], [0.0, 0.0, 1.0])
        self.assertAlmostEqual(frame["paper"][2], 0.0801)
        for k, t in ((15999, 31.998), (16000, 32.0), (0, 0.0)):
            with self.assertRaisesRegex(ValueError, "clock"):
                replay.stamp(k, t, center, rot)

    def test_force(self):
        z = dict(
            t=[0],
            contact_step=np.array([0, 0]),
            contact_geom=np.array([[4, 26], [50, 4]]),
            contact_frame=np.tile(np.eye(3), (2, 1, 1)),
            contact_force=np.array([[3.0, 0.0, -1.0], [4.0, 0.0, 2.0]]),
        )
        support = replay.contacts(z)
        np.testing.assert_array_equal(support[0, [2, 4]], [[3.0, 1.0], [4.0, 2.0]])
        z["contact_geom"][0, 0] = 1
        with self.assertRaisesRegex(ValueError, "pair"):
            replay.contacts(z)

    def test_state(self):
        state = np.zeros(248)
        changed = state.copy()
        changed[-1] = 1e-12
        for value in (changed, state[:-1]):
            with self.assertRaisesRegex(ValueError, "integration"):
                replay.same("integration", value, state, 16000)
