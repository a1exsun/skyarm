import unittest

import numpy as np

from validation.soft import chords, echoes, hold, on_pad, residual, span


class Soft(unittest.TestCase):
    def test_separate_layers(self):
        low = np.full((5, 2), 0.01)
        low[1, 1] = 0
        pressure = np.ones((5, 2))
        pressure[2, 0] = 0
        self.assertEqual(
            hold(low, np.array([0.02, 0.02, 0.02, 0.014, 0.02]), pressure, np.array([0, 0, 0, 0, 1])).tolist(),
            [True, False, False, False, False],
        )

    def test_pad(self):
        p = np.array([[0, 0, 0], [0.012, 0, 0], [0, 0, 0.001], [0, 0, 0]])
        axis = np.tile([0, 0, -1], (4, 1))
        axis[3, 2] = 1
        self.assertEqual(on_pad(p, axis).tolist(), [True, False, False, False])

    def test_mixed_returns(self):
        a, b = [chords([0, y, 0.03], np.eye(3), [0.03] * 3) for y in (-0.1, 0.1)]
        closest = np.minimum(a, b)
        error, mixed, visible = echoes([a, b], np.where(np.isfinite(closest), closest, -1))
        self.assertEqual((error, visible), (0, 2))
        self.assertGreater(mixed, 0)

    def test_drum_extent(self):
        r = np.array([[[1, 0, 0], [0, 0, 1], [0, -1, 0]]])
        np.testing.assert_allclose(span(r, [0.03, 0.21]), [[0.03, 0.21, 0.03]])
        np.testing.assert_allclose(chords([0, 0, 0.005], r[0], [0.03, 0.21])[0, :, 280], 0.149)

    def test_contact_not_on_claimed_face(self):
        nodes = np.zeros((1, 105, 3))
        nodes[0, [1, 2], :2] = np.eye(2)
        nodes[0, 70:73] = nodes[0, :3] + [0, 0, 0.009]
        data = dict(
            flexvert_xpos=nodes,
            contact_flex=np.array([[0, 1], [1, 0]]),
            contact_elem=np.zeros((2, 2), int),
            contact_vert=np.full((2, 2), -1),
            contact_dist=np.zeros(2),
            contact_pos=np.array([[0.2, 0.2, 0.0005], [0.2, 0.2, 0.0025]]),
        )
        face = np.array([[0, 1, 2]])
        err = residual(data, np.zeros(2, int), [face, face + 70], [0.0005, 0.0085])
        np.testing.assert_allclose(err, [0, 0.002], atol=1e-14)
