import unittest

import numpy as np

from validation.soft import chords, echoes, hold, on_pad, span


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
