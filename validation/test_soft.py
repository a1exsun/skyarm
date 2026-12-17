import unittest

import numpy as np

from validation.soft import hold, on_pad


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
