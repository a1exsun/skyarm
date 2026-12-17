import unittest

import numpy as np

from validation.pick import bits, public, trigger


class Pick(unittest.TestCase):
    def test_trigger(self):
        event = dict(geometry_step=5, trigger_step=6, delivery_step=6)
        shot = dict(t=0.012, geometry_t=0.01)
        trigger(5, shot, event)
        with self.assertRaises(ValueError):
            trigger(5, shot, event | dict(delivery_step=7))
        with self.assertRaises(ValueError):
            trigger(5, shot | dict(geometry_t=0.012), event)

    def test_public(self):
        receipt = {"status", "speed", "distances", "velocity", "center", "target"}
        keys = {"rgb", "depth", "focal"}
        public(keys, receipt)
        with self.assertRaises(ValueError):
            public(keys | {"id"}, receipt)
        with self.assertRaises(ValueError):
            public(keys, receipt | {"qpos"})

    def test_bits(self):
        x = np.zeros((66, 3))
        y = x.copy()
        y[-1, 0] = -0.0
        self.assertFalse(bits(x, y))
        self.assertTrue(bits(y, y.copy()))
