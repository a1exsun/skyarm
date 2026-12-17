"""Static factory geometry, equilibrium bounds and sampled withdrawal regressions."""

import unittest

import numpy as np

from sim import nero_handover as h


class Handover(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = h.Arm()

    def test_stock(self):
        model = self.arm.model
        np.testing.assert_allclose(h.bounds(model), [0.012715, 0.010022, 0.070799], atol=1e-6)
        np.testing.assert_allclose(model.eq_data[0, :5], [0, -1, 0, 0, 0])
        np.testing.assert_allclose(model.actuator_gear[-1], [1, 0, 0, 0, 0, 0])
        np.testing.assert_allclose(model.actuator_forcerange[-1], [-10, 10])
        np.testing.assert_allclose(model.jnt_actfrcrange[-2:], [[-10, 10], [-10, 10]])
        np.testing.assert_allclose(model.body_mass[-2:], [0.025, 0.025])
        np.testing.assert_allclose(model.geom_friction[[-3, -1], 0], 1.0)
        np.testing.assert_equal(model.geom_condim[[-3, -1]], 3)
        self.assertAlmostEqual(0.110 - (model.jnt_range[-2, 1] - model.jnt_range[-1, 0]), 0.010)

    def test_b9(self):
        for angle in (0, 45):
            for mu in (0.30, 0.52):
                self.assertLess(h.loads(angle, mu)[2], 0)
            self.assertGreater(h.offset_deficit(self.arm.model, angle, 1), 0)
            tangent, margin = h.balance(h.B9, angle, 0.025, 1)
            self.assertGreater(min(margin), 0)
            self.assertAlmostEqual(sum(tangent), 9.81 * np.cos(np.deg2rad(angle)))
            self.assertAlmostEqual(0.04 * (tangent[0] - tangent[1]), 0.025 * 9.81 * np.sin(np.deg2rad(angle)))
        self.assertAlmostEqual(h.loads(90, 1)[1], 0.095)
        self.assertGreater(h.vertical_deficit(self.arm.model, 1), 0.081)
        self.assertGreater(h.probe(self.arm, 0.64, 0.48, h.B9, 90)[0][0], 0.040)
        with self.assertRaisesRegex(ValueError, "no joint solution"):
            h.probe(self.arm, 0.45, 0.48, h.B9, 90)

    def test_small(self):
        tangent, margin = h.balance(h.SMALL, 90, 0.015, 0.30)
        np.testing.assert_allclose(tangent, [0.44145, -0.44145])
        self.assertGreater(min(margin), 0.79)
        with self.assertRaisesRegex(ValueError, "no joint solution"):
            h.probe(self.arm, 0.45, 0.30, h.SMALL, 90)
        for span, height in ((0.64, 0.30), (0.45, 0.48), (0.64, 0.48)):
            (gap, other), error = h.probe(self.arm, span, height, h.SMALL, 90)
            self.assertGreater(gap, 0.01999)
            self.assertGreater(other, 0.00399)
            self.assertLess(error, 1e-6)
