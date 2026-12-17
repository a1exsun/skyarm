"""Analytic P04 controls, without a simulator or sampled images."""

import unittest

import numpy as np

from perception import flag_capture, flag_score


class FlagTrial(unittest.TestCase):
    def test_cones(self):
        for x in flag_score.FLAGS[1:]:
            self.assertGreater(flag_capture.envelope(x, 22.333)["wide"], 0.021)
            with self.assertRaises(ValueError):
                flag_capture.envelope(x, 34)
        with self.assertRaises(ValueError):
            flag_capture.envelope(0, 22)

    def test_clearance(self):
        aabb = np.zeros((3, 6))
        aabb[:, 5] = [0.045, 0.0005, 0.10975]
        positions = np.zeros((3, 3))
        positions[:, 2] = [1, 1.300, 1.41025]
        rotations = np.tile(np.eye(3), (3, 1, 1))
        np.testing.assert_allclose(
            flag_capture.clearance(aabb, positions, rotations, True), [0.355, 0.475, 0.2545, 0.2555]
        )
        positions[0, 2] = 1.27
        with self.assertRaises(ValueError):
            flag_capture.clearance(aabb, positions, rotations, True)

    def test_both_axes(self):
        for j, x in enumerate(flag_score.FLAGS[1:]):
            for h, fovy, cx in ((800, 45, 0), (800, 11.5, 0.1), (1000, 11.5, 0.1)):
                f = h / 2 / np.tan(np.radians(fovy / 2))
                z = np.full((h, h * 8 // 5), 1.34, np.float32)
                u = cx + (np.arange(z.shape[1]) - (z.shape[1] - 1) / 2) * 0.0995 / f
                for k, offset in enumerate((-0.0145, 0.0145)):
                    q = np.array(
                        [[-0.014, 0.014, 0.06], [0.014, 0.014, 0.06], [0.014, -0.014, 0.06], [-0.014, -0.014, 0.06]]
                    ) + [offset, 0, 0]
                    empty = flag_score.shadow(z, f, (cx, 0), q, x)
                    self.assertFalse(empty["hit"])
                    measured = z.copy()
                    measured[:, abs(u - x) <= 0.00095] = 0.0995
                    got = flag_score.shadow(measured, f, (cx, 0), q, x)
                    self.assertGreater(got["active"], 0)
                    self.assertEqual(got["hit"], bool(cx and k == j))
                    self.assertEqual(got["clear"], not got["hit"])
                    measured.fill(np.nan)
                    invalid = flag_score.shadow(measured, f, (cx, 0), q, x)
                    self.assertFalse(invalid["clear"] or invalid["hit"])

    def test_hidden_second(self):
        a, b = flag_score.A, flag_score.B
        slots = [dict(hit=True, clear=False), dict(hit=False, clear=True)]
        read = dict(codes=[dict(text=b)], texts=[b], status="ok", errors=[])
        pred = dict(read=read, associated=[], full=False, reasons=["foreground_or_invalid"])

        def check(p):
            return flag_score.assess([a, b], p, [True], slots, 0)

        self.assertTrue(check(pred)["accepted"])
        self.assertTrue(check(pred | dict(associated=[b]))["misassigned"])
        for change in (
            dict(associated=[b]),
            dict(full=True),
            dict(read=read | dict(errors=["bad"])),
            dict(read=read | dict(codes=[])),
        ):
            self.assertFalse(check(pred | change)["accepted"])
        slots[1]["clear"] = False
        self.assertFalse(check(pred)["accepted"])

    def test_hidden_blank(self):
        slots = [dict(hit=True, clear=False), dict(hit=False, clear=True)]
        pred = dict(
            read=dict(codes=[], texts=[], status="none", errors=[]),
            associated=[],
            full=False,
            reasons=["foreground_or_invalid"],
        )
        for expected in ([], [flag_score.A]):
            self.assertTrue(flag_score.assess(expected, pred, [], slots, 0)["accepted"])
        self.assertFalse(flag_score.assess([flag_score.B], pred, [], slots, 0)["accepted"])
