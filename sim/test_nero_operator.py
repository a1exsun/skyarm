"""Synthetic readings and memory-only commands. No station construction or physics."""

import unittest

import numpy as np

from sim import nero_operator as op


def pair(g, shot):
    def camera(name, n):
        return dict(
            camera=name, shot=n, focal=12.0, rgb=np.zeros((2, 2, 3), np.uint8), depth=np.ones((2, 2), np.float32)
        )

    return dict(
        step=g,
        wide=camera("feed_top", shot),
        narrow=camera("scan_0_0", shot + 1),
        result=dict(pose=dict(x=0.0, yaw=1.0)),
        receipt=dict(
            status="stopped", speed=0.0, target=0.0, center=0.0, velocity=0.0, bounds=[-0.03, 0.03, -0.03, 0.03]
        ),
    )


class Desk:
    """Only arguments used by the interlock, deliberately no model or data."""

    rest = np.zeros(16)
    step = 123
    base = None
    plan = None
    stable = 0
    cmd = dict(lane="D")
    occupancy = None

    def __init__(self):
        self.ranges = np.full((5, 48), 0.555)


class OperatorTests(unittest.TestCase):
    def test_cumulative(self):
        origin = np.full((5, 2, 299), 0.3)
        small = origin + 0.6e-9
        drift = small + 0.6e-9
        self.assertTrue(op.unchanged(origin, small))
        self.assertTrue(op.unchanged(small, drift))
        self.assertFalse(op.unchanged(origin, drift))
        self.assertFalse(op.unchanged(origin, origin[:, :, :298]))
        self.assertFalse(op.unchanged(origin, None))
        self.assertFalse(op.unchanged(-np.ones_like(origin), -np.ones_like(origin)))
        for v in (-1.0, np.nan, np.inf, -0.2, 0.719, 0.3 + 1.01e-9):
            reading = origin.copy()
            reading[0, 1, 0] = v
            self.assertFalse(op.unchanged(origin, reading))

    def test_renew(self):
        reference = pair(100, 1)
        self.assertTrue(op.same_pair(reference, pair(110, 3)))
        self.assertFalse(op.same_pair(reference, pair(100, 3)))
        self.assertFalse(op.same_pair(reference, pair(110, 5)))
        for change in ("wide", "narrow"):
            for key in ("rgb", "depth"):
                other = pair(110, 3)
                other[change][key][0, 0] += 1
                self.assertFalse(op.same_pair(reference, other))
        other = pair(110, 3)
        other["receipt"]["bounds"][0] += 0.7e-9
        self.assertTrue(op.same_pair(reference, other))
        other["receipt"]["bounds"][0] += 0.7e-9
        self.assertFalse(op.same_pair(reference, other))
        other = pair(110, 3)
        other["result"]["pose"]["yaw"] += 0.01
        self.assertFalse(op.same_pair(reference, other))
        other = pair(110, 3)
        other["receipt"]["speed"] = 1e-12
        self.assertFalse(op.same_pair(reference, other))

    def test_intent_inert(self):
        desk = Desk()
        enc = np.zeros(30)
        command, _, _, speed = op.Operator._targets(desk, enc)
        self.assertFalse(command.any() or speed.any())
        desk.base = desk.step
        desk.step += 500
        desk.ranges[0, 2] = 0.2
        with self.assertRaises(ValueError):
            op.Operator._targets(desk, enc)
        desk.ranges.fill(0.555)
        command, _, _, speed = op.Operator._targets(desk, enc)
        self.assertLess(command[-1], 0)
        self.assertFalse(command[:-1].any() or speed.any())
        desk.step = desk.base + 3000
        with self.assertRaises(ValueError):
            op.Operator._targets(desk, enc)

    def test_delivery(self):
        desk = Desk()
        desk.base = 9
        desk.step = 3009
        desk.plan = np.zeros((1, 34))
        desk.plan[0, 33] = 0.15
        enc = np.zeros(30)
        enc[0] = op.idx.target("D")
        desk.ranges[1, 4] = 0.2
        with self.assertRaises(ValueError):
            op.Operator._targets(desk, enc)
        desk.ranges[1, 4] = 0.555
        desk.ranges[3, 4] = 0.2
        _, _, _, speed = op.Operator._targets(desk, enc)
        np.testing.assert_array_equal(speed, [0, 0, 0, 0.15, 0])
        public = op.snapshot(3009, 3000, enc, desk.ranges)
        self.assertEqual(public["occupied"], ["D"])
        self.assertIsNone(public["actual_lane"])
        self.assertFalse(public["verified"])
        enc[0] += 0.002
        with self.assertRaises(ValueError):
            op.Operator._targets(desk, enc)

    def test_latch(self):
        now = [5]
        s = op.j02_gateway.Station("demo", op.j02_gateway.digest(b"demo"), clock=lambda: now[0])
        s.state()
        now[0] += 2_000_000_000
        self.assertFalse(s.tick(0, continuous=True))
        self.assertEqual(s.terminal["reason"], "signal_lost")
        self.assertFalse(s.tick(0, continuous=True))
        trace = op.Trace()
        trace.flush(0)
        self.assertFalse(trace.blocks)
