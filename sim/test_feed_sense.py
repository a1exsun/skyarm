"""Synthetic public curtains, no simulator."""

import unittest

import numpy as np

from sim import feed_sense as sense


def sample(center, y=0.0):
    d = np.full((2, len(sense.X)), -1.0)
    mask = np.abs(sense.X - center) < 0.031
    d[0, mask] = sense.Y + y - 0.03
    d[1, mask] = sense.Y - y - 0.03
    return d


class Arrival(unittest.TestCase):
    def test_edge_and_latch(self):
        for y in (-0.319, 0, 0.319):
            gate = sense.StopGate()
            for center in np.arange(-0.1, 0.01, 0.003):
                state = gate.update(sample(center, y))
            self.assertEqual(state, "stopped")
            self.assertEqual(gate.update(sample(-0.1)), "stopped")

    def test_timeout(self):
        gate = sense.StopGate()
        for _ in range(600):
            self.assertEqual(gate.update(sample(-1)), "waiting")
        self.assertEqual(gate.update(sample(-1)), "timeout")

    def test_occlusion(self):
        half = sample(-0.10)
        half[0, :] = -1
        bad = sample(-0.1)
        bad[:, 90] = 0.1
        for data, result in (
            (half, "occluded"),
            (bad, "ambiguous"),
            (sample(0), "untracked"),
            (np.full((2, 161), np.nan), "invalid"),
            (np.ones((2, 2)), "invalid"),
        ):
            self.assertEqual(sense.StopGate().update(data), result)
        gate = sense.StopGate()
        gate.update(sample(-0.1))
        self.assertEqual(gate.update(sample(-0.04)), "jump")
        gate = sense.StopGate()
        gate.update(sample(-0.1))
        self.assertEqual(gate.update(sample(-1)), "lost")

    def test_neighbor(self):
        for gap, status in ((0.070, "ambiguous"), (0.10, "tracking")):
            d = np.maximum(sample(-0.1), sample(-0.1 - gap))
            self.assertEqual(sense.StopGate().update(d), status)


class Smooth(unittest.TestCase):
    def test_feedback(self):
        for target in (0.0, 0.30):
            for cruise in (0.18, 0.35):
                g = sense.RampGate(target, cruise)
                speeds = []
                x = -0.47
                for k in range(3600):
                    speeds.append(g.speed)
                    if k % g.every == 0:
                        d = np.full((2, len(sense.LONG_X)), -1.0)
                        d[:, np.abs(sense.LONG_X - x) < 0.031] = sense.Y - 0.03
                        g.update(d)
                    x += g.speed * g.dt
                    g.step += 1
                self.assertEqual(g.status, "stopped")
                self.assertAlmostEqual(x, target, delta=0.01)
                self.assertLess(np.max(np.abs(np.diff(speeds))) / g.dt, 1.32)
                self.assertLess(np.max(np.abs(np.diff(speeds, n=2))) / g.dt**2, 8.1)
                self.assertEqual(g.speed, 0)

    def test_loss(self):
        for target in (0.05, -0.3, float("nan")):
            with self.assertRaises(ValueError):
                sense.RampGate(target)
        g = sense.RampGate()
        for k in range(701):
            g.step = k * g.every
            g.update(np.full((2, len(sense.LONG_X)), -1.0))
        self.assertEqual(g.status, "timeout")
        self.assertEqual(g.brake, 3000)
        self.assertEqual(g.speed, 0.0)


def curtain(x, y=0.0):
    d = np.full((2, len(sense.LONG_X)), -1.0)
    d[:, np.abs(sense.LONG_X - x) < 0.031] = np.array([[sense.Y + y - 0.03], [sense.Y - y - 0.03]])
    return d


class Adaptive(unittest.TestCase):
    def test_deadline(self):
        for ratio, status in ((1, "stopped"), (0.33, "stopped"), (0.1, "timeout")):
            g = sense.AdaptiveGate(cruise=0.20)
            x = -0.49
            speeds = []
            for k in range(3600):
                speeds.append(g.speed)
                if k % g.every == 0:
                    g.update(curtain(x))
                x += g.dt * speeds[-1] * ratio
                g.step += 1
            self.assertEqual(g.status, status)
            self.assertEqual(g.boost is None, ratio == 1)
            self.assertLessEqual(max(speeds), 0.35)
            self.assertLess(np.max(np.abs(np.diff(speeds))) / g.dt, 1.32)
            self.assertLess(np.max(np.abs(np.diff(speeds, n=2))) / g.dt**2, 8.1)


class Reobserve(unittest.TestCase):
    def setUp(self):
        self.visible = curtain(0)
        self.empty = curtain(-1)
        self.initial = dict(status="stopped", speed=0.0, velocity=0.0, target=0.0, center=0.0)
        self.lost = self.initial | dict(status="lost")

    def start(self):
        return sense.ReturnWatch("run", 5, 1, 0.06, self.initial, self.visible)

    def cycle(self, count=16):
        w = self.start()
        for phase in w.phases[1:]:
            before = phase in ("ready", "hover", "reach", "close")
            d = self.empty if phase in ("raise", "hold") else self.visible
            gap = 0.1 if phase == "release" else 0.06
            w.observe("run", w.step + 5, phase, self.initial if before else self.lost, d, gap, -5, True)
        self.assertEqual(w.request(), "sampling")
        for _ in range(count):
            w.observe("run", w.step + 5, "rest", self.lost, self.visible, 0, 0, True)
        return w

    def test_return(self):
        w = self.cycle()
        self.assertEqual((w.lost_at, w.returned_at), (30, 40))
        self.assertEqual(w.review("run", 145, 2, 0.292, 0.29, [(0.002, 0)]), "review")
        self.assertEqual(self.lost["status"], "lost")
        self.assertEqual(w.request(), "manual")

    def test_stale_or_ambiguous(self):
        for change in (
            dict(session="other"),
            dict(step=140),
            dict(shot=1),
            dict(t=np.nan),
            dict(geometry_t=0.292),
            dict(centers=[]),
            dict(centers=[(0, 0), (0, 0)]),
            dict(centers=[(0, 0.02)]),
            dict(centers=[(np.inf, 0)]),
        ):
            args = dict(session="run", step=145, shot=2, t=0.292, geometry_t=0.29, centers=[(0, 0)])
            self.assertEqual(self.cycle().review(**(args | change)), "manual")
        self.assertEqual(self.cycle(15).review("run", 140, 2, 0.282, 0.28, [(0, 0)]), "manual")

    def test_fault_latch(self):
        for change in (
            dict(step=15),
            dict(session="other"),
            dict(receipt=self.lost, distances=self.empty),
            dict(receipt=self.initial | dict(status="timeout")),
            dict(receipt=self.initial | dict(speed=0.1)),
            dict(force=np.nan),
            dict(ok=False),
            dict(distances=np.maximum(self.visible, curtain(-0.2))),
        ):
            w = self.start()
            args = dict(
                session="run",
                step=10,
                phase="ready",
                receipt=self.initial,
                distances=self.visible,
                gap=0.05,
                force=0,
                ok=True,
            )
            self.assertEqual(w.observe(**(args | change)), "manual")
            self.assertEqual(w.observe(**args), "manual")
        for gap, force in ((0, -5), (0.06, 0)):
            w = self.start()
            for phase in w.phases[1:5]:
                w.observe("run", w.step + 5, phase, self.initial, self.visible, 0.06, -5, True)
            self.assertEqual(w.observe("run", w.step + 5, "raise", self.lost, self.empty, gap, force, True), "manual")
        w = self.cycle(10)
        self.assertEqual(w.observe("run", w.step + 5, "rest", self.lost, curtain(0.015), 0, 0, True), "manual")
