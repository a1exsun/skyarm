"""No physics, imaging, trials or private material."""

import unittest

import numpy as np

import three_replay as audit


class Audit(unittest.TestCase):
    def test_permit_and_tail(self):
        base = 1221
        phases = {"feed": [0, 1201], "wait": [1201, base]}
        n = base
        for label, count in audit.STAGES.items():
            phases[label.rstrip("_")] = [n, n + count]
            n += count
        blocks = [[k, min(k + 500, n), f"trace_{k:06d}.npz"] for k in range(0, n, 500)]
        shots = [dict(step=j, captured_ns=j * 2000000) for j in (1200, 1220, 4220)]
        report = dict(steps=n, blocks=blocks, phases=phases, exposures=shots, command=dict(id="test"))
        events = [
            dict(kind=kind, id="test", step=k, ns=k * 2000000, frame=frame)
            for k, kind, frame in ((base, "index_permit", 3), (base + 3000, "motion_permit", 5))
        ]
        self.assertEqual(audit.schedule(report, events), phases)
        for change, why in (
            (dict(blocks=blocks[:-1]), "missing tail"),
            (dict(blocks=blocks[::-1]), "block sequence"),
            (dict(exposures=shots[:2]), "shots"),
        ):
            with self.assertRaisesRegex(ValueError, why):
                audit.schedule(report | change, events)
        events[-1]["step"] += 1
        with self.assertRaisesRegex(ValueError, "first permit"):
            audit.schedule(report, events)

    def test_lag(self):
        ns = np.arange(127) * 2000000 + 1
        peak = dict(step=0, ns=1, lag_ns=0)
        run = dict(epoch_ns=1, peak=peak, stages=[peak], end_ns=700000000)
        events = [
            dict(kind="state", ns=1),
            dict(kind="index_permit", ns=2000002, step=1),
            dict(kind="terminal", ns=600000000),
        ]
        self.assertEqual(audit.clock(ns, run, events, []), 0)
        with self.assertRaisesRegex(ValueError, "sustained lag"):
            audit.clock(ns + 250000001, run, events, [])
        events[1]["ns"] = 2000000
        with self.assertRaisesRegex(ValueError, "permit clock"):
            audit.clock(ns, run, events, [])

    def test_control(self):
        p = dict(check=[30], approach=[3030], feed=[0, 20], convey=[12080], stop=[13330])
        z = dict(ctrl=np.zeros((1, 17)), goal=np.zeros((1, 16)), carry=[0.0], speed=np.zeros((1, 5)), feed=[0.0])
        home = np.zeros(16)
        audit.controls(z, 0, 29, p, 0, home, 0)
        for name in ("ctrl", "speed", "goal"):
            z[name][0, 0] = 1e-6
            with self.assertRaises(ValueError):
                audit.controls(z, 0, 29, p, 0, home, 0)
            z[name][0, 0] = 0.0

    def test_actual_load(self):
        load = np.zeros((4260, 6))
        touch = np.zeros(len(load), bool)
        with self.assertRaisesRegex(ValueError, "missing"):
            audit.support(load, touch, 10)
        load[5:, 4] = 1.7
        load[7, 4] = 0
        lane, out = audit.support(load, touch, 10)
        self.assertEqual((lane, out["gaps"], out["post_faults"]), (4, [7], 0))
        touch[30] = True
        self.assertEqual(audit.support(load, touch, 10)[1]["post_faults"], 1)
        load[8, 0] = 1e-15
        with self.assertRaisesRegex(ValueError, "multiple"):
            audit.support(load, touch, 10)

    def test_ownership(self):
        quad = np.array([[0.0, 0.0, 0.0], [0.028, 0.0, 0.0], [0.028, 0.028, 0.0], [0.0, 0.028, 0.0]])
        xyz = quad * 0.8 + [0.002, 0.002, 0.0]
        self.assertTrue(audit.owns(quad, xyz))
        self.assertFalse(audit.owns(quad, xyz + [0.029, 0.0, 0.0]))
        self.assertFalse(audit.owns(quad, xyz + [0.0, 0.0, 0.001001]))

    def test_stop(self):
        a = np.full((5, 2, 299), -1.0)
        a[:2, :, 274:287] = 0.329
        receipt = dict(
            status="stopped", speed=0.0, velocity=0.0, center=0.0, target=0.0, bounds=[-0.0325, 0.0325, -0.03, 0.03]
        )
        audit.stopped(a, a, receipt, receipt)
        changed = a.copy()
        changed[1, 0, 280] += 1.1e-9
        with self.assertRaisesRegex(ValueError, "drift"):
            audit.stopped(changed, a, receipt, receipt)

    def test_terminal_rail(self):
        n = 4500
        p = dict(
            feed=[0, 1],
            index=[3],
            approach=[130],
            raise_=[160],
            lower=[190, 205],
            settle=[250],
            convey=[3000],
            stop=[4250],
        )
        p["raise"] = p.pop("raise_")
        a = {
            k: np.zeros((n, w)) for k, w in dict(support=6, local=3, force=3, moment=3, speed=5, enc=30, push=2).items()
        }
        a.update(
            q=np.zeros((n + 1, 26)),
            v=np.zeros((n + 1, 25)),
            r=np.tile(np.eye(3), (n + 1, 1, 1)),
            bad=[],
            touch=np.zeros(n, bool),
            busy=np.zeros((n, 5), bool),
            lift=np.ones(n),
            depth=np.zeros(n),
            warnings=np.zeros(n),
            iterations=np.ones(n),
        )
        a["support"][200:, 2] = 1.0
        a["touch"][160:200] = True
        a["push"][160:200] = 1.0
        a["busy"][220:, 2] = True
        a["speed"][3000:4250, 2] = 0.12
        a["q"][:, 1] = 0.2
        a["q"][-1, 1] = 0.5
        a["q"][-1, 16] = 1e-9
        a["support"][300, 2] = 0.0
        result = audit.metrics(a, p, np.ones(3))
        self.assertLess(result["rail_mm"][0], 0)
        self.assertEqual(result["rail_faults"], [[n, 1]])
        self.assertEqual(result["gaps"], [300])
        self.assertEqual(result["settle"], 249)
        self.assertAlmostEqual(result["moved_mm"], 300)
        a["q"][-1, 1] = 0.2
        self.assertEqual(audit.metrics(a, p, np.ones(3))["moved_mm"], 0)

    def test_supervised(self):
        audit.supervised(dict(mode="interact", fixture=0), 0)
        for run in (dict(fixture=0), dict(mode="observe", fixture=0), dict(mode=None, fixture=0)):
            with self.assertRaisesRegex(ValueError, "interaction mode"):
                audit.supervised(run, 0)
        for run in (dict(mode="interact"), dict(mode="interact", fixture=1), dict(mode="interact", fixture=False)):
            with self.assertRaisesRegex(ValueError, "runner fixture"):
                audit.supervised(run, 0)
