"""Synthetic, no solver required."""

import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

import mixed_replay as replay


class Checks(unittest.TestCase):
    def test_missing(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(replay.verify(Path(tmp), "47_soft_1000us")["status"], "unverified")

    def test_step_and_gap(self):
        n = 1900
        z = {k: np.zeros(n) for k in ("force", "spin", "speed", "qpos", "qvel", "nodes", "xpos", "xquat")}
        f = np.arange(n)
        z.update(
            t=f * 0.001, stroke=np.clip(np.minimum(f - 400, 1400 - f) * 0.00024, 0, 0.07), contacts=np.empty((0, 10))
        )
        self.assertEqual(replay.schedule(z, 0.0, 1), n)
        for key in ("qpos", "nodes", "t", "speed"):
            with self.assertRaises(replay.Divergence):
                replay.schedule(z | {key: z[key][1:]}, 0.0, 1)
        z["t"][10] = z["t"][9]
        with self.assertRaises(replay.Divergence):
            replay.schedule(z, 0.0, 1)

    def test_weld_and_nested_cargo(self):
        xml = """<mujoco><option timestep=".001" cone="elliptic"/><worldbody>
        <body name="ram"><joint name="stroke"/></body><body name="shell"><freejoint/></body>
        <body name="cargo"><freejoint/></body></worldbody><deformable><flex body="shell"/></deformable>
        <actuator><position joint="stroke"/></actuator></mujoco>"""
        replay.topology(xml, False, True, 0.001)
        attachment = "<equality><weld/></equality>"  # policy: allow B2 audit -- negative sample
        for fake in (
            xml.replace("</mujoco>", attachment + "</mujoco>"),
            xml.replace('<body name="cargo"><freejoint/>', '<body name="cargo">'),
        ):
            with self.assertRaises(replay.Divergence):
                replay.topology(fake, False, True, 0.001)

    def test_correction(self):
        for key in ("qpos", "qvel", "xpos", "xquat", "nodes"):
            with self.assertRaisesRegex(replay.Divergence, "step 5 " + key):
                replay.equal(5, key, [0.0, 1.0], [0.0, np.nextafter(1.0, 2.0)])

    def test_contact(self):
        c = SimpleNamespace(
            geom=[[1, -1]], elem=[[-1, 2]], dist=[-0.001], pos=[[0.0, 0.0, 1.0]], efc_address=np.array([0])
        )
        d = SimpleNamespace(ncon=1, contact=c, efc_force=np.array([3.0]))
        a = np.array([[4, 1, -1, -1, 2, -0.001, 3, 0, 0, 1.0]])
        self.assertEqual(replay.compare_contacts(4, d, a, 0), 1)
        for j in range(10):
            fake = a.copy()
            fake[0, j] += 1
            with self.assertRaises(replay.Divergence):
                replay.compare_contacts(4, d, fake, 0)
