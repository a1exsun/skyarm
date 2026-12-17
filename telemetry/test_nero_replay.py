"""Synthetic evidence checks, without a model or solver."""

import hashlib
import json
import unittest

import numpy as np

import nero_replay as replay


class Audit(unittest.TestCase):
    def test_rehashed(self):
        def report(raw):
            return json.dumps({"sha256": {"trace.npz": hashlib.sha256(raw).hexdigest()}}).encode()

        for original, delta in ((0.03, 1e-6), (0.52, 0.01)):
            a = np.array([original])
            raw = a.tobytes()
            pin = hashlib.sha256(report(raw)).hexdigest()
            replay.authentic(report(raw), pin, "report.json")
            changed = report((a + delta).tobytes())
            with self.assertRaisesRegex(ValueError, "report.json"):
                replay.authentic(changed, pin, "report.json")

    def test_pose(self):
        original = np.zeros((7, 3))
        obs = original.copy()
        replay.same("xpos", obs, original, 23)
        obs[0, 0] += 1e-6
        with self.assertRaisesRegex(ValueError, "23: xpos"):
            replay.same("xpos", obs, original, 23)

    def test_contacts(self):
        for field, data in (
            ("contact_friction", np.full((2, 5), 0.52)),
            ("contact_geom", np.array([[1, 2], [3, 4]], dtype=np.int32)),
        ):
            changed = data.copy()
            changed[0, 0] += 1
            for wrong in (changed, data[:1], data[:, ::-1] if data.dtype == np.int32 else data.astype(np.float32)):
                with self.assertRaisesRegex(ValueError, field):
                    replay.same(field, wrong, data, 3)

    def test_clock(self):
        t = np.array([0.0, 0.002, 0.004])
        replay.clock(t, 3)
        for wrong in (t[:-1], t[::-1], np.array([0.0, 0.002, 0.002]), t + 1e-12):
            with self.assertRaisesRegex(ValueError, "clock"):
                replay.clock(wrong, 3)
