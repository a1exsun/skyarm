"""Synthetic byte-level tests, without loading MuJoCo or real evidence."""

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

import contact_delta as cd


def predict(xml, speed, stroke):
    for start in range(0, len(speed), cd.CHUNK):
        yield np.array([[start, 1, -1, 2, 4, -0.001, 0.1, 0.0, 0.0, 0.0]])


class Delta(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name).resolve() / "trial"
        n = cd.CHUNK + 1
        z = np.zeros(n)
        c = np.vstack(list(predict(b"", z, z)))
        c[0, 6] = np.nextafter(c[0, 6], 1.0)
        c[1, 8] = -0.0
        self.a = dict(t=np.arange(n) * 0.001, contacts=c, speed=z, stroke=z, nodes=np.zeros((n, 2, 3)))
        w = cd.proof(self.a, b"model")
        self.root = cd.sha(cd.canonical(w))
        self.index = cd.encode(self.path, b"model", self.a, w, predict)

    def test_residual(self):
        with patch.object(cd, "source_data", side_effect=AssertionError):
            a = cd.decode(self.path, self.index, self.root, predict)
        self.assertEqual(list(a), list(self.a))
        for k, x in a.items():
            self.assertEqual(x.tobytes(), self.a[k].tobytes())
        with np.load(self.path / "observed.npz", allow_pickle=False) as obs:
            self.assertNotIn("contacts", obs.files)
            self.assertEqual(obs["nodes"].tobytes(), self.a["nodes"].tobytes())
        c = a["contacts"]
        mode, data = cd.residual(c, c[:1])
        self.assertEqual(mode, "full")
        self.assertEqual(cd.restore(mode, data, c[:1], 2, cd.sha(c)).tobytes(), c.tobytes())
        mode, data = cd.residual(c, c)
        with self.assertRaisesRegex(ValueError, "raw contact"):
            cd.restore(mode, data, c + 1, 2, cd.sha(c))
        with self.assertRaisesRegex(ValueError, "prediction count"):
            cd.restore(mode, data, c[:1], 2, cd.sha(c))

    def test_damage(self):
        with self.assertRaisesRegex(ValueError, "missing row"):
            cd.proof(self.a | {"nodes": self.a["nodes"][:-1]}, b"model")
        with self.assertRaisesRegex(ValueError, "independent proof"):
            cd.decode(self.path, self.index, "0" * 64, predict)
        f = self.path / "0.bin"
        data = f.read_bytes()
        f.write_bytes(data + b"!")
        with self.assertRaisesRegex(ValueError, "block hash"):
            cd.decode(self.path, self.index, self.root, predict)
        f.unlink()
        with self.assertRaisesRegex(ValueError, "inventory"):
            cd.decode(self.path, self.index, self.root, predict)

    def test_version(self):
        f = self.path / "index.json"
        obj = json.loads(f.read_bytes())
        obj["engine"][0] = "other"
        f.write_bytes(cd.canonical(obj))
        with self.assertRaisesRegex(ValueError, "wrong engine"):
            cd.decode(self.path, cd.file_hash(f), self.root, predict)
