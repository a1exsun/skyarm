import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

import mixed_codec as codec


class Codec(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.path = Path(d.name) / "archive"
        c = np.zeros((4, 10))
        c[:, 0] = [0, 0, 1, 4]
        c[:, 1] = [3, -1, 2, 1]
        x = np.array([0, 1, 2**63, 0x7FF8000000000042, 0x7FF0000000000000], "<u8").view("<f8")
        self.a = dict(t=np.arange(5.0), contacts=c, body_names=np.array(["袋", "a"]), x=np.stack((x, x), axis=1))

    def test_roundtrip(self):
        for mode in codec.MODES:
            path = self.path.parent / mode
            restored = codec.unpack(path, codec.pack(self.a, path, mode, 2))
            self.assertEqual(list(self.a), list(restored))
            for k, x in self.a.items():
                self.assertEqual(
                    (x.shape, x.dtype, x.tobytes()), (restored[k].shape, restored[k].dtype, restored[k].tobytes())
                )

    def test_damage(self):
        root = codec.pack(self.a, self.path, chunk=2)
        a, b = self.path / "0.bin", self.path / "2.bin"
        index = self.path / "index.json"
        target = self.path.parent / "copy"
        index.rename(target)
        index.symlink_to(target)
        with self.assertRaises(ValueError):
            codec.unpack(self.path, root)
        index.unlink()
        target.rename(index)
        x, y = a.read_bytes(), b.read_bytes()
        for fake in (x[:-1], x + b"!", bytes([x[0] ^ 1]) + x[1:]):
            a.write_bytes(fake)
            with self.assertRaises(ValueError):
                codec.unpack(self.path, root)
        a.write_bytes(y)
        b.write_bytes(x)
        with self.assertRaises(ValueError):
            codec.unpack(self.path, root)
        b.write_bytes(y)
        a.unlink()
        with self.assertRaises(ValueError):
            codec.unpack(self.path, root)
        target.write_bytes(x)
        a.symlink_to(target)
        with self.assertRaises(ValueError):
            codec.unpack(self.path, root)

    def test_index(self):
        root = codec.pack(self.a, self.path, chunk=2)
        f = self.path / "index.json"
        original = json.loads(f.read_bytes())
        for key in ("reorder", "digest", "length", "trailing", "negative", "array"):
            d = json.loads(json.dumps(original))
            if key == "reorder":
                d["blocks"].reverse()
            elif key == "trailing":
                d["blocks"].pop()
            elif key == "negative":
                d["fields"]["x"][1][0] = -5
            elif key == "array":
                d["fields"]["x"][2] = "0" * 64
            elif key == "digest":
                d["blocks"][0][-1] = "0" * 64
            else:
                d["blocks"][0][2] = 2**48
            f.write_text(json.dumps(d))
            for anchor in (root, codec.digest(f.read_bytes())):
                with self.assertRaises(ValueError):
                    codec.unpack(self.path, anchor)
