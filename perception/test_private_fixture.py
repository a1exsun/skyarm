"""Public synthetic examples only. No RNG, clock, integration, renderer, ledger or gateway."""

import unittest

import numpy as np

from perception import private_fixture as f

PUBLIC = "SA18572643 SA28371564 SA40158273 SA61739402 SA92174836 SA52380149 SA84029657 SA13649208 SA00000000".split()
BASE = dict(x=-550, y=0, yaw=0, up="+z", turn=0, first=0, shift=0)


def example(i, texts, **change):
    manifest, raw = f.prepare(BASE | change, f"{i:032x}", bytes([i]) * 32, texts)
    return f.digest(manifest), manifest, raw


class FixtureTest(unittest.TestCase):
    def test_paper(self):
        for t in [*PUBLIC, None]:
            self.assertEqual(f.inspect_paper(f.paper(t)), t)
        pixels = np.frombuffer(f.paper(PUBLIC[0]), np.uint8).reshape(512, 512, 3)
        for bad in (pixels[:, ::-1], pixels[::-1, ::-1], pixels.T, pixels[:500], pixels.transpose(1, 0, 2)):
            with self.assertRaises(ValueError):
                f.inspect_paper(bad.tobytes())
        for t in ("SA１２３４５６７８", "A", "SA1234567\n", False):
            with self.assertRaises(ValueError):
                f.paper(t)

    def test_geometry(self):
        for face in ("+x", "-x", "+y", "-y", "+z", "-z"):
            for turn in range(4):
                g = f.geometry(BASE | dict(up=face, turn=turn, shift=-15, yaw=37))
                rot = np.empty(9)
                f.m.mju_quat2Mat(rot, np.asarray(g["quaternion"]))
                a, b = np.array(g["vertices"]) @ rot.reshape(3, 3).T
                np.testing.assert_allclose(a[:, 2], 0.0301)
                self.assertGreater(np.cross(a[3] - a[0], a[1] - a[0])[2], 0)
                self.assertAlmostEqual(np.linalg.norm(a[1] - b[0]), 0.001)
        for bad in (dict(up="z"), dict(x=0), dict(y=330), dict(shift=16), dict(turn=True), dict(lane="A")):
            with self.assertRaises(ValueError):
                f.geometry(BASE | bad)

    def test_repeat(self):
        a = example(1, PUBLIC[:1])
        b = example(2, PUBLIC[:1], x=-600)
        self.assertEqual(f.verify_repeat([a, b]), PUBLIC[:1])
        for bad in (a, example(2, PUBLIC[:1]), example(3, PUBLIC[1:2], x=-600)):
            with self.assertRaises(ValueError):
                f.verify_repeat([a, bad])
        key, manifest, raw = a
        with self.assertRaises(ValueError):
            f.verify(key, manifest, raw[::-1])
        for change in (dict(mass_g=100), dict(exit="B"), dict(geometry={})):
            fake = manifest | change
            with self.assertRaises(ValueError):
                f.verify(f.digest(fake), fake, raw)

    def test_balance(self):
        a = example(1, PUBLIC[:1])
        b = example(2, [])
        c = example(3, [], yaw=90)

        def check(other):
            f.verify_domain(
                [
                    dict(kind="normal", fixtures=[a[0]], texts=PUBLIC[:1]),
                    dict(kind="blank", fixtures=[other[0]], texts=[]),
                ],
                {a[0]: a[1:], other[0]: other[1:]},
            )

        check(b)
        with self.assertRaises(ValueError):
            check(c)

    def test_static(self):
        a = example(1, PUBLIC[:2], up="-y", yaw=17, turn=1, shift=9)
        b = example(2, [], up="-y", yaw=17, turn=1, shift=9)
        xml, model = f.build(*a)
        other, blank = f.build(*b)
        self.assertEqual(xml, other)
        self.assertEqual(model.ncam, 7)
        self.assertNotIn(PUBLIC[0], xml)
        self.assertNotIn(a[0], xml)
        self.assertNotEqual(model.tex_data.tobytes(), blank.tex_data.tobytes())
        for name, values in f.nero_trial.compiled(model).items():
            np.testing.assert_array_equal(
                values, getattr(blank, name) if not name.startswith("name_") else f.nero_trial.compiled(blank)[name]
            )
