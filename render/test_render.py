"""Offline tests for render/bundle.py on a small synthetic package (no MuJoCo, no sim/, no rendering).

BLENDER --background --factory-startup --python-exit-code 1 --python render/test_render.py
BLENDER_PYTHON render/test_render.py        (Blender's bundled interpreter, or any Python with numpy)
"""

import hashlib
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bundle as rb  # noqa: E402

DT, N, SEG, W, V = 0.002, 30, 10, 2.0, 0.5  # body 1 spins about z at W rad/s and moves along x at V m/s
K = [[100.0, 0, 64], [0, 100.0, 48], [0, 0, 1]]


def rows_for(steps):
    t = steps * DT
    n = len(steps)
    body_pos = np.zeros((n, 2, 3), np.float32)
    body_pos[:, 1, 0] = V * t
    body_quat = np.zeros((n, 2, 4), np.float32)
    body_quat[:, 0, 0] = 1
    body_quat[:, 1, 0], body_quat[:, 1, 3] = np.cos(W * t / 2), np.sin(W * t / 2)
    sv = np.zeros((n, 1, 6))
    sv[:, 0, 0] = 0.3
    sv[0] = np.nan if steps[0] == 0 else sv[0]
    travel = np.where(steps == 0, 0.0, steps * DT * 0.3)[:, None]
    cn = np.where(steps % 7 == 3, 2, 0).astype(np.int32)
    c = int(cn.sum())
    dist = np.tile(np.array([-0.005, 0.0], np.float32), c // 2)
    return {
        "step": steps.astype(np.int64),
        "t_sim": t,
        "body_pos": body_pos,
        "body_quat": body_quat,
        "cam_pos": np.tile(np.array([[0, 0, 2.0]], np.float32), (n, 1, 1)),
        "cam_quat": np.tile(np.array([[1, 0, 0, 0]], np.float32), (n, 1, 1)),
        "belt_travel": travel,
        "surfacevel_pre": sv,
        "contact_n_pre": cn,
        "contact_geom": np.tile(np.array([[0, 1]], np.int32), (c, 1)),
        "contact_dist": dist,
    }


def sha(b):
    return hashlib.sha256(b).hexdigest()


def write_index_and_manifest(pkg, man):
    prev, lines = "0" * 64, []
    for i, f in enumerate(sorted((pkg / "steps").iterdir())):
        with np.load(f) as z:
            s = z["step"]
        line = json.dumps({"file": f"steps/{f.name}", "first": int(s[0]), "last": int(s[-1]), "prev": prev,
                           "rows": len(s), "seg": i, "sha256": rb.sha256(f)}, sort_keys=True)  # fmt: skip
        lines.append(line)
        prev = sha(line.encode() + b"\n")
    (pkg / "index.jsonl").write_text("".join(x + "\n" for x in lines))
    man["index_head"], man["steps"]["segments"] = prev, len(lines)
    for f in ("static.npz", "state.npz", "events.jsonl", "index.jsonl"):
        man["files"][f] = rb.sha256(pkg / f)
    man["model"]["static_sha256"] = man["files"]["static.npz"]
    (pkg / "manifest.json").write_text(json.dumps(man))


def make_pkg(root):
    pkg = Path(root) / "pkg"
    (pkg / "steps").mkdir(parents=True)
    (pkg / "assets").mkdir()
    (pkg / "model.mjb").write_bytes(b"model")
    (pkg / "assets" / "label.png").write_bytes(b"png")
    np.savez_compressed(pkg / "state.npz", step=np.array([0]), state=np.zeros((1, 3)))
    np.savez_compressed(
        pkg / "static.npz",
        body_name=np.array(["world", "box"]),
        geom_name=np.array(["floor", "box"]),
        geom_bodyid=np.array([0, 1], np.int32),
        geom_type=np.array([0, 6], np.int32),
        geom_pos=np.array([[0, 0, 0], [0.1, 0, 0]]),
        geom_quat=np.array([[1, 0, 0, 0], [math.cos(0.25), math.sin(0.25), 0, 0]]),
    )
    prev, lines = "0" * 64, []
    for i, kind in enumerate(("mode", "decode")):
        line = json.dumps({"kind": kind, "prev": prev, "seq": i, "step": 5 * i}, sort_keys=True)
        lines.append(line)
        prev = sha(line.encode() + b"\n")
    (pkg / "events.jsonl").write_text("".join(x + "\n" for x in lines))
    for i, a in enumerate(range(0, N, SEG)):
        np.savez_compressed(pkg / "steps" / f"{i:05d}.npz", **rows_for(np.arange(a, a + SEG)))
    man = {"format": rb.FORMAT, "complete": True, "git": {"commit": "x", "dirty": False}, "start_utc": "t",
           "dt": DT, "belts": ["belt"], "cameras": {"cam": {"resolution": [128, 96], "K": K}},
           "steps": {"first": 0, "last": N - 1, "segments": 0}, "events": {"count": 2, "head": prev},
           "model": {"mjb_sha256": rb.sha256(pkg / "model.mjb"), "textures": {"t": "label.png"},
                     "assets": [{"name": "label.png", "sha256": rb.sha256(pkg / "assets" / "label.png")}]},
           "files": {}}  # fmt: skip
    write_index_and_manifest(pkg, man)
    return pkg


def forge(pkg, key, fn):
    """Rewrite one row field and recompute every hash: only the semantic checks can catch this."""
    f = pkg / "steps" / "00001.npz"
    with np.load(f) as z:
        d = {k: z[k] for k in z.files}
    d[key] = fn(d[key])
    np.savez_compressed(f, **d)
    write_index_and_manifest(pkg, json.loads((pkg / "manifest.json").read_text()))


class BundleTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.pkg = make_pkg(self.tmp.name)
        self.out = Path(self.tmp.name) / "bundle"

    def tearDown(self):
        self.tmp.cleanup()

    def built(self):
        rb.build(self.pkg, self.out)
        return rb.Bundle(self.out)

    def test_clean_package_builds_and_checks(self):
        self.assertEqual(rb.verify(self.pkg)[0], [])
        B = self.built()
        self.assertEqual(rb.check(self.out), [])
        self.assertEqual(B.info["source"]["manifest_sha256"], rb.sha256(self.pkg / "manifest.json"))
        self.assertTrue((self.out / "textures" / "label.png").is_file())

    def test_byte_flip_in_segment(self):
        f = self.pkg / "steps" / "00002.npz"
        b = bytearray(f.read_bytes())
        b[100] ^= 1
        f.write_bytes(bytes(b))
        self.assertTrue(any("index" in p for p in rb.verify(self.pkg)[0]))

    def test_missing_and_unlisted_assets(self):
        (self.pkg / "assets" / "label.png").rename(self.pkg / "assets" / "other.png")
        p = rb.verify(self.pkg)[0]
        self.assertTrue(any("label.png" in x for x in p) and any("unlisted" in x for x in p))

    def test_event_chain(self):
        f = self.pkg / "events.jsonl"
        f.write_text(f.read_text().replace('"step": 5', '"step": 6'))
        self.assertTrue(any("events" in p or "events.jsonl" in p for p in rb.verify(self.pkg)[0]))

    def test_forged_rows_are_caught_after_rehash(self):
        cases = {
            "step": lambda s: s + (np.arange(len(s)) >= 5),
            "belt_travel": lambda b: b + 1e-6,
            "body_quat": lambda q: q * 1.01,
        }
        for key, fn in cases.items():
            with self.subTest(key=key):
                self.tearDown()
                self.setUp()
                forge(self.pkg, key, fn)
                p = rb.verify(self.pkg)[0]
                self.assertTrue(p, key)
                self.assertFalse(any("sha256" in x or "chain" in x for x in p), p)  # hashes were recomputed
                with self.assertRaises(SystemExit):
                    rb.build(self.pkg, self.out)

    def test_bundle_tamper_and_unlisted(self):
        self.built()
        f = self.out / "poses.npz"
        good = f.read_bytes()
        b = bytearray(good)
        b[len(b) // 2] ^= 1
        f.write_bytes(bytes(b))
        with self.assertRaises(ValueError):
            rb.Bundle(self.out)
        f.write_bytes(good)
        self.assertEqual(rb.check(self.out), [])
        (self.out / "extra.txt").write_text("x")
        self.assertTrue(any("not listed" in p for p in rb.check(self.out)))

    def test_missing_from_inventory(self):
        self.built()
        f = self.out / "bundle.json"
        info = json.loads(f.read_bytes())
        del info["files"]["poses.npz"]
        f.write_text(json.dumps(info))
        (self.out / "poses.npz").unlink()
        self.assertTrue(rb.check(self.out))

    def test_posts_clear_rail_gap_and_end_at_underside(self):
        for x, y, z, cy, count in [
            (0.24, 0.21, 0.29, 0, 4),
            (0.24, 0.135, 0.74, 0, 4),
            (0.048, 0.011, 0.74, 0.066, 1),
            (0.048, 0.011, 0.74, -0.066, 1),
        ]:
            posts = rb.fixture_posts((x, y, 0.01), z)
            self.assertEqual(len(posts), count)
            for (a, b, h), (u, v, w) in posts:
                self.assertLessEqual(abs(u) + a, x)
                self.assertLessEqual(abs(v) + b, y)
                self.assertAlmostEqual(z + w - h, 0)
                self.assertAlmostEqual(w + h, -0.01)
                if cy:
                    self.assertGreaterEqual(abs(cy + v) - b, 0.055)

    def test_event_order_and_identity(self):
        events = [
            {"kind": "decode", "step": 7282, "data": {"status": "ok", "texts": ["SA51902866"], "item_id": "p"}},
            {"kind": "command", "step": 30145, "data": {"skill": "place", "outlet": "A", "item_id": "p"}},
            {"kind": "command", "step": 30145, "data": {"skill": "place", "outlet": "B", "item_id": "q"}},
        ]
        self.assertEqual(rb.route_caption(events, 7281, single=True), "")
        self.assertEqual(rb.route_caption(events, 7282, single=True), "  /  SA51902866")
        self.assertEqual(rb.route_caption(events, 30145), "")
        self.assertEqual(rb.route_caption(events, 30145, item_id="p"), "  /  SA51902866  ·  指令出口 A")
        self.assertNotIn("出口", rb.route_caption(events, 30145, single=True))
        del events[1]["data"]["item_id"]
        self.assertNotIn("出口", rb.route_caption(events, 30145, item_id="p"))

    def test_invalid_timing(self):
        for end, speed in [(1, 0), (-1, 1), (1, float("nan"))]:
            with self.assertRaises(ValueError):
                rb.frame_times(0, end, speed, 30)

    def test_refuses_non_empty_output(self):
        self.out.mkdir()
        (self.out / "x").write_text("x")
        with self.assertRaises(SystemExit):
            rb.build(self.pkg, self.out)

    def test_interpolation_between_steps(self):
        B = self.built()
        t = 12.37 * DT  # non-integer step: 37 % of the way from step 12 to 13
        s = B.sample(t)
        self.assertAlmostEqual(s["body_pos"][1, 0], V * t, places=6)
        want = [math.cos(W * t / 2), 0, 0, math.sin(W * t / 2)]
        np.testing.assert_allclose(s["body_quat"][1], want, atol=1e-6)
        self.assertAlmostEqual(s["belt_travel"][0], 0.3 * t, places=9)
        nearest = B.rows["body_pos"][12, 1, 0]
        self.assertGreater(abs(nearest - V * t), 1e-4)  # without interpolation the frame would lag
        for bad in (-DT, (N - 1) * DT + DT / 2):
            with self.assertRaises(KeyError):
                B.sample(bad)
        np.testing.assert_allclose(B.sample((N - 1) * DT)["body_pos"][1, 0], V * (N - 1) * DT, atol=1e-6)

    def test_geom_world_and_quaternion_order(self):
        B = self.built()
        t = 20 * DT
        s = B.sample(t)
        pos, quat = B.geom_world(s, [1])
        a = W * t
        np.testing.assert_allclose(pos[0], [V * t + 0.1 * math.cos(a), 0.1 * math.sin(a), 0], atol=1e-6)
        local = np.array([0.0, 1.0, 0.0])  # geom tilted 0.5 rad about x, then the body's yaw
        want = [-math.sin(a) * math.cos(0.5), math.cos(a) * math.cos(0.5), math.sin(0.5)]
        np.testing.assert_allclose(rb.quat_rot(quat[0], local), want, atol=1e-6)
        wrong = rb.quat_rot(np.roll(quat[0], -1), local)  # the same numbers read as x,y,z,w
        self.assertGreater(np.abs(wrong - want).max(), 0.1)

    def test_projection_convention(self):
        cam_pos, q = np.array([0.0, 0, 2]), np.array([1.0, 0, 0, 0])  # looks down -z, image up = +y
        px = rb.project(K, cam_pos, q, np.array([[0, 0, 0], [0.2, 0, 0], [0, 0.2, 0]]))
        np.testing.assert_allclose(px, [[64, 48], [74, 48], [64, 38]], atol=1e-9)
        flipped = rb.quat_mul(q, np.array([0.0, 0, 1, 0]))  # looking along +z instead
        self.assertTrue(np.isnan(rb.project(K, cam_pos, flipped, [[0.2, 0, 0]])).all())  # behind it: no pixel

    def test_frame_times_and_tracking(self):
        ts = rb.frame_times(1.0, 2.0, 0.5, 30)
        self.assertEqual(len(ts), 61)
        self.assertAlmostEqual(ts[1] - ts[0], 0.5 / 30)
        self.assertAlmostEqual(ts[-1], 2.0)
        B = self.built()
        mid = np.array([15 * DT])
        np.testing.assert_allclose(rb.smooth_track(B, 1, mid, 0.004)[0, 0], V * mid[0], atol=1e-4)

    def test_edit_binding_depth_and_time(self):
        b = self.built()
        row = ["pick", "proof", 0, 2, 1, 1, {}]
        spec = {
            "manifest": b.info["source"]["manifest_sha256"],
            "bundle": rb.sha256(b.path / "bundle.json"),
            "shots": [row],
        }

        def parse_edit():
            return rb.edit_shots(b, spec, {"pick": {}})

        with self.assertRaisesRegex(ValueError, "depth"):
            parse_edit()
        b.rows["contact_deepest"][:] = 0
        self.assertEqual(parse_edit()["cut00"]["t1"], 1 / 24)
        for key in ("manifest", "bundle"):
            old = spec[key]
            spec[key] = "bad"
            with self.assertRaisesRegex(ValueError, "trajectory"):
                parse_edit()
            spec[key] = old
        spec["shots"] = [row, row]
        with self.assertRaisesRegex(ValueError, "monotonic"):
            parse_edit()
        spec["shots"] = [row]
        row[5] = 2
        with self.assertRaisesRegex(ValueError, "key"):
            parse_edit()

    def test_contact_audit(self):
        B = self.built()
        pairs = B.info["contact_audit"]["pairs"]
        self.assertEqual(pairs[0]["pair"], ["box", "floor"])
        self.assertAlmostEqual(pairs[0]["max_depth_mm"], 5.0, places=2)
        d = B.rows["contact_deepest"]
        self.assertTrue(np.isinf(d[0]))  # no contacts in that step
        self.assertAlmostEqual(float(d[3]), -0.005, places=6)


if __name__ == "__main__":
    result = unittest.main(argv=["test_render"], exit=False, verbosity=2).result
    if not result.wasSuccessful():
        raise SystemExit(1)
