"""Run from repo root: sim/.venv/bin/python -m unittest -v perception.test_perception"""

import ast
import json
import pathlib
import tempfile
import unittest

import numpy as np
import zxingcpp
from PIL import Image

from perception import decoder, labels, router, scene, station_check

HERE = pathlib.Path(__file__).resolve().parent
SIZE = (0.3, 0.22, 0.11)
ON_BELT = (0, 0, scene.BELT_Z + SIZE[2] / 2)


def top(tmp, labs, **kw):
    m, d = scene.build(SIZE, labs, ON_BELT, **kw)
    return scene.render(m, d, ["top"])["top"]


class StationMarks(unittest.TestCase):
    def test_dark_print_and_orientation_controls(self):
        rgb = np.full((480, 480, 3), 77, np.uint8)
        self.assertEqual(station_check.marks(rgb), [None] * 3)
        rgb[90:111, 90:111] = (77, 0, 0)
        rgb[90:111, 369:390] = (0, 38, 0)
        rgb[369:390, 90:111] = (0, 0, 77)
        for frame, expected in ((rgb, "upright"), (rgb[:, ::-1], "mirror"), (rgb[::-1, ::-1], "rot180")):
            self.assertEqual(station_check.orientation(station_check.marks(frame)), expected)
        for weak in ((0, 24, 0), (15, 38, 15), (77, 77, 77)):
            rgb[90:111, 369:390] = weak
            rgb[90:94, 369:373] = (0, 38, 0)
            self.assertIsNone(station_check.marks(rgb)[1])


class Perception(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmpdir = tempfile.TemporaryDirectory()
        cls.tmp = pathlib.Path(cls.tmpdir.name)
        cls.rng = np.random.default_rng(11)

    @classmethod
    def tearDownClass(cls):
        cls.tmpdir.cleanup()

    def label(self, text, fmt="qr", name=None):
        return labels.make_label(self.tmp / (name or f"{text}_{fmt}.png"), text, fmt)

    def test_six_faces_print_upright_and_unmirrored(self):
        # Red/green/blue mark print top-left/top-right/bottom-left. Each camera looks at its face from outside
        # with image up = +v, so red must be left of green and above blue on every face.
        png = labels.make_label(self.tmp / "marks.png", None, corner_marks=True)
        size = np.array([0.3, 0.24, 0.2])
        cams = {}
        for face in labels.FACES:
            u, v, n = labels.face_frame(face)
            cams[face] = (tuple(n * (np.abs(n) @ size / 2 + 0.4)), (*u, *v), 30)
        m, d = scene.build(size, [(f, png, 0.12, (0, 0)) for f in labels.FACES], (0, 0, 0), belt=False, cameras=cams)
        for face, rgb in scene.render(m, d, list(cams)).items():
            px = rgb.astype(int)

            def centroid(ch, px=px, face=face):
                mask = (px[..., ch] > 50) & (px[..., ch] > 2 * np.delete(px, ch, axis=2).max(axis=2))  # dim faces too
                ys, xs = np.nonzero(mask)
                self.assertGreater(len(xs), 50, f"{face}: mark {ch} not visible")
                return xs.mean(), ys.mean()

            (rx, ry), (gx, gy), (bx, by) = centroid(0), centroid(1), centroid(2)
            self.assertLess(rx, gx - 50, face)
            self.assertAlmostEqual(ry, gy, delta=10, msg=face)
            self.assertLess(ry, by - 50, face)
            self.assertAlmostEqual(rx, bx, delta=10, msg=face)

    def test_a_headline_label_prints_its_number_across_the_top_and_still_decodes(self):
        path = labels.make_label(self.tmp / "headline.png", "SA57877663", "qr", headline=True)
        self.assertEqual([r.text for r in zxingcpp.read_barcodes(Image.open(path))], ["SA57877663"])
        top = np.asarray(Image.open(path).convert("L"))[20:100, 8:-8] < 128
        cols = np.flatnonzero(top.any(axis=0))
        self.assertGreater(cols[-1] - cols[0], 0.8 * labels.PX)  # the number spans most of the label
        self.assertGreater(np.ptp(np.flatnonzero(top.any(axis=1))), 40)  # and stands over 40 of its 512 px

    def test_decoder_reads_only_pixels(self):
        tree = ast.parse((HERE / "decoder.py").read_text())
        mods = {a.name.split(".")[0] for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
        mods |= {n.module.split(".")[0] for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)}
        self.assertEqual(mods, {"re", "time", "numpy", "zxingcpp", "PIL"})
        args = [a.arg for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "decode" for a in n.args.args]
        self.assertEqual(args, ["rgb", "frame_id", "camera"])

    def test_swap_follows_texture_and_blank_does_not_reuse(self):
        for fmt in ("qr", "code128"):
            a, b = labels.new_id(self.rng), labels.new_id(self.rng)
            self.assertNotEqual(a, b)
            reads = [
                decoder.decode(top(self.tmp, [("+z", self.label(t, fmt, f"sw_{fmt}_{i}.png"), 0.11, (0, 0))]), i, "top")
                for i, t in enumerate([a, b, None])
            ]
            self.assertEqual([r["texts"] for r in reads], [[a], [b], []], fmt)
            self.assertEqual(reads[2]["status"], "none")

    def test_conflicts_same_frame_and_across_frames(self):
        a, b = labels.new_id(self.rng), labels.new_id(self.rng)
        pair = [("+z", self.label(a), 0.08, (-0.07, 0)), ("+z", self.label(b), 0.08, (0.07, 0))]
        r = decoder.decode(top(self.tmp, pair), 0, "top")
        self.assertEqual((r["status"], r["texts"]), ("conflict", sorted([a, b])))
        r1 = decoder.decode(top(self.tmp, [("+z", self.label(a), 0.08, (0, 0))]), 1, "top")
        r2 = decoder.decode(top(self.tmp, [("+z", self.label(b), 0.08, (0, 0))]), 2, "top")
        self.assertEqual((r1["status"], r2["status"]), ("ok", "ok"))
        self.assertEqual(decoder.merge([r1, r2])["status"], "conflict")
        self.assertEqual(router.route(decoder.merge([r1, r2]), {a: "A", b: "B"}), ("quarantine", "conflict"))

    def test_blank_occluded_unknown_and_routing(self):
        a = labels.new_id(self.rng)
        lab = [("+z", self.label(a), 0.08, (0, 0))]
        self.assertEqual(
            decoder.decode(top(self.tmp, [("+z", self.label(None), 0.08, (0, 0))]), 0, "t")["status"], "none"
        )
        hidden = top(self.tmp, lab, occluders=[("+z", (0, 0), (0.1, 0.1))])
        self.assertEqual(decoder.decode(hidden, 1, "t")["status"], "none")
        seen = decoder.merge([decoder.decode(top(self.tmp, lab), 2, "t")])
        self.assertEqual(router.route(seen, {a: "C"}), ("C", "routed"))
        self.assertEqual(router.route(seen, {}), ("quarantine", "unknown_route"))
        r = decoder.decode(top(self.tmp, [("+z", self.label("LEGACY-1"), 0.08, (0, 0))]), 3, "t")
        self.assertEqual((r["status"], r["texts"]), ("unknown", ["LEGACY-1"]))

    def test_diagonal_code128_corners_map_back(self):
        sym = np.array(zxingcpp.create_barcode("SA12345678", zxingcpp.BarcodeFormat.Code128).to_image(scale=3))
        sym = Image.fromarray(sym).resize((sym.shape[1], 120))
        canvas = Image.new("L", (1200, 900), 255)
        canvas.paste(sym, (300, 200))
        centre = (300 + sym.width / 2, 260)
        for angle in (0, 45, 60):
            r = decoder.decode(np.asarray(canvas.rotate(angle, Image.BILINEAR, fillcolor=255, center=centre)), 0, "x")
            self.assertEqual(r["texts"], ["SA12345678"], angle)
            np.testing.assert_allclose(np.mean(r["codes"][0]["corners"], 0), centre, atol=4)

    def test_denominators_exclude_samples_that_cannot_fail(self):
        from perception.bench import denominators

        def row(stratum, texts, route="quarantine", read=False, misread=(), lenient=False, cls="readable"):
            wrong = bool(misread) and route != "quarantine"
            return {"stratum": stratum, "class": cls, "fmt": "qr", "texts": texts, "route": [route, ""],
                    "read": read, "misread": list(misread), "wrong_exit": wrong, "expected": not misread,
                    "lenient": lenient}  # fmt: skip

        rows = [
            row("clean_top", [["SA00000001"]], "A", read=True),
            row("occluded_partial", [[]], lenient=True),  # passes with no read: not a read, not a misread chance
            row("blank", [[]]),
            row("unknown_code", [["LEGACY-1"]]),  # off-grammar text is not a parcel number
            row("conflict_same_face", [["SA00000002", "SA00000003"]]),
            row("unknown_route", [["SA00000004"]], read=True),  # read but not routable
            row("clean_side", [["SA99999999"]], "B", misread=["SA99999999"]),  # misread released to a wrong exit
            row("swap_top", [["SA00000005"], ["SA00000006"], []], "C", read=True),
        ]
        d = denominators(rows)
        self.assertEqual((d["total"], d["as_expected"], d["lenient"], d["read"]), (8, 7, 1, 3))
        self.assertEqual((d["misread"]["n"], d["misread"]["events"], d["misread"]["upper95"]), (5, 1, None))
        self.assertEqual((d["wrong_exit"]["n"], d["wrong_exit"]["events"]), (3, 1))
        self.assertEqual((d["normal_read"]["n"], d["normal_read"]["missed"]), (4, 1))
        self.assertEqual(d["emitted_frames"], 6)
        rows = [r for r in rows if not r["misread"]]
        self.assertEqual(denominators(rows)["misread"]["upper95"], round(1 - 0.05 ** (1 / 4), 4))

    def test_committed_samples_offline(self):
        # Frames rendered by `perception.bench --samples`; expectations written from the sample spec, not a decode.
        spec = json.loads((HERE / "samples" / "expected.json").read_text())
        self.assertGreaterEqual(len(spec), 15)
        for name, s in spec.items():
            reads = []
            for v in s["views"]:
                r = decoder.decode(np.asarray(Image.open(HERE / "samples" / f"{name}_{v['v']}.png")), name, "x")
                self.assertIn(r["status"], v["expect"], name)
                if v["texts"] is not None:
                    self.assertEqual(r["texts"], sorted(v["texts"]), name)
                self.assertFalse({t for t in r["texts"] if decoder.ID.fullmatch(t)} - set(s["printed"]), name)
                reads.append(r)
            if not name.startswith("swap"):
                self.assertIn(decoder.merge(reads)["status"], s["merged_expect"], name)


if __name__ == "__main__":
    unittest.main()
