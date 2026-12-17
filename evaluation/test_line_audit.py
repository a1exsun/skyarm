"""Synthetic single-clock layouts and reductions. Never construct or step a simulator."""

import json
import pathlib
import sys
import tempfile
import unittest
from unittest.mock import patch

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import dataset  # noqa: E402
import grade  # noqa: E402
import prepare  # noqa: E402


class Line(unittest.TestCase):
    def setUp(self):
        (HERE / "out").mkdir(exist_ok=True)
        tmp = tempfile.TemporaryDirectory(dir=HERE / "out")
        self.addCleanup(tmp.cleanup)
        self.root = pathlib.Path(tmp.name)
        (self.root / "station").mkdir()
        (self.root / "truth").mkdir()
        names = [f"p{i:02}_ffffff" for i in range(30)]
        parcels = [dict(name=n, size=[0.2, 0.12, 0.1], mass=0.5, yaw=0.01, friction=0.4, labels=[]) for n in names]
        raw = json.dumps(dict(parcels=parcels)).encode()
        (self.root / "station/station_input.json").write_bytes(raw)
        (self.root / "routes.json").write_bytes(b"{}")
        self.path = self.root / "truth/truth.json"
        self.truth = dict(
            split="dev",
            seed_sha256=grade.sha256_bytes(dataset.DEV_SEED),
            n_normal=20,
            n_abnormal=10,
            routes_sha256=grade.sha256_bytes(b"{}"),
            station_input_sha256=grade.sha256_bytes(raw),
            label_png_sha256={n: [] for n in names},
            items=[dict(name=n, category="normal" if i < 20 else "abnormal") for i, n in enumerate(names)],
        )
        self.path.write_text(json.dumps(self.truth))

    def test_seeds(self):
        self.assertEqual(dataset.dev_seed(0), dataset.DEV_SEED)
        self.assertEqual(len({dataset.dev_seed(i) for i in range(5)}), 5)
        for i in range(5):
            t = dict(self.truth, seed_sha256=grade.sha256_bytes(dataset.dev_seed(i)))
            self.assertEqual(grade.line_fields(t, grade.LINE, "a" * 64)["replicate"], i)
        for invalid in (-1, True, 5):
            with self.assertRaises(ValueError):
                dataset.dev_seed(invalid)

    def test_layout_and_registration(self):
        for layout in (True, False):
            out = self.root / str(layout)
            with patch.object(grade, "build_reference", return_value="a" * 64) as ref:
                plan = prepare.prepare(
                    self.root,
                    self.root / "registry",
                    out,
                    "script",
                    "b" * 64,
                    layout_only=layout,
                    support=True,
                    line=grade.LINE,
                )
            self.assertEqual(ref.call_count, int(not layout))
            self.assertNotIn("segments", plan)
            self.assertIsNone(plan["plan_sha256"])
            self.assertEqual(plan["support_rules"]["model"], "support_stage/v2")
            self.assertEqual(plan["register_sha256"] is None, layout)
            parcels = json.loads((out / "input.json").read_bytes())["parcels"]
            self.assertEqual([p["name"] for p in parcels], plan["order"])
            self.assertEqual(len(parcels), 30)
            self.assertLess(parcels[-1]["pos"][0], -2.0)

    def test_reject_segment_and_unseen(self):
        for invalid in (dict(segment=0), dict(plan="x"), dict(reference_digest=None)):
            kwargs = dict(line=grade.LINE, reference_digest="a" * 64, prompt_sha256="b" * 64)
            with self.assertRaises(ValueError):
                grade.register(self.path, "script", "continuous", self.root / "reg", **(kwargs | invalid))
        for t in (dict(self.truth, split="unseen"), dict(self.truth, items=self.truth["items"][:-1])):
            with self.assertRaises(ValueError):
                grade.line_fields(t, grade.LINE, "a" * 64)

    def test_late_failure_discards_reduction(self):
        good = dict(ok=True, physics_benchmark="pass", summary={"steps": 40}, steps_replayed=39)
        grade.line_audit.checked_result(good, 40)
        for change in (
            dict(ok=False),
            dict(physics_benchmark="fail"),
            dict(steps_replayed=38),
            dict(summary={"steps": 39}),
        ):
            with self.assertRaises(ValueError):
                grade.line_audit.checked_result(good | change, 40)

    def test_session_boundaries(self):
        reg = grade.line_fields(self.truth, grade.LINE, "a" * 64)
        session = dict(
            line=grade.LINE,
            sim_kwargs=dict(line=grade.LINE),
            prior_codes=[],
            parcels=self.truth["items"],
            kind="session",
        )
        ops = [session] + [dict(kind=k, item_seq=i) for i in range(1, 31) for k in ("item_start", "item_end")]
        check = grade.line_audit.validate_session
        check(reg, ops, self.truth, False)
        for values in (
            dict(prior_codes=["x"]),
            dict(sim_kwargs={}),
            dict(line=None),
            dict(parcels=session["parcels"][::-1]),
        ):
            with self.assertRaises(ValueError):
                check(reg, [session | values, *ops[1:]], self.truth, False)
        for change in (dict(items=[]), dict(segment=0), dict(segments=[])):
            with self.assertRaises(ValueError):
                check(reg | change, ops, self.truth, False)
        for rows in (ops[:-1], ops + ops[1:3], ops[:1] + ops[2:4] + ops[1:2] + ops[4:]):
            with self.assertRaises(ValueError):
                check(reg, rows, self.truth, False)

    def test_shared_contact_and_late_excess(self):
        import numpy as np

        grouped = grade.line_audit.groups(np.array([[1, 2], [2, 3], [0, 1]]), [1, 2])
        self.assertEqual(grouped[1].tolist(), [0, 2])
        self.assertEqual(grouped[2].tolist(), [0, 1])
        depths = {}
        row = dict(
            parcel="p",
            geom="g",
            peak_mm=0.5,
            peak_s=1.0,
            impact_n=10,
            impact_s=1.0,
            first_excess_s=None,
            excess_steps=0,
            excess_s=0.0,
        )
        grade.line_audit.merge_depths(
            depths, [row, dict(row, peak_mm=2.0, peak_s=4.0, first_excess_s=4.0, excess_steps=2, excess_s=0.004)]
        )
        self.assertEqual(depths["p", "g"]["first_excess_s"], 4.0)
        self.assertEqual(depths["p", "g"]["impact_s"], 1.0)
        self.assertEqual(depths["p", "g"]["excess_steps"], 2)
