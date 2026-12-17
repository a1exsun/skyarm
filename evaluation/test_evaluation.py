"""Tests that never start a simulation: generator, grading rules on hand-built contact facts (labelled fixtures,
not physics), integrity, clock, provenance, summaries and isolation. Optional regressions read packages recorded
elsewhere (out/audit-g1) without stepping them.

Run (repo root): sim/.venv/bin/python -I -m unittest discover -s evaluation -t evaluation -v
"""

import ast
import json
import os
import pathlib
import shutil
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import mujoco
import numpy as np
from PIL import Image

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path[:0] = [str(HERE)]
import dataset  # noqa: E402
import grade  # noqa: E402
import prepare  # noqa: E402

AUDIT = ROOT / "out" / "audit-g1" / "samples"


class Fixture:
    """Hand-built per-step contact facts for judge(): a grading fixture, not a physical trajectory."""

    def __init__(self, S=1000, dt=0.002):
        self.zones = {
            z: i
            for i, z in enumerate(
                ["conveyor", "floor", "fixture", "parcel", "tool", "finger_link", "arm"]
                + [f"outlet:{k}" for k in "ABCDQ"]
            )
        }
        self.dt, self.S = dt, S
        self.steps = np.arange(S)
        self.W = 10.0
        self.F = np.zeros((S, len(self.zones)))
        self.N = np.zeros((S, len(self.zones)), np.int32)
        self.z = np.full(S, 1.0)

    def t(self, i):
        return float(i * self.dt)

    def put(self, zone, a, b, frac=1.0):
        self.F[a:b, self.zones[zone]] += frac * self.W
        self.N[a:b, self.zones[zone]] += 1

    def facts(self):
        vz = np.concatenate([[0.0], np.diff(self.z) / self.dt])
        pos = np.zeros((self.S, 3))
        pos[:, 2] = self.z
        stop = np.zeros(self.S, bool)
        stop[0] = True
        return {"F": self.F, "N": self.N, "W": self.W, "pos": pos, "vz": vz, "omega": np.zeros(self.S), "stop": stop}

    def judge(self):
        return grade.judge(self, self.facts(), {}, self.S - 1)


def _placed(outlet="D", fall_steps=3, fall_m=0.003):
    """Robot holds the parcel until row 300, short flight, then the outlet carries it to the end."""
    fx = Fixture()
    fx.put("conveyor", 0, 100)
    fx.put("tool", 100, 300, 1.0)
    a = 300 + fall_steps
    fx.z[300:a] = np.linspace(1.0, 1.0 - fall_m, fall_steps)
    fx.z[a:] = 1.0 - fall_m
    fx.put(f"outlet:{outlet}", a, fx.S)
    return fx


class Judge(unittest.TestCase):
    def test_clean_placement(self):
        r = _placed().judge()
        self.assertEqual((r["final_outlet"], r["attribution"]), ("D", "supported"))
        self.assertGreaterEqual(r["stable_s"], 0.5)
        self.assertEqual(r["drops"], [])
        self.assertLessEqual(r["release_gap_m"], grade.RULES["release_gap_m"])

    def test_high_release_fails_without_any_drop_event(self):
        r = _placed(fall_steps=60, fall_m=0.12).judge()  # 120 mm above D, nothing logged
        self.assertEqual(r["final_outlet"], "D")
        self.assertEqual(r["drops"][0]["kind"], "free_fall")
        self.assertGreater(r["release_gap_m"], grade.RULES["release_gap_m"])

    def test_short_fall_after_losing_vacuum_is_a_drop(self):
        r = _placed(fall_steps=45, fall_m=0.044).judge()  # 44 mm in 0.09 s: under the old 0.1 s flight rule
        self.assertEqual(r["drops"][0]["kind"], "free_fall")

    def test_contacts_are_filed_under_the_pose_they_were_computed_on(self):
        """Row i of the package holds the contacts mj_step evaluated on the state of row i-1 (2 ms earlier)."""
        segs = [{"contact_n_pre": np.array([0, 2, 0, 1])}, {"contact_n_pre": np.array([3])}]
        keep, rows = grade.contact_rows(segs)
        self.assertEqual(rows.tolist(), [0, 0, 2, 3, 3, 3])
        self.assertTrue(keep.all())
        bad = grade.contact_rows([{"contact_n_pre": np.array([1, 0])}])  # contacts in row 0 cannot belong anywhere
        self.assertEqual((bad[0].tolist(), bad[1].tolist()), ([False], []))

    def test_contact_depth_limits_and_peak_time(self):
        ph = object.__new__(grade.Physics)
        ph.zones = {"parcel": 0, "tool": 1, "finger_link": 2}
        ph.gzone = np.array([0, 1, 2])
        ph.gname = ["p", "right_pad_a", "right_finger_a_link"]
        ph.c_geom = np.array([[0, 1], [1, 0], [0, 1], [2, 0]])
        ph.c_row = np.array([1, 2, 2, 3])
        ph.c_fn = np.array([5.0, 10.0, 20.0, 3.0])
        ph.depth = np.array([1.0, 9.1, 3.0, 0.01])
        ph.dt, ph.steps = 0.002, np.arange(4)
        pad, link = ph.contact_depths()
        self.assertEqual((pad["peak_s"], pad["excess_steps"], pad["impact_n"]), (0.004, 1, 30.0))
        self.assertEqual((link["limit_mm"], link["excess_steps"]), (0.0, 1))

    def test_straddle_and_adjacent_wall_are_unattributed(self):
        fx = _placed()
        fx.put("outlet:C", 400, 450, 0.2)  # brushes C's wall at 20 % of its weight after release
        r = fx.judge()
        self.assertIsNone(r["final_outlet"])
        self.assertEqual(r["attribution"], "unattributed_straddle:C+D")

    def test_wrong_entry_then_recovered_is_recorded(self):
        fx = Fixture()
        fx.put("tool", 0, 100)
        fx.put("outlet:A", 103, 300)  # released into A for 0.4 s
        fx.put("tool", 300, 500)  # picked back up
        fx.put("outlet:D", 503, fx.S)
        r = fx.judge()
        self.assertEqual(r["final_outlet"], "D")
        self.assertIn("A", [e["outlet"] for e in r["entries"]])
        self.assertEqual(r["grasps"], 2)

    def test_brush_while_held_is_not_an_entry(self):
        fx = _placed()
        fx.put("outlet:C", 200, 230, 0.2)  # touched C while still carried
        r = fx.judge()
        self.assertNotIn("C", [e["outlet"] for e in r["entries"]])
        self.assertIn("C", [b["outlet"] for b in r["brushes"]])

    def test_floor_is_a_drop_and_not_an_outlet(self):
        fx = Fixture()
        fx.put("tool", 0, 300)
        fx.put("floor", 400, fx.S)
        fx.z[300:400] = np.linspace(1.0, 0.0, 100)
        fx.z[400:] = 0.0
        r = fx.judge()
        self.assertEqual(r["drops"][0]["kind"], "floor")
        self.assertIsNone(r["final_outlet"])

    def test_still_held_at_the_end(self):
        fx = Fixture()
        fx.put("tool", 0, fx.S)
        self.assertEqual(fx.judge()["attribution"], "still_held")

    def test_short_stable_window_is_reported(self):
        fx = _placed()
        fx.z[450:] -= np.linspace(0, 0.5, fx.S - 450)  # keeps sinking 0.3 s after landing
        r = fx.judge()
        self.assertLess(r["stable_s"], grade.RULES["stable_s"])


class Collisions(unittest.TestCase):
    def test_classes(self):
        ph = object.__new__(grade.Physics)
        ph.zones = Fixture().zones
        names = ["left/forearm", "right/forearm", "belt_z3", "p00_aaaaaa", "right_finger_a_link", "left_cup0_rim0"]
        z = ["arm", "arm", "conveyor", "parcel", "finger_link", "tool"]
        ph.gname, ph.gzone = names, np.array([ph.zones[x] for x in z])
        ph.gside = np.array([1, 2, 0, 0, 2, 1])
        ph.c_geom = np.array([[0, 1], [0, 2], [4, 3], [5, 3], [1, 3]])
        ph.c_fn = np.array([5.0, 9.0, 1.0, 20.0, 3.0])
        ph.c_row = np.array([1, 2, 3, 4, 5])
        ph.steps, ph.dt = np.arange(10), 0.002
        c = ph.collisions(set())
        self.assertTrue(c["arm_arm"]["dangerous"] and c["arm_env"]["dangerous"])
        self.assertFalse(c["finger_link_parcel"]["dangerous"] or c["arm_parcel"]["dangerous"])
        self.assertNotIn("tool", json.dumps(sorted(c)))  # cup on parcel is the job, not a collision


class Clock(unittest.TestCase):
    def rows(self, wall_s):
        n = len(wall_s)
        return {"t_sim": np.arange(n) * 0.002, "t_wall_ns": (np.asarray(wall_s) * 1e9).astype(np.int64)}

    def test_real_time(self):
        w = np.arange(5000) * 0.002
        self.assertTrue(grade.raw_clock(self.rows(w))["realtime_ok"])

    def test_ahead_then_stall_100s(self):
        """Runs 30x faster than the wall, then the wall stops 100 s: the one-sided lag guard sees nothing."""
        w = np.arange(300000) * 0.002 / 30  # 600 s of sim in 20 s of wall
        w[150000:] += 100.0
        r = self.rows(w)
        self.assertFalse(grade.reader.realtime_guard(r)[1])
        c = grade.raw_clock(r)
        self.assertFalse(c["realtime_ok"])
        self.assertGreater(c["wall_gap_max_s"], 99)


class Integrity(unittest.TestCase):
    def setUp(self):
        self.tmp = pathlib.Path(tempfile.mkdtemp(dir=HERE / "out" if (HERE / "out").exists() else None))

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_ops_chain_detects_edits(self):
        p = self.tmp / "ops.jsonl"
        prev, lines = "0" * 64, []
        for k in ("session", "decode", "end"):
            raw = json.dumps({"kind": k, "prev": prev}).encode() + b"\n"
            lines.append(raw)
            prev = grade.sha256_bytes(raw)
        p.write_bytes(b"".join(lines))
        self.assertEqual(grade.read_ops(p)[1], [])
        p.write_bytes(lines[0] + lines[2])  # decode line removed
        self.assertTrue(grade.read_ops(p)[1])

    def test_summary_refuses_mixed_and_debug_sources(self):
        reg = self.tmp / "reg"
        dataset.build(dataset.DEV_SEED, self.tmp / "dev", "dev", "x")
        truth = self.tmp / "dev/truth/truth.json"

        def rep(track, name, partial=False):
            f = self.tmp / f"{name}.json"
            h, _ = grade.register(truth, track, "continuous", reg, batch_id=name)
            counts = {
                "normal_success": 18,
                "abnormal_quarantined": 10,
                "misdelivery": 0,
                "dangerous_collision_steps": 0,
            }
            f.write_text(
                json.dumps(
                    {
                        "track": track,
                        "split": "dev",
                        "valid": True,
                        "counts": counts,
                        "batch_id": name,
                        "partial": partial,
                        "register_sha256": h,
                        "seed_sha256": "x",
                        "denominators": {"total": 30},
                    }
                )
            )
            return f

        a = rep("script", "a")
        self.assertEqual(grade.summarize([a], reg)["denominator"], 30)
        b = rep("script", "b")
        for files in ([a], [b], [a, a]):
            with self.assertRaisesRegex(ValueError, "whole ledger"):
                grade.summarize(files, reg)
        self.assertEqual(grade.summarize([a, b], reg)["denominator"], 60)
        with self.assertRaisesRegex(ValueError, "partial"):
            grade.summarize([a, b, rep("script", "c", True)], reg)
        oracle = rep("oracle_truth", "d")
        with self.assertRaisesRegex(ValueError, "mixed sources"):
            grade.summarize([a, oracle], reg)
        with self.assertRaisesRegex(ValueError, "never enters a score summary"):
            grade.summarize([oracle], reg)
        with self.assertRaisesRegex(ValueError, "acceptance disabled"):
            grade.summarize([rep("skydive", "e")], reg)
        ledger = reg / "ledger.jsonl"
        ledger.write_bytes(b"".join(ledger.read_bytes().splitlines(keepends=True)[:-1]))
        with self.assertRaisesRegex(ValueError, "omits"):
            grade.read_ledger(reg)

    def test_layout_and_missing_plan(self):
        dev, reg = self.tmp / "dev", self.tmp / "registry"
        truth = dataset.build(dataset.DEV_SEED, dev, "dev", "x")
        tp = dev / "truth/truth.json"
        plan = prepare.prepare(dev, reg, self.tmp / "layout", "script", "a" * 64, layout_only=True)
        self.assertFalse(reg.exists())
        self.assertEqual([n for g in plan["segments"] for n in g["names"]], [i["name"] for i in truth["items"]])
        self.assertTrue(all(1 <= len(g["names"]) <= 3 for g in plan["segments"]))
        h, _ = grade.plan(tp, dev / "station", "script", "continuous", reg)
        path = self.tmp / "index.json"
        for order in ([], [1, 0], [0, 0]):
            path.write_text(
                json.dumps({"plan_sha256": h, "segments": [{"index": i, "batch_dir": str(self.tmp)} for i in order]})
            )
            report = grade.grade_plan(path, tp, reg)
            self.assertFalse(report["valid"])
            self.assertEqual(report["denominators"]["total"], 30)
            self.assertEqual(report["counts"]["normal_success"], 0)
            self.assertNotIn("throughput_per_hour", report)
            self.assertTrue(any("reordered" in x for x in report["problems"]))
        next((dev / "station/labels").glob("*.png")).write_bytes(b"changed")
        with self.assertRaisesRegex(ValueError, "label hash"):
            prepare.prepare(dev, reg, self.tmp / "bad", "script", "a" * 64, layout_only=True)

    def test_complete_segment_aggregation_fixture(self):
        dev, reg = self.tmp / "dev", self.tmp / "reg"
        truth = dataset.build(dataset.DEV_SEED, dev, "dev", "x")
        tp = dev / "truth/truth.json"
        h, plan_file = grade.plan(tp, dev / "station", "script", "continuous", reg)
        rows, reports = [], []
        for group in json.loads(plan_file.read_text())["segments"]:
            idx = group["index"]
            grade.register(tp, "script", "continuous", reg, plan=h, segment=idx)
            folder = self.tmp / str(idx)
            folder.mkdir()
            session = str(idx)
            raw = json.dumps({"kind": "session", "challenge": session, "prev": "0" * 64}).encode()
            (folder / "ops.jsonl").write_bytes(raw)
            t = idx * 2_000_000_000
            rows.append(
                {
                    "index": idx,
                    "batch_dir": str(folder),
                    "start_ns": t,
                    "end_ns": t + 10**9,
                    "ops_sha256": grade.sha256_bytes(raw),
                    "session_sha256": grade.sha256_bytes(session.encode()),
                    "end_reason": "complete",
                    "operator_exit": 0,
                }
            )
            reports.append(
                {
                    "valid": True,
                    "physics_benchmark": {"physics_benchmark": "pass", "accepted": False},
                    "items": [
                        dict(i, outcome="success", reasons=[]) for i in truth["items"] if i["name"] in group["names"]
                    ],
                    "counts": {"dangerous_collision_steps": 0},
                    "problems": [],
                    "gate": {},
                    "collisions": {},
                    "clock": {},
                    "plan_sha256": h,
                    "segment": idx,
                    "batch_id": group["batch_id"],
                    "start_utc": "2099-01-01T00:00:00Z",
                    "wall_ns": [t, t + 10**9],
                }
            )
        path = self.tmp / "segments.json"
        path.write_text(json.dumps({"plan_sha256": h, "segments": rows}))
        with patch.object(grade, "grade", side_effect=reports):
            r = grade.grade_plan(path, tp, reg)
        self.assertTrue(r["valid"], r["problems"])
        self.assertEqual((r["counts"]["normal_success"], r["counts"]["abnormal_quarantined"]), (20, 10))
        self.assertFalse(r["gate"]["pass"])
        self.assertEqual(r["wall"]["gaps_s"], len(rows) - 1)
        self.assertNotIn("throughput_per_hour", r)

    def test_unseen_without_ledger(self):
        dev = self.tmp / "dev"
        truth = dataset.build(dataset.DEV_SEED, dev, "dev", "x")
        tp = dev / "truth/truth.json"
        tp.write_text(json.dumps({**truth, "split": "unseen"}))
        with self.assertRaisesRegex(ValueError, "seed ledger"):
            grade.register(tp, "script", "continuous", self.tmp / "reg")
        with self.assertRaisesRegex(ValueError, "seed ledger"):
            grade.plan(tp, dev / "station", "script", "continuous", self.tmp / "reg")

    def test_provenance_never_claims_skydive_without_evidence(self):
        self.assertIn("不得称为 Skydive", grade.provenance_text({"source": "skydive"}))
        t = grade.provenance_text({"source": "skydive", "provenance_sha256": "ab"})
        self.assertIn("不得称为 Skydive", t)
        p = self.tmp / "evidence"
        start = "2026-01-01T00:00:00Z"
        info = {
            "ops": [
                {"kind": "session", "challenge": "x", "source": "skydive"},
                {"kind": "command", "cmd": {"cmd_id": "a"}},
            ],
            "manifest": {"start_utc": start},
            "register": {"source": "skydive"},
        }
        pkg = SimpleNamespace(rows={"t_wall_ns": [0, 2_000_000_000]})
        ev = {
            "format": "skyarm-provenance-evidence",
            "challenge": "x",
            "cmd_ids": ["a"],
            "start_utc": start,
            "end_utc": "2026-01-01T00:00:03Z",
        }
        for bad in ("junk", [], {}, dict(ev, end_utc=start), dict(ev, challenge="y"), dict(ev, cmd_ids=["b"])):
            p.write_text(json.dumps(bad))
            self.assertEqual(grade.check_evidence(p, info, pkg)["level"], "none")
        p.write_text(json.dumps(ev))
        for line in (None, grade.LINE):
            info["register"].update(line=line, prompt_sha256="a" * 64)
            for path in (None, p):
                self.assertEqual(grade.check_evidence(path, info, pkg)["level"], "none")
        self.assertIn("不得称为 Skydive", grade.provenance_text(info["register"], dict(level="app_consistent")))
        self.assertNotIn("已证明", t)
        self.assertIn("不是任何策略", grade.provenance_text({"source": "oracle_truth"}))

    def test_retired_reports_and_script_control(self):
        reg = self.tmp / "registry"
        truth = dict(split="dev", items=[], n_normal=20, n_abnormal=10, seed_sha256="x")
        record = dict(batch_id="one", source="script", split="dev", n_normal=20, n_abnormal=10, seed_sha256="x")
        key = grade._ledgered(reg, reg / "one.json", record, "batch")
        report = grade.unreadable("synthetic", truth, record, [])
        report.update(register_sha256=key, seed_sha256="x")
        path = self.tmp / "report.json"

        def summary(data):
            path.write_text(json.dumps(data))
            return grade.summarize([path], reg)

        self.assertEqual(summary(report)["valid_batches"], 0)
        report.update(valid=True, scored_track=True, gate_eligible=True, provenance="obsolete claim")
        report["gate"]["pass"] = True
        report["counts"].update(normal_success=20, abnormal_quarantined=10)
        self.assertEqual(summary(report)["normal_success"], 20)
        invalid = dict(
            report, valid=False, scored_track=False, gate={"pass": False}, counts=dict(report["counts"], misdelivery=1)
        )
        reduced = summary(invalid)
        self.assertEqual(
            (
                reduced["normal_success"],
                reduced["abnormal_quarantined"],
                reduced["misdelivery"],
                reduced["denominator"],
            ),
            (0, 0, 1, 30),
        )
        self.assertIn("关卡 通过", grade.markdown(report))
        self.assertNotIn("obsolete claim", grade.markdown(report))
        old = dict(level="app_consistent")
        for bad in (
            dict(provenance_check=old),
            dict(segments={"0": dict(provenance_check=old)}),
            dict(provenance_check=[]),
            dict(provenance_check=False),
            dict(scored_track=False),
            dict(segments={"0": dict(level="app_consistent")}),
            dict(provenance_check=dict(level="window_consistent")),
        ):
            with self.assertRaises(ValueError):
                summary(report | bad)
            self.assertIn("关卡 未通过", grade.markdown(report | bad))
        for mode in ("continuous", "segmented"):
            for level in ("none", "window_consistent", "app_consistent"):
                legacy = dict(report, track="skydive", mode=mode, provenance_check=dict(level=level))
                if mode == "segmented":
                    legacy.pop("clock")
                    legacy["counts"] = {"dangerous_collision_steps": 0}
                with self.assertRaisesRegex(ValueError, "acceptance disabled"):
                    summary(legacy)
                text = grade.markdown(legacy)
                self.assertIn("关卡 未通过", text)
                self.assertIn("不得称为 Skydive", text)
                self.assertNotIn("obsolete claim", text)
        self.assertNotIn("skydive", grade.SCORED)

    def test_human_physics_only(self):
        reg = self.tmp / "registry"
        truth = dict(split="dev", items=[], n_normal=20, n_abnormal=10, seed_sha256="x")
        record = dict(batch_id="one", source="human", split="dev", n_normal=20, n_abnormal=10, seed_sha256="x")
        key = grade._ledgered(reg, reg / "one.json", record, "batch")
        report = grade.unreadable("synthetic", truth, record, [])
        report.update(
            register_sha256=key,
            seed_sha256="x",
            valid=True,
            scored_track=True,
            gate_eligible=True,
            provenance="stale operator claim",
            physics_benchmark={"accepted": True},
        )
        report["gate"].update({"pass": True, "normal": "20/20", "abnormal": "10/10"})
        report["counts"].update(normal_success=20, abnormal_quarantined=10)
        path = self.tmp / "report.json"
        warning = "登记为人工，未证实操作者。"
        for level in ("none", "window_consistent", "app_consistent"):
            self.assertEqual(grade.provenance_text(record, dict(level=level, system_verified=True)), warning)
        for mode in ("continuous", "segmented"):
            report["mode"] = mode
            if mode == "segmented":
                report["segments"] = {"0": dict(gate={"pass": True}, gate_eligible=True)}
            path.write_text(json.dumps(report))
            result = grade.summarize([path], reg)
            self.assertFalse(grade.report_status(report)["pass"])
            self.assertEqual(result["provenance"], warning)
            self.assertFalse(result["gate_eligible"])
            self.assertEqual(
                (result["denominator"], result["normal_success"], result["abnormal_quarantined"]), (30, 20, 10)
            )
            text = grade.markdown(report)
            self.assertIn(warning, text)
            self.assertNotIn("stale operator claim", text)
            self.assertIn("关卡 未通过", text)
            self.assertIn("有效：是", text)
            self.assertIn("20/20", text)
            self.assertEqual(json.loads(path.read_bytes()), report)
        info = dict(register=record, ops=[dict(source="human", kind="session")])
        with patch.object(grade, "window_evidence", side_effect=AssertionError):
            self.assertEqual(grade.check_evidence(path, info, None)["level"], "none")
        for check in (dict(level="window_consistent"), dict(system_verified=True)):
            path.write_text(json.dumps(dict(report, provenance_check=check)))
            with self.assertRaises(ValueError):
                grade.summarize([path], reg)
        self.assertNotIn("human", grade.GATE_TRACKS)

    def test_plan_source_gate(self):
        # Use synthetic precomputed outcomes only. No model or trajectory is opened.
        items = [
            dict(name=f"p{i}", category="normal" if i < 20 else "abnormal", outcome="success", reasons=[])
            for i in range(30)
        ]
        truth = self.tmp / "truth.json"
        truth.write_text(json.dumps(dict(split="dev", seed_sha256="x", n_normal=20, n_abnormal=10, items=items)))
        index = self.tmp / "segments.json"
        groups, ledger, rows, reports = [], [dict(kind="plan", register_sha256="p")], [], []
        for i in range(10):
            batch = self.tmp / str(i)
            batch.mkdir()
            raw = json.dumps(dict(kind="session", prev="0" * 64, challenge=str(i))).encode()
            (batch / "ops.jsonl").write_bytes(raw)
            subset = items[3 * i : 3 * i + 3]
            group = dict(index=i, batch_id=str(i), names=[x["name"] for x in subset])
            groups.append(group)
            ledger.append(dict(kind="batch", id=str(i), plan_sha256="p"))
            rows.append(
                dict(
                    index=i,
                    batch_dir=str(batch),
                    ops_sha256=grade.sha256_bytes(raw),
                    session_sha256=grade.sha256_bytes(str(i).encode()),
                    end_reason="complete",
                )
            )
            reports.append(
                dict(
                    batch_id=str(i),
                    segment=i,
                    plan_sha256="p",
                    valid=True,
                    items=subset,
                    physics_benchmark=dict(physics_benchmark="pass", accepted=True),
                    counts=dict(dangerous_collision_steps=0),
                    gate={},
                    clock={},
                    collisions={},
                    problems=[],
                )
            )
        index.write_text(json.dumps(dict(plan_sha256="p", segments=rows)))
        for source, level, passed in (
            ("script", "none", True),
            ("human", "none", False),
            ("script", "app_consistent", False),
            ("skydive", "window_consistent", False),
            ("skydive", "app_consistent", False),
        ):
            plan = dict(
                plan_id="test",
                source=source,
                truth_sha256=grade.sha256_bytes(truth.read_bytes()),
                segments=groups,
                code=dict(dirty=False),
            )
            results = [dict(r, track=source, provenance_check=dict(level=level)) for r in reports]
            with (
                patch.object(grade, "find_plan", return_value=plan),
                patch.object(grade, "read_ledger", return_value=ledger),
                patch.object(grade, "grade", side_effect=results),
            ):
                result = grade.grade_plan(index, truth, self.tmp)
            self.assertIs(result["gate"]["pass"], passed, result["problems"])
            self.assertIs(result["valid"], passed or source == "human")
            if source == "human":
                self.assertFalse(result["gate_eligible"])
                self.assertTrue(result["scored_track"])
                self.assertTrue(result["physics_benchmark"]["accepted"])
                self.assertEqual(result["gate"]["normal"], "20/20")
                self.assertEqual(result["gate"]["abnormal"], "10/10")
                self.assertEqual(result["provenance"], "登记为人工，未证实操作者。")
                self.assertTrue(all(not seg["gate"]["pass"] for seg in result["segments"].values()))
            self.assertNotIn("app_consistent", json.dumps(result))

    def test_local_reply_requires_matching_publication_and_place(self):
        code = "SA12345678"
        ops = [
            dict(kind="item_start", item_seq=1),
            dict(kind="decode", item_seq=1, frame_id=8, texts=[code]),
            dict(kind="scan_public", item_seq=1, frame_id=8),
            dict(kind="command", item_seq=1, cmd=dict(cmd_id="p", skill="place", args=dict(outlet="A"))),
            dict(kind="receipt", cmd_id="p", skill="place", status="done"),
            dict(kind="item_end", item_seq=1),
            dict(kind="receipt", cmd_id="d", skill="item_done", status="done"),
        ]
        reply = dict(nonce_sha256="a" * 64, code=code, outlet="A")
        event = dict(receipts=[[5, "12345678", "item_done", "done"]], local_reply=reply)
        result = grade.check_local_reply([event], ops, "a" * 64)
        self.assertTrue(result["matches_public_read_and_action"])
        for error in (dict(code="SA00000000"), dict(outlet="B"), dict(nonce_sha256="b" * 64)):
            with self.assertRaises(ValueError):
                grade.check_local_reply([{**event, "local_reply": {**reply, **error}}], ops, "a" * 64)
        for publication in (dict(item_seq=2), dict(frame_id=7)):
            wrong = [*ops[:2], {**ops[2], **publication}, *ops[3:]]
            with self.assertRaises(ValueError):
                grade.check_local_reply([event], wrong, "a" * 64)
        self.assertEqual(grade.public_reads([ops[0], ops[2], ops[1], *ops[3:]]), {1: set()})
        self.assertEqual(grade.public_reads([*ops[:2], *ops[3:], ops[2]]), {1: set()})

    def test_window_receipts_never_upgrade_source(self):
        path = self.tmp / "00.json"
        folder = path.with_suffix(".images")
        folder.mkdir()
        start = "2026-12-17T00:00:00Z"
        end = "2026-12-17T00:00:05Z"
        session = {"kind": "session", "source": "unverified", "challenge": "1" * 32, "t_wall_ns": 0}
        cmd = {"kind": "command", "cmd": {"cmd_id": "c-12345678", "skill": "pick"}, "t_wall_ns": 2000000000}
        rec = {
            "kind": "receipt",
            "seq": 2,
            "cmd_id": "c-12345678",
            "skill": "pick",
            "status": "done",
            "t_wall_ns": 4000000000,
        }
        ops = [session, cmd, rec, {"kind": "end"}]
        rows = [[2, "12345678", "pick", "done"]]
        events = []
        for i, t in enumerate([start, end]):
            event = {
                "utc": t,
                "launcher": "working" if i else "idle",
                "input_visible": not i,
                "receipts": rows if i else [],
            }
            for side in ["launcher", "station"]:
                file = folder / f"{i:02d}-{side}.jpg"
                Image.new("RGB", (16, 16)).save(file)
                event[side + "_image"] = {
                    "path": str(file.relative_to(self.tmp)),
                    "sha256": grade.sha256_bytes(file.read_bytes()),
                }
            events.append(event)
        ev = {
            "format": "skyarm-window-evidence-v1",
            "challenge": session["challenge"],
            "events": events,
            "start_utc": start,
            "end_utc": end,
            "bundle": "com.openai.sky.dive",
            "title": "SkyArm 合成分拣台",
            "input_sha256": "b" * 64,
            "window_id": 1,
            "launcher_window_id": 2,
            "browser_pid": 3,
            "launcher_pid": 4,
            "receipts": rows,
            "final_text": None,
        }

        def check(data):
            path.write_text(json.dumps(data))
            return grade.window_evidence(path, ops, "b" * 64, start)

        r = check(ev)
        self.assertEqual(r["level"], "window_consistent")
        self.assertEqual(r["source"], "unverified")
        self.assertFalse(r["system_verified"])
        session["source"] = "script"
        self.assertEqual(check(ev)["level"], "none")
        session["source"] = "skydive"
        info = dict(ops=ops, manifest=dict(start_utc=start), register=dict(source="script", prompt_sha256="b" * 64))
        self.assertEqual(grade.check_evidence(path, info, None)["level"], "none")
        info["register"]["source"] = "skydive"
        diagnostic = grade.check_evidence(path, info, None)
        self.assertEqual(diagnostic["level"], "window_consistent")
        self.assertEqual(diagnostic["source"], "unverified")
        cmd["source"] = "script"
        self.assertEqual(check(ev)["level"], "none")
        del cmd["source"]
        for key, value in [("input_sha256", None), ("challenge", "2" * 32), ("receipts", []), ("events", events[:1])]:
            self.assertEqual(check({**ev, key: value})["level"], "none")
        (folder / "01-launcher.jpg").write_bytes(b"changed")
        self.assertEqual(check(ev)["level"], "none")

    def test_unreadable_batch_keeps_the_denominator(self):
        dev = self.tmp / "dev"
        t = dataset.build(dataset.DEV_SEED, dev, "dev", "x")
        b = self.tmp / "batch"
        (b / "telemetry").mkdir(parents=True)  # no manifest, no events, no ops
        r = grade.grade(b, dev / "truth" / "truth.json", self.tmp / "reg")
        self.assertFalse(r["valid"])
        self.assertEqual(r["gate"]["normal"], f"0/{t['n_normal']}")
        self.assertEqual(r["denominators"]["total"], 30)
        self.assertTrue(any("not pre-registered" in p for p in r["problems"]))
        (b / "telemetry/manifest.json").write_bytes(b"{")
        broken = grade.grade(b, dev / "truth/truth.json", self.tmp / "reg", partial=True)
        self.assertTrue(broken["partial"])
        self.assertFalse(broken["valid"])
        self.assertEqual(len(broken["items"]), 30)
        self.assertIn("0/20", grade.markdown(broken))

    def test_register_binds_truth_and_rules(self):
        dev = self.tmp / "dev"
        dataset.build(dataset.DEV_SEED, dev, "dev", "x")
        h, path = grade.register(dev / "truth" / "truth.json", "oracle_truth", "continuous", self.tmp / "reg")
        rec = json.loads(path.read_text())
        self.assertEqual(grade.sha256_bytes(path.read_bytes()), h)
        self.assertEqual(rec["truth_sha256"], grade.sha256_bytes((dev / "truth" / "truth.json").read_bytes()))
        with self.assertRaises(ValueError):
            grade.register(dev / "truth" / "truth.json", "anonymous", "continuous", self.tmp / "reg")


class PlantRules(unittest.TestCase):
    """Model edits replay cannot see: compiled from XML only, never stepped."""

    XML = """<mujoco><option timestep="0.002" fricmix="min" gravity="{g}"/><worldbody>
      <body name="p00_aaaaaa" gravcomp="{gc}"><freejoint/><geom name="p00_aaaaaa" type="box" size=".1 .1 .1"
      friction="{mu} 0.005 0.0001" mass="1"/></body><body name="b"><freejoint/><geom size=".05"/></body>
      </worldbody>{eq}</mujoco>"""

    class Pkg:
        manifest = {"dt": 0.002}
        segments = [{"contact_geom": np.zeros((0, 2), np.int32), "contact_friction": np.zeros((0, 5))}]

    def check(self, g="0 0 -9.81", gc=0, mu=0.4, eq=""):
        m = mujoco.MjModel.from_xml_string(self.XML.format(g=g, gc=gc, mu=mu, eq=eq))
        truth = {"items": [{"name": "p00_aaaaaa", "friction": 0.4}]}
        return grade.plant_rules(m, self.Pkg(), truth, {"p00_aaaaaa"})

    def test_clean(self):
        self.assertEqual(self.check(), [])

    def test_both_clocks_require_two_ms(self):
        m = mujoco.MjModel.from_xml_string(self.XML.format(g="0 0 -9.81", gc=0, mu=0.4, eq=""))
        pkg = self.Pkg()
        pkg.manifest = {"dt": 0.001}
        self.assertIn("manifest.dt != 0.002", grade.plant_rules(m, pkg, {"items": []}, set()))
        m.opt.timestep = 0.001
        self.assertTrue(any("timestep" in x for x in grade.plant_rules(m, self.Pkg(), {"items": []}, set())))

    def test_each_cheat_is_reported(self):
        self.assertTrue(self.check(g="0 0 -5"))
        self.assertTrue(self.check(gc=1))
        self.assertTrue(self.check(mu=5.0))
        eq = '<equality><connect body1="p00_aaaaaa" body2="b" anchor="0 0 0"/></equality>'
        self.assertTrue(any("CONNECT" in x for x in self.check(eq=eq)))


class Dataset(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = pathlib.Path(tempfile.mkdtemp())
        cls.t = dataset.build(dataset.DEV_SEED, cls.tmp / "a", "dev", "s")
        dataset.build(dataset.DEV_SEED, cls.tmp / "b", "dev", "s")

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def test_reproducible(self):
        for f in ("station/station_input.json", "routes.json", "truth/truth.json"):
            self.assertEqual((self.tmp / "a" / f).read_bytes(), (self.tmp / "b" / f).read_bytes(), f)

    def test_composition(self):
        items = self.t["items"]
        self.assertEqual((self.t["n_normal"], self.t["n_abnormal"]), (20, 10))
        self.assertEqual(sorted(i["expected"] for i in items if i["category"] == "normal"), sorted("ABCD" * 5))
        self.assertTrue(all(i["expected"] == "Q" for i in items if i["category"] == "abnormal"))
        self.assertEqual({i["kind"] for i in items if i["category"] == "abnormal"}, set(dataset.ABNORMAL))
        faces = {lab["face"] for i in items for lab in i["labels"]}
        self.assertTrue({"-z", "+z"} <= faces and faces & {"+x", "-x", "+y", "-y"})
        self.assertTrue(any(lab and max(map(abs, lab)) > 0.005 for lab in self._offsets()))
        self.assertTrue(all(r["causes"] for r in self.t["rejected_draws"]))

    def _offsets(self):
        inp = json.loads((self.tmp / "a" / "station" / "station_input.json").read_text())
        return [lab["offset"] for p in inp["parcels"] for lab in p["labels"]]

    def test_duplicate_is_adjacent_and_routes_are_independent_truth(self):
        items = self.t["items"]
        dup = next(i for i in items if i["kind"] == "duplicate_id")
        src = items[dup["duplicate_of_seq"]]
        self.assertEqual(dup["seq"], src["seq"] + 1)
        self.assertEqual(dup["labels"][0]["text"], src["labels"][0]["text"])
        routes = json.loads((self.tmp / "a" / "routes.json").read_text())
        unk = next(i for i in items if i["kind"] == "unknown_route")
        self.assertNotIn(unk["labels"][0]["text"], routes)
        self.assertGreater(len(routes), 30)  # decoys

    def test_station_input_carries_no_truth(self):
        raw = (self.tmp / "a" / "station" / "station_input.json").read_text()
        for word in ("expected", "category", "kind", "fault", "normal", "abnormal", "SA", "LEGACY", "duplicate"):
            self.assertNotIn(word, raw)
        names = [p.name for p in (self.tmp / "a" / "station" / "labels").iterdir()]
        self.assertTrue(all(len(n) == 20 for n in names))  # 16 hex + .png, nothing derived from the number

    def test_unseen_ledger(self):
        led = self.tmp / "ledger.jsonl"
        seed = os.urandom(32)
        dataset.unseen(seed, "c0ffee", led, self.tmp / "u1")
        with self.assertRaisesRegex(ValueError, "already registered"):
            dataset.unseen(os.urandom(32), "c0ffee", led, self.tmp / "u2")
        with self.assertRaises(ValueError):
            dataset.unseen(b"short", "other", led, self.tmp / "u3")
        text = led.read_text() + "".join(p.read_text() for p in (self.tmp / "u1").rglob("*.json"))
        tp = self.tmp / "u1/truth/truth.json"
        self.assertEqual(
            grade.seed_record(json.loads(tp.read_bytes()), grade.sha256_bytes(tp.read_bytes()), led), "c0ffee"
        )
        with self.assertRaisesRegex(ValueError, "missing"):
            grade.seed_record(json.loads(tp.read_bytes()), "changed", led)
        self.assertNotIn(seed.hex(), text)
        self.assertIn(grade.sha256_bytes(b"c0ffee" + seed), led.read_text())


class Isolation(unittest.TestCase):
    def imports(self, f):
        tree = ast.parse((HERE / f).read_text())
        out = set()
        for n in ast.walk(tree):
            if isinstance(n, ast.Import):
                out |= {a.name for a in n.names}
            elif isinstance(n, ast.ImportFrom):
                out |= {f"{n.module}.{a.name}" for a in n.names} | {n.module}
        return out

    def test_truth_is_not_the_controller_lookup(self):
        for f in ("grade.py", "dataset.py"):
            im = self.imports(f)
            self.assertFalse({x for x in im if "router" in x or x.startswith("cockpit")}, f)


@unittest.skipUnless((AUDIT / "highrelease" / "telemetry").exists(), "out/audit-g1 samples not on this machine")
class AuditSamples(unittest.TestCase):
    """Packages recorded by the G1 reviewer at 0012087. Read and analysed only; nothing is stepped or rendered."""

    def judge(self, name):
        pkg = grade.reader.Package(AUDIT / name / "telemetry")
        m = mujoco.MjModel.from_binary_path(str(AUDIT / name / "telemetry" / "model.mjb"))
        self.assertFalse(any(e["kind"] == "drop" for e in pkg.events), "sample must have no drop log")
        ph = grade.Physics(pkg, m)
        f = ph.parcel("p")
        ph.resolve({"p": f})
        return grade.judge(ph, f, {}, ph.S - 2)

    def test_high_release_into_d_without_drop_log(self):
        r = self.judge("highrelease")
        self.assertTrue(r["drops"] or r["release_gap_m"] > grade.RULES["release_gap_m"])

    def test_crossbin_wall_hit(self):
        r = self.judge("crossbin")
        self.assertIsNone(r["final_outlet"])
        self.assertIn("C", r["attribution"])


if __name__ == "__main__":
    unittest.main()
