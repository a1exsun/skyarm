"""Source acceptance regressions. No station, physical runtime, real evidence or unseen inputs."""

import ast
import hashlib
import json
import runpy
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "evaluation/grade.py"
OLD = "app_consistent"
WINDOW = "window_consistent"


def deny_actions(event, args):
    if event.startswith(("subprocess.", "socket.", "os.exec", "os.spawn", "os.posix_spawn", "os.system")):
        raise PermissionError(event)


def isolated_grader():
    # Only pure paths are exercised. A call through any plant or replay dependency must fail.
    deps = {k: SimpleNamespace() for k in ("mujoco", "line_audit", "reader", "replay", "support_audit")}
    deps.update(
        numpy=SimpleNamespace(ndarray=list), PIL=SimpleNamespace(Image=None), perception=SimpleNamespace(decoder=None)
    )
    with patch.dict(sys.modules, deps), patch.object(sys, "path", sys.path.copy()):
        return SimpleNamespace(**runpy.run_path(str(SOURCE)))


def write(path, value):
    data = json.dumps(value).encode()
    path.write_bytes(data)
    return hashlib.sha256(data).hexdigest()


class Provenance(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if SOURCE.resolve() != SOURCE or not SOURCE.is_file():
            raise ValueError("unexpected grader path")
        cls.grade = isolated_grader()

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()

    def test_matching_log_fields_do_not_identify_operator(self):
        start = "2026-01-01T00:00:00+00:00"
        challenge = "a" * 32
        ops = [
            dict(kind="session", source="skydive", challenge=challenge),
            dict(kind="command", cmd=dict(cmd_id="cmd-12345678")),
            dict(kind="end"),
        ]
        pkg = SimpleNamespace(rows={"t_wall_ns": [0, 1_000_000_000]})
        path = self.root / "claims.json"
        write(
            path,
            dict(
                format="skyarm-provenance-evidence",
                challenge=challenge,
                cmd_ids=["cmd-12345678"],
                start_utc=start,
                end_utc="2026-01-01T00:00:02+00:00",
                witness={"kind": "human"},
                system_verified=True,
                level=OLD,
            ),
        )
        for line in (None, "continuous30_v1"):
            with self.subTest(line=line):
                info = dict(register=dict(source="skydive", line=line), ops=ops, manifest=dict(start_utc=start))
                check = self.grade.check_evidence(path, info, pkg)
                self.assertEqual(check["level"], "none")
                self.assertIs(check.get("system_verified"), False)

    def report(self, track, plan=False, line=None):
        key = "plan_demo" if plan else "demo"
        entry = dict(source=track, split="dev", seed_sha256="x", n_normal=20, n_abnormal=10, line=line)
        if plan:
            entry["plan_id"] = key
        reg = self.root / "registry"
        reg.mkdir(exist_ok=True)
        digest = write(reg / f"{key}.json", entry)
        write(
            reg / "ledger.jsonl",
            dict(
                id=key,
                prev="0" * 64,
                source=track,
                split="dev",
                register_sha256=digest,
                kind="plan" if plan else "batch",
            ),
        )
        r = dict(
            track=track,
            split="dev",
            seed_sha256="x",
            batch_id=key,
            valid=True,
            partial=False,
            scored_track=True,
            provenance="STALE CLAIM",
            provenance_check={"level": "none"},
            limits=[],
            problems=[],
            items=[],
            counts=dict(normal_success=20, abnormal_quarantined=10, misdelivery=0, dangerous_collision_steps=0),
            denominators={"total": 30},
            physics_benchmark={"accepted": True},
            gate={"normal": "20/20", "abnormal": "10/10", "misdelivery": "0/30", "pass": True},
        )
        if plan:
            r.update(plan_sha256=digest, mode="segmented", segments={"0": {"provenance_check": {"level": "none"}}})
        else:
            r.update(
                register_sha256=digest, clock=dict(mode="continuous", paused_events=0, realtime_guard_tripped=False)
            )
            r["counts"].update(frames=0, frames_verified=0)
        return r

    def summary(self, r):
        p = self.root / "report.json"
        write(p, r)
        return self.grade.summarize([p], self.root / "registry")

    def test_retired_scores_and_window_only(self):
        for line in (None, "continuous30_v1"):
            r = self.report("skydive", line=line)
            for level in (OLD, WINDOW, "none"):
                with self.subTest(line=line, level=level):
                    r["provenance_check"] = {"level": level}
                    with self.assertRaises(ValueError):
                        self.summary(r)
                    text = self.grade.markdown(r)
                    self.assertNotIn("STALE CLAIM", text)
                    self.assertNotIn("关卡 通过", text)
                    self.assertNotIn("有效：是", text)

    def test_script_and_human_preserve_denominator(self):
        for track in ("script", "human"):
            r = self.report(track)
            self.assertEqual(self.summary(r)["denominator"], 30)
            if track == "script":
                self.assertIn("关卡 通过", self.grade.markdown(dict(r, gate_eligible=True)))
                self.assertNotIn("关卡 通过", self.grade.markdown(dict(r, gate_eligible=False)))
            for bad in ({"level": OLD}, {"level": WINDOW}, {"system_verified": True}, False, []):
                with self.subTest(track=track, bad=bad), self.assertRaises(ValueError):
                    self.summary(dict(r, provenance_check=bad))
            with self.assertRaises(ValueError):
                self.summary(dict(r, scored_track=False))
            r.update(valid=False, scored_track=False)
            r["gate"]["pass"] = False
            r["counts"].update(misdelivery=1, dangerous_collision_steps=3)
            result = self.summary(r)
            self.assertEqual(result["denominator"], 30)
            self.assertEqual((result["normal_success"], result["abnormal_quarantined"]), (0, 0))
            self.assertEqual((result["misdelivery"], result["dangerous_collision_steps"]), (1, 3))

    def test_human_registration_only_counts_physics(self):
        root = self.root
        for plan, line in ((False, None), (False, "continuous30_v1"), (True, None)):
            with self.subTest(plan=plan, line=line):
                self.root = root / f"{plan}-{line}"
                self.root.mkdir()
                r = self.report("human", plan=plan, line=line)
                r["gate_eligible"] = True
                text = self.grade.markdown(r)
                self.assertNotIn("关卡 通过", text)
                self.assertNotIn("STALE CLAIM", text)
                self.assertIn("未证实操作者", text)
                result = self.summary(r)
                self.assertIs(result["gate_eligible"], False)
                self.assertIn("未证实操作者", result["provenance"])
                self.assertEqual((result["normal_success"], result["abnormal_quarantined"]), (20, 10))
                self.assertEqual(result["denominator"], 30)

    def test_nested_legacy_plan(self):
        r = self.report("script", plan=True)
        self.assertEqual(self.summary(r)["denominator"], 30)
        for seg in (
            {"provenance_check": {"level": OLD}},
            {"track": "skydive"},
            {"source": "skydive"},
            {"level": OLD},
            {"provenance_check": {"system_verified": True}},
        ):
            with self.subTest(seg=seg):
                r["segments"]["0"] = seg
                with self.assertRaises(ValueError):
                    self.summary(r)
                self.assertNotIn("关卡 通过", self.grade.markdown(r))

    def test_both_grading_paths_require_scored_source(self):
        self.assertEqual(set(self.grade.SCORED), {"script", "human"})
        self.assertEqual(set(self.grade.GATE_TRACKS), {"script"})
        tree = ast.parse(SOURCE.read_text())
        main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "main")
        returns = [ast.unparse(n) for n in ast.walk(main) if isinstance(n, ast.Return)]
        self.assertEqual(returns.count("return 0 if r['valid'] else 1"), 2)
        self.assertIn("return int(r['level'] != 'window_consistent')", returns)
        for fn, guard in (("grade", "source in GATE_TRACKS"), ("grade_plan", "pl.get('source') in GATE_TRACKS")):
            body = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == fn)
            eligible = [
                ast.unparse(v)
                for n in ast.walk(body)
                if isinstance(n, ast.Dict)
                for k, v in zip(n.keys, n.values, strict=True)
                if isinstance(k, ast.Constant) and k.value == "gate_eligible"
            ]
            self.assertEqual(eligible, [guard])
            passes = [
                v
                for n in ast.walk(body)
                if isinstance(n, ast.Dict)
                for k, v in zip(n.keys, n.values, strict=True)
                if isinstance(k, ast.Constant) and k.value == "pass" and isinstance(v, ast.Call)
            ]
            self.assertEqual(len(passes), 1)
            expression = passes[0].args[0]
            self.assertIsInstance(expression.op, ast.And)
            self.assertIn(guard, [ast.unparse(n) for n in expression.values])
            self.assertTrue(
                any(
                    isinstance(n, ast.If)
                    and "'skydive'" in ast.unparse(n.test)
                    and any(ast.unparse(stmt) == "problems.append(DISABLED)" for stmt in n.body)
                    for n in body.body
                )
            )


if __name__ == "__main__":
    sys.addaudithook(deny_actions)
    unittest.main()
