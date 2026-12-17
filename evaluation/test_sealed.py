"""Synthetic ledgers and anonymous pipes. No sampling, plant, replay or window access."""

import os
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import sealed as s  # noqa: E402


class Seal(unittest.TestCase):
    def setUp(self):
        (HERE / "out").mkdir(exist_ok=True)
        tmp = tempfile.TemporaryDirectory(dir=HERE / "out")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.args = dict(
            source="script",
            line=s.grade.LINE,
            support=False,
            freeze_tag="c" * 40,
            prompt_sha256="a" * 64,
            dataset_dir=None,
            seed_ledger=None,
            layout_only=False,
        )

    def test_dev_separate(self):
        s.check_options(self.args)
        for key, v in (
            ("source", "skydive"),
            ("line", None),
            ("dataset_dir", "dev"),
            ("layout_only", True),
            ("seed_ledger", "alternate"),
            ("support", 1),
            ("freeze_tag", "HEAD"),
        ):
            with self.assertRaises(ValueError):
                s.check_options(self.args | {key: v})
        with self.assertRaises(ValueError):
            s.grade.register(b"{}", "skydive", "continuous", self.root, line=s.grade.LINE, sealed_inputs={})

    def test_crash_consumes_slot(self):
        slot = s.reserve(self.root, "c" * 40, "script", "a" * 64)
        self.assertEqual([p.name for p in slot.iterdir()], ["running.json"])
        with self.assertRaises(FileExistsError):
            s.reserve(self.root, "c" * 40, "script", "b" * 64)
        self.assertNotEqual(slot, s.reserve(self.root, "c" * 40, "skydive", "b" * 64))

    def pipe(self, raw, close=True):
        r, w = os.pipe()
        self.addCleanup(os.close, r)
        os.write(w, raw)
        if close:
            os.close(w)
        else:
            self.addCleanup(os.close, w)
        return r

    def test_receipt(self):
        row = b'{"a":0,"b":0,"c":0,"d":0,"e":0}\n'
        self.assertEqual(s.receipt(self.pipe(row), 1)["a"], 0)
        for raw in (b"", row[:-1], row + row, row.replace(b'"b"', b'"a"'), b"[]" + b"\n", b"x" * 4096):
            with self.assertRaises(ValueError):
                s.receipt(self.pipe(raw), 1)
        with self.assertRaises(TimeoutError):
            s.receipt(self.pipe(row, False), 0.01)

    def test_wrong_binding(self):
        batch = self.root / "line/batch"
        (batch / "telemetry").mkdir(parents=True)
        for name in ("batch.json", "ops.jsonl", "telemetry/manifest.json"):
            (batch / name).write_bytes(b"{}")
        plan = dict(batch_id="x", register_sha256="b" * 64)
        reply = dict(plan, batch_sha256=s.sha(b"{}"), ops_sha256=s.sha(b"{}"), manifest_sha256=s.sha(b"{}"))
        for key in reply:
            with self.assertRaises(ValueError):
                s.verify(self.root, plan, reply | {key: "bad"}, self.root, {})
        self.assertFalse((self.root / "private").exists())

    def test_no_link_or_overwrite(self):
        p = self.root / "a"
        s.write(p, b"x")
        with self.assertRaises(FileExistsError):
            s.write(p, b"y")
        link = self.root / "b"
        link.symlink_to(p)
        with self.assertRaises(ValueError):
            s.read(link)

    def test_slot_and_registry_chains(self):
        commit = "c" * 40
        slot = s.reserve(self.root / "ledger", commit, "script", "a" * 64)
        registry = self.root / "registry"
        raw = b"fixture truth"
        rec = dict(
            code=dict(commit=commit),
            batch_id="one",
            source="script",
            split="unseen",
            prompt_sha256="a" * 64,
            seed_sha256="e" * 64,
        )
        key = s.grade._ledgered(registry, registry / "one.json", rec, "batch")
        plan = dict(rec, register_sha256=key)
        s.write(slot / "registered.json", s.encoded(dict(batch_id="one", register_sha256=key)))
        path = slot / "seed.jsonl"
        binding = dict(source="script", frozen_commit=commit, seed_commitment="e" * 64)
        s.dataset.ledger_line(path, dict(binding, kind="unseen_seed"))
        s.dataset.ledger_line(path, dict(binding, kind="unseen_truth", truth_sha256=s.sha(raw)))
        s.check_slot(slot, plan, raw)
        s.check_registration(registry, commit, "script", key)
        with self.assertRaises(ValueError):
            s.check_registration(registry, commit, "script")
        s.grade._ledgered(registry, registry / "two.json", dict(rec, batch_id="two"), "batch")
        with self.assertRaises(ValueError):
            s.check_registration(registry, commit, "script", key)
        for file in (slot / "running.json", slot / "registered.json", path):
            before = file.read_bytes()
            file.write_bytes(before.replace(b"script", b"human").replace(b"one", b"two"))
            with self.assertRaises(ValueError):
                s.check_slot(slot, plan, raw)
            file.write_bytes(before)
        path.write_bytes(path.read_bytes().replace(b"0" * 64, b"1" * 64))
        with self.assertRaises(ValueError):
            s.check_slot(slot, plan, raw)

    def test_seal_requires_same_chain_and_complete_recording(self):
        batch = self.root / "line/batch"
        (batch / "telemetry").mkdir(parents=True)
        registry = self.root / "registry"
        names = [dict(name=f"p{i}") for i in range(30)]
        truth = dict(
            items=names,
            _path=b"fixture",
            station_input_sha256="d" * 64,
            seed_sha256="a" * 64,
            routes_sha256=s.sha(b"{}\n"),
        )
        code = dict(commit="c" * 40, dirty=False)
        common = dict(line=s.grade.LINE, source="script", support=False)
        rec = dict(
            common,
            batch_id="one",
            code=code,
            split="unseen",
            clock="continuous",
            order=[v["name"] for v in names],
            seed_sha256=truth["seed_sha256"],
            truth_sha256=s.sha(truth["_path"]),
            station_input_sha256=truth["station_input_sha256"],
            rules_sha256=s.sha(s.json.dumps(s.grade.RULES, sort_keys=True).encode()),
            routes_sha256=truth["routes_sha256"],
            registered_utc="2026-01-01",
        )
        key = s.grade._ledgered(registry, registry / "one.json", rec, "batch")
        plan = dict(rec, register_sha256=key)
        man = s.encoded(
            dict(
                complete=True,
                dt=0.002,
                clock="continuous",
                git=code,
                start_utc="2026-01-02",
                seed_sha256=truth["seed_sha256"],
            )
        )
        s.write(batch / "telemetry/manifest.json", man)
        events = [
            dict(kind="mode", data=dict(batch="start", register_sha256=key, session="challenge")),
            dict(kind="mode", data=dict(batch="end")),
        ]
        s.write(batch / "telemetry/events.jsonl", b"\n".join(map(s.encoded, events)))
        rows = [
            dict(
                common,
                kind="session",
                register_sha256=key,
                seed_sha256=truth["seed_sha256"],
                dt=0.002,
                challenge="challenge",
                routes={},
                prior_codes=[],
                parcels=names,
                sim_kwargs=dict(line=s.grade.LINE, support=False),
                identity=dict(git_commit=code["commit"], dirty_paths=[], purpose="frozen_candidate"),
            )
        ]
        rows.extend(dict(kind=k, item_seq=i) for i in range(1, 31) for k in ("item_start", "item_end"))
        rows.append(dict(kind="end", step=100, manifest_sha256=s.sha(man), reason="complete"))
        lines = []
        for row in rows:
            lines.append(s.encoded(dict(row, prev=s.sha(lines[-1]) if lines else "0" * 64)) + b"\n")
        ops = b"".join(lines)
        s.write(batch / "ops.jsonl", ops)
        ident = dict(batch_id="one", register_sha256=key, ops_sha256=s.sha(ops))
        session = dict(
            common, **ident, session_sha256=s.sha(b"challenge"), operator_exit=0, opened=30, end_reason="complete"
        )
        s.write(self.root / "session.json", s.encoded(session))
        summary = dict(
            common,
            ops_sha256=s.sha(ops),
            telemetry_manifest_sha256=s.sha(man),
            items=30,
            valid=True,
            steps=100,
            ops_lines=len(rows),
            end_reason="complete",
        )
        s.write(batch / "batch.json", s.encoded(summary))
        reply = dict(ident, manifest_sha256=s.sha(man), batch_sha256=s.sha(s.encoded(summary)))
        self.assertEqual(s.verify(self.root, plan, reply, registry, truth), batch)
        for change in (dict(valid=False), dict(items=29), dict(end_reason="abort"), dict(support=True)):
            raw = s.encoded(summary | change)
            (batch / "batch.json").write_bytes(raw)
            with self.assertRaises(ValueError):
                s.verify(self.root, plan, dict(reply, batch_sha256=s.sha(raw)), registry, truth)
        (batch / "batch.json").write_bytes(s.encoded(summary))
        (registry / "ledger.jsonl").write_bytes(b"")
        with self.assertRaises(ValueError):
            s.verify(self.root, plan, reply, registry, truth)
