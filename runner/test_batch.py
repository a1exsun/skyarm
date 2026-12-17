"""Development schedule, tamper tests and opt-in serial gateway integration."""

import argparse
import copy
import hashlib
import json
import os
import re
import subprocess
import sys
import tempfile
import time
import unittest
import urllib.error
import urllib.request
import zipfile
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))
import batch  # noqa: E402


class LoadConfig(unittest.TestCase):
    def test_display_continuity(self):
        samples = [dict(session=hashlib.sha256(b"challenge").hexdigest(), ms=i * 1000, frame=i + 1) for i in range(601)]
        self.assertEqual(batch.display_span(samples, "challenge"), 600)
        for bad in (samples[:-1], samples[:5] + samples[9:], samples[:3] + samples[2:], []):
            with self.assertRaises(ValueError):
                batch.display_span(bad, "challenge")
        with self.assertRaises(ValueError):
            batch.display_span(samples, "restarted")

    def test_stream_clock_and_reference(self):
        import numpy as np

        report = dict(
            ok=True,
            physics_benchmark="pass",
            reference_digest="synthetic",
            steps_replayed=3,
            summary=dict(first_step=0, last_step=3, steps=4, realtime_guard_tripped=False),
        )
        batch.OUT.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=batch.OUT) as temp:
            path = Path(temp)
            for i in range(2):
                steps = np.arange(2 * i, 2 * i + 2)
                np.savez(path / f"{i}.npz", t_wall_ns=steps * 2000000, t_sim=steps * 0.002)
            self.assertEqual(batch.load_clock(path, report, "synthetic", 3, False)["ratio"], 1)
            for bad in (
                dict(report, steps_replayed=1),
                dict(report, ok=False),
                dict(report, reference_digest="wrong"),
                dict(report, summary=dict(report["summary"], realtime_guard_tripped=True)),
            ):
                with self.assertRaises(ValueError):
                    batch.load_clock(path, bad, "synthetic", 3, False)
            with self.assertRaises(ValueError):
                batch.load_clock(path, report, "synthetic", 3, True)
            np.savez(path / "1.npz", t_wall_ns=steps * 3000000, t_sim=steps * 0.002)
            with self.assertRaises(ValueError):
                batch.load_clock(path, report, "synthetic", 3, False)


class SealedConfig(unittest.TestCase):
    """Synthetic envelopes only. Never call the assessor or generate a seed."""

    def setUp(self):
        self.commit = "a" * 40
        self.plan = dict(
            split="unseen",
            source="script",
            clock="continuous",
            line=batch.LINE,
            replicate=None,
            code=dict(commit=self.commit, dirty=False),
            order=["box"],
            batch_id="synthetic",
            register_sha256="b" * 64,
            seed_sha256="c" * 64,
            truth_sha256="d" * 64,
            faults_sha256=hashlib.sha256(b'{"box":{"kind":"air_cut","rise_m":0.1}}').hexdigest(),
        )
        self.ticket = dict(
            batch_id="synthetic", register_sha256="b" * 64, faults={"box": dict(kind="air_cut", rise_m=0.1)}
        )

    def test_one_line_only(self):
        def receive(payload):
            r, w = os.pipe()
            with os.fdopen(r, "rb") as stream:
                with os.fdopen(w, "wb") as sender:
                    sender.write(payload)
                return batch.receive_ticket(stream, timeout=1)

        line = json.dumps(self.ticket).encode() + b"\n"
        self.assertEqual(receive(line), self.ticket)
        for bad in (line + line, b"{}", b"", b"{bad}\n", json.dumps(dict(self.ticket, truth={})).encode() + b"\n"):
            with self.assertRaises((EOFError, ValueError)):
                receive(bad)
        r, w = os.pipe()
        with os.fdopen(r, "rb") as stream, os.fdopen(w, "wb") as sender:
            sender.write(b"{")
            sender.flush()
            with self.assertRaises(TimeoutError):
                batch.receive_ticket(stream, timeout=0.01)

    def test_wrong_registration_or_private_fields(self):
        batch.validate_ticket(self.plan, self.ticket, self.commit)
        for change in (
            dict(split="dev"),
            dict(source="human"),
            dict(line=None),
            dict(replicate=0),
            dict(code=dict(commit=self.commit, dirty=True)),
            dict(batch_id="other"),
            dict(register_sha256="0" * 64),
        ):
            with self.assertRaises(ValueError):
                batch.validate_ticket(dict(self.plan, **change), self.ticket, self.commit)
        for faults in ({}, {"box": {"truth": {}}}, {"other": {"kind": "air_cut", "rise_m": 0.1}}, []):
            with self.assertRaises(ValueError):
                batch.validate_ticket(self.plan, dict(self.ticket, faults=faults), self.commit)

    def test_split_cannot_fall_back(self):
        args = argparse.Namespace(
            mode="run", freeze=self.commit, line=batch.LINE, source="script", window=False, prompt=None
        )
        with mock.patch.object(batch.subprocess, "Popen", side_effect=AssertionError) as spawn:
            with self.assertRaises(ValueError):
                batch.prepare(Path("unused"), args, None)
            for change in (
                dict(mode="series"),
                dict(line=None),
                dict(window=True),
                dict(freeze=None),
                dict(source="skydive"),
                dict(prompt=Path("unused")),
            ):
                with self.assertRaises(ValueError):
                    batch.sealed_run(Path("unused"), argparse.Namespace(**{**vars(args), **change}))
            spawn.assert_not_called()

    def test_seal_binds_files_and_registration(self):
        batch.OUT.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=batch.OUT) as folder:
            root = Path(folder)
            plant = root / "line/batch"
            (plant / "telemetry").mkdir(parents=True)
            manifest = plant / "telemetry/manifest.json"
            ops = plant / "ops.jsonl"
            manifest.write_bytes(b"{}")
            ops.write_bytes(b"synthetic")
            batch.write(
                plant / "batch.json",
                dict(ops_sha256=batch.digest(ops), telemetry_manifest_sha256=batch.digest(manifest)),
            )
            batch.write(
                root / "session.json",
                dict(batch_id="synthetic", register_sha256="b" * 64, ops_sha256=batch.digest(ops)),
            )
            seal = batch.seal_receipt(root, self.plan)
            self.assertEqual(
                set(seal), {"batch_id", "register_sha256", "batch_sha256", "ops_sha256", "manifest_sha256"}
            )
            with self.assertRaises(ValueError):
                batch.seal_receipt(root, dict(self.plan, batch_id="other"))
            for path in (manifest, ops):
                original = path.read_bytes()
                path.write_bytes(b"tampered")
                with self.assertRaises(ValueError):
                    batch.seal_receipt(root, self.plan)
                path.write_bytes(original)

    def test_synthetic_handshake_and_input_tamper(self):
        args = argparse.Namespace(
            mode="run",
            freeze=self.commit,
            line=batch.LINE,
            source="script",
            window=False,
            prompt=None,
            support=False,
            port=18791,
        )
        batch.OUT.mkdir(exist_ok=True)
        for tamper in (False, True):
            with self.subTest(tamper=tamper), tempfile.TemporaryDirectory(dir=batch.OUT) as folder:
                root = Path(folder)
                run = root / "trial"
                src = run / "prepared"
                src.mkdir(parents=True)
                (root / "registry").mkdir()
                names = ["box"] + [f"synthetic{i}" for i in range(29)]
                boxes = [
                    dict(name=n, size=[0.2, 0.15, 0.1], yaw=0, pos=[-0.67 - i * 0.3, 0, 0.8001])
                    for i, n in enumerate(names)
                ]
                batch.write(src / "input.json", dict(parcels=boxes))
                batch.write(src / "routes.json", {})
                plan = dict(
                    self.plan,
                    order=names,
                    prompt_sha256=batch.digest(batch.BASELINE),
                    input_sha256=batch.digest(src / "input.json"),
                    routes_sha256=batch.digest(src / "routes.json"),
                    reference_digest="e" * 64,
                )
                del plan["register_sha256"]
                reg = root / "registry/synthetic.json"
                batch.write(reg, plan)
                plan["register_sha256"] = batch.digest(reg)
                batch.write(src / "plan.json", plan)
                if tamper:
                    with (src / "input.json").open("ab") as file:
                        file.write(b" ")
                incoming, send = os.pipe()
                response, outgoing = os.pipe()
                proc = mock.Mock()
                proc.poll.return_value = None
                proc.wait.return_value = 0
                proc.stdout = os.fdopen(incoming, "rb", buffering=0)
                proc.stdin = os.fdopen(outgoing, "wb", buffering=0)
                with os.fdopen(send, "wb") as sender:
                    sender.write(json.dumps(dict(self.ticket, register_sha256=batch.digest(reg))).encode() + b"\n")

                def station(path, record, options, locked, faults, *, assessor, expected=proc):
                    self.assertIs(assessor, expected)
                    self.assertEqual(self.ticket["faults"], faults)
                    self.assertFalse(any(p.name in ("faults.json", "truth.json") for p in path.rglob("*")))
                    plant = path / "line/batch"
                    (plant / "telemetry").mkdir(parents=True)
                    (plant / "ops.jsonl").write_bytes(b"synthetic")
                    batch.write(plant / "telemetry/manifest.json", {})
                    ops = batch.digest(plant / "ops.jsonl")
                    batch.write(
                        plant / "batch.json",
                        dict(ops_sha256=ops, telemetry_manifest_sha256=batch.digest(plant / "telemetry/manifest.json")),
                    )
                    batch.write(
                        path / "session.json",
                        dict(batch_id="synthetic", register_sha256=record["register_sha256"], ops_sha256=ops),
                    )
                    (path / "grade").mkdir()
                    batch.write(path / "grade/report.json", dict(batch_id="synthetic"))
                    return True

                with (
                    os.fdopen(response, "rb") as received,
                    mock.patch.object(batch, "OUT", root),
                    mock.patch.object(batch, "frozen"),
                    mock.patch.object(batch, "check_reference"),
                    mock.patch.object(batch, "continuous", side_effect=station) as launch,
                    mock.patch.object(batch.subprocess, "Popen", return_value=proc) as spawn,
                ):
                    if tamper:
                        with self.assertRaisesRegex(ValueError, "inconsistent sealed inputs"):
                            batch.sealed_run(run, args)
                        launch.assert_not_called()
                        self.assertEqual(received.read(), b"")
                        self.assertTrue(batch.read(run / "failure.json")["failed"])
                    else:
                        self.assertEqual(batch.sealed_run(run, args), 0)
                        launch.assert_called_once()
                        self.assertEqual(json.loads(received.read()), batch.read(run / "seal.json"))
                    spawn.assert_called_once()
                    cmd = spawn.call_args.args[0]
                    self.assertIn("--sealed-stdin", cmd)
                    self.assertFalse({"--dataset", "--seed-ledger", "--layout-only"}.intersection(cmd))


class ContinuousConfig(unittest.TestCase):
    def setUp(self):
        batch.OUT.mkdir(exist_ok=True)
        temp = tempfile.TemporaryDirectory(dir=batch.OUT)
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.names = [f"box{i}" for i in range(30)]
        self.parcels = [
            dict(name=name, size=[0.35, 0.25, 0.2], yaw=0, pos=[-0.745 - 0.45 * i, 0, 0.8501])
            for i, name in enumerate(self.names)
        ]
        self.plan = dict(line=batch.LINE, order=self.names, split="dev", register_sha256="a" * 64, seed_sha256="b" * 64)
        self.args = argparse.Namespace(
            line=batch.LINE, source="script", freeze=None, support=False, port=18791, prompt=None
        )

    def test_geometry_and_order(self):
        probe = batch.capacity(self.parcels, placed=True)
        self.assertLess(probe["worst_infeed_m"], 16)
        self.assertLess(probe["indexed_outlet_m"], 18)
        self.parcels[-1]["pos"][0] += 0.001
        with self.assertRaises(ValueError):
            batch.capacity(self.parcels, placed=True)
        for names in (self.names[:-1], self.names[::-1], self.names[:1] * 30):
            with self.assertRaises(ValueError):
                batch.check_order(self.plan, names, batch.LINE)
        for change in (dict(segments=[]), dict(line=None), dict(segment=0), dict(items=self.names)):
            with self.assertRaises(ValueError):
                batch.check_order(dict(self.plan, **change), self.names, batch.LINE)
        with self.assertRaises(ValueError):
            batch.check_order(self.plan, self.names)

    def test_one_fresh_request(self):
        src = self.root / "prepared"
        src.mkdir()
        (self.root / "data").mkdir()
        batch.write(src / "input.json", dict(parcels=self.parcels))
        batch.write(self.root / "data/routes.json", {})
        with mock.patch.object(batch, "launch", side_effect=TimeoutError) as launch:
            with self.assertRaises(TimeoutError):
                batch.continuous(self.root, self.plan, self.args, {}, {})
            launch.assert_called_once()
            folder, req, script = launch.call_args.args
            self.assertTrue(script)
            self.assertEqual(folder, self.root / "line")
            self.assertEqual((req["names"], req["line"], req["timeout"]), (self.names, batch.LINE, 5400))
            self.assertEqual((req["seen"], req["prior_codes"], req["support"]), ([], [], False))
            self.assertNotIn("truth", json.dumps(req))

    def test_reserve_all_remaining(self):
        with mock.patch.object(batch.shutil, "disk_usage", return_value=argparse.Namespace(free=111 * 2**30)):
            with self.assertRaises(OSError):
                batch.preflight(self.root, 5)
        self.assertEqual(batch.read(self.root / "space.json")["required_gib"], 261)
        self.assertEqual(batch.storage(1)["required_gib"], 65)

    def test_size_uses_zip_directory(self):
        steps = self.root / "telemetry/steps"
        steps.mkdir(parents=True)
        summary = dict(steps=2, wall_s=0.004, t_sim=0.004)
        with self.assertRaises(ValueError):
            batch.capture_size(self.root, summary)
        file = steps / "00000.npz"
        with zipfile.ZipFile(file, "x", compression=zipfile.ZIP_DEFLATED) as archive:
            archive.writestr("synthetic.npy", bytes(4096))
        with mock.patch.object(zipfile.ZipFile, "read", side_effect=AssertionError):
            result = batch.capture_size(self.root, summary)
        self.assertEqual(result["uncompressed_npy_bytes"], 4096)
        self.assertEqual(result["compressed_npz_bytes"], file.stat().st_size)
        self.assertGreater(result["compression_ratio"], 1)

    def test_no_retry_or_missing_denominator(self):
        def attempt(folder, options):
            (folder / "grade").mkdir()
            batch.write(folder / "grade/report.json", {})
            return int(options.replicate == 2)

        with mock.patch.object(batch, "execute", side_effect=attempt) as run:
            self.assertEqual(batch.series(self.root, self.args), 1)
            self.assertEqual([call.args[1].replicate for call in run.call_args_list], list(range(5)))
        result = batch.read(self.root / "attempts.json")
        self.assertEqual(result["total"], 150)
        self.assertEqual([r["exit"] for r in result["attempts"]], [0, 0, 1, 0, 0])

    def test_abort_preserves_unstarted(self):
        with mock.patch.object(batch, "execute", side_effect=OSError), self.assertRaises(OSError):
            batch.series(self.root, self.args)
        rows = batch.read(self.root / "attempts.json")["attempts"]
        self.assertEqual([r["state"] for r in rows], ["aborted"] + ["not_started"] * 4)

    def test_changed_series_prompt_stops_next_attempt(self):
        self.args.prompt = self.root / "script-input"
        self.args.prompt.write_text("original")

        def change(folder, options):
            options.prompt.write_text("changed")
            return 0

        with mock.patch.object(batch, "execute", side_effect=change) as call, self.assertRaises(ValueError):
            batch.series(self.root, self.args)
        call.assert_called_once()
        self.assertEqual(len(set(batch.read(self.root / "schedule.json")["seed_sha256"])), 5)
        self.assertEqual(batch.read(self.root / "dev-0/attempt.json")["state"], "aborted")


class SupportConfig(unittest.TestCase):
    def setUp(self):
        self.group = dict(index=0, register_sha256="a" * 64, names=["p"])
        self.plain = dict(segments=[self.group], seed_sha256="b" * 64)
        self.config = dict(
            support=True,
            support_rules=dict(
                model="support_stage/v2",
                spread_m=[0.0, 0.051],
                spread_force_n=40,
                spread_tolerance_m=0.0004,
                thin_m=0.026,
            ),
            support_audit_sha256=batch.digest(batch.ROOT / "evaluation/support_audit.py"),
        )
        self.supported = dict(self.plain, **self.config)

    def test_registration_and_legacy_control(self):
        batch.check_support(self.plain, False, {})
        batch.check_support(self.supported, True, self.config)
        for record in (
            {},
            dict(self.config, support=False),
            dict(self.config, support=1),
            dict(self.config, support_audit_sha256="0" * 64),
        ):
            with self.subTest(record=record), self.assertRaises(ValueError):
                batch.check_support(self.supported, True, record)
        with self.assertRaises(ValueError):
            batch.check_support(self.plain, False, self.config)
        for bad in (True, 1, 0, "true", None):
            with self.assertRaises(ValueError):
                batch.check_support(dict(self.plain, support=bad), False)
        with self.assertRaises(ValueError):
            batch.check_support(dict(self.plain, segments=[dict(self.group, support=True)]), False)

    def test_fixed_forks_or_mutated_limits(self):
        for key, value in (
            ("model", "support_stage/v1"),
            ("spread_m", [0, 0.05]),
            ("spread_force_n", 41),
            ("spread_tolerance_m", 0.001),
            ("thin_m", 0.025),
        ):
            changed = copy.deepcopy(self.supported)
            changed["support_rules"][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                batch.check_support(changed, True, changed)

    def test_session_and_handoff(self):
        session = dict(support=True, sim_kwargs=dict(support=True))
        batch.check_station_support(session, {"support": True}, True)
        batch.check_station_support({}, {}, False)
        for bad in (False, 1, None):
            with self.assertRaises(ValueError):
                batch.check_station_support(dict(session, sim_kwargs=dict(support=bad)), {"support": True}, True)
            with self.assertRaises(ValueError):
                batch.check_station_support(session, {"support": bad}, True)

    def test_reference_swap(self):
        with mock.patch.object(batch.subprocess, "check_output", return_value="1" * 64 + "\n") as cli:
            folder = Path("prepared/00/reference")
            batch.check_reference(folder, "1" * 64)
            self.assertEqual(cli.call_args.args[0][-2:], ["digest", folder])
            with self.assertRaises(ValueError):
                batch.check_reference(folder, "2" * 64)
            with self.assertRaises(ValueError):
                batch.check_reference(folder, "short")

    def test_faults_cannot_choose_hardware(self):
        class Captured(Exception):
            pass

        run = Path("unused")
        for enabled, plan in ((False, self.plain), (True, self.supported)):
            args = argparse.Namespace(mode="run", support=enabled, source="script", port=18791, freeze=None)
            for payload in (b"{}", b'{"p":{"kind":"air_cut"}}', b'{"p":{"kind":"leak"}}'):
                private = {run / "prepared/00/faults.json": payload}
                with (
                    mock.patch.object(batch, "launch", side_effect=Captured) as launch,
                    mock.patch.object(batch, "read", return_value={}),
                    mock.patch.object(batch.shutil, "disk_usage") as usage,
                ):
                    usage.return_value.free = 30 * 1024**3
                    with self.assertRaises(Captured):
                        batch.segments(run, plan, args, {}, private, [], None)
                    self.assertIs(launch.call_args.args[1]["support"], enabled)


class CodeHistory(unittest.TestCase):
    @staticmethod
    def scans(item, frame, texts):
        key = dict(item_seq=item, frame_id=frame)
        return [dict(kind="decode", texts=texts, **key), dict(kind="scan_public", **key)]

    def test_publication_belongs_to_one_open_item(self):
        events = [
            dict(kind="item_start", item_seq=1),
            *self.scans(1, 1, ["B", "A", "A", "", None, 5]),
            *self.scans(1, 2, ["A"]),
            self.scans(1, 3, ["unpublished"])[0],
            self.scans(1, 4, [])[1],
            self.scans(1, 4, ["not yet decoded"])[0],
            dict(kind="item_end", item_seq=1),
            *self.scans(1, 5, ["after close"]),
            dict(kind="item_start", item_seq=2),
            *self.scans(1, 6, ["late"]),
            self.scans(2, 3, [])[1],
            *self.scans(2, 7, ["A"]),
            dict(kind="item_end", item_seq=2),
        ]
        self.assertEqual(batch.published_codes(events), {1: ["A", "B"], 2: ["A"]})
        with self.assertRaisesRegex(ValueError, "unclosed"):
            batch.published_codes(events[:-1])

    @staticmethod
    def write_events(folder, events):
        prev = "0" * 64
        with (folder / "ops.jsonl").open("xb") as log:
            for i, e in enumerate(events):
                line = (json.dumps(dict(e, seq=i, prev=prev)) + "\n").encode()
                log.write(line)
                prev = hashlib.sha256(line).hexdigest()

    def test_fresh_process_replay_and_cache_poisoning(self):
        batch.OUT.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=batch.OUT) as tmp:
            run = Path(tmp)
            plan = {
                "segments": [dict(index=i, register_sha256=f"reg-{i}", names=[str(i)]) for i in range(2)],
                "seed_sha256": "seed",
            }
            private = {}
            (run / "data").mkdir()
            batch.write(run / "data/routes.json", {"UNSEEN": "D"})
            for i in range(2):
                private[run / "prepared" / f"{i:02d}" / "faults.json"] = b"{}"
            rows = []

            def fake_launch(folder, req, script, window):
                i = len(rows)
                self.assertEqual(req["prior_codes"], ["A", "Z"] if i else [])
                self.assertEqual(req["seen"], ["first-command"] if i else [])
                out = folder / "batch"
                out.mkdir(parents=True)
                session = dict(
                    kind="session",
                    source="script",
                    challenge=str(i),
                    register_sha256=f"reg-{i}",
                    seed_sha256="seed",
                    dt=0.002,
                    parcels=[dict(name=str(i))],
                    prior_codes=req["prior_codes"],
                    sim_kwargs={"support": req["support"]},
                )
                self.write_events(
                    out,
                    [
                        session,
                        dict(kind="command", cmd={"cmd_id": "first-command" if not i else "next"}),
                        dict(kind="item_start", item_seq=1),
                        *self.scans(1, 1, ["A", "Z"] if i == 0 else ["A", "B"]),
                        dict(kind="item_end", item_seq=1),
                        dict(kind="end"),
                    ],
                )
                batch.write(
                    out / "batch.json", dict(ops_sha256=batch.digest(out / "ops.jsonl"), items=1, end_reason="complete")
                )
                return 0

            args = argparse.Namespace(mode="run", source="script", freeze=None, port=18791, support=False)
            with (
                mock.patch.object(batch, "launch", side_effect=fake_launch),
                mock.patch.object(batch.shutil, "disk_usage") as usage,
            ):
                usage.return_value.free = 30 * 1024**3
                batch.segments(run, plan, args, {}, private, rows, None)
            batch.write(run / "prior_codes.json", ["forged"])
            batch.write(run / "plan.json", plan)
            batch.write(run / "segments.json", dict(segments=rows))
            cmd = """import sys
from pathlib import Path
sys.path.insert(0,sys.argv[1])
import batch
run=Path(sys.argv[2])
print(batch.replay_codes(run,batch.read(run/'plan.json'),batch.read(run/'segments.json')['segments']))
"""
            result = subprocess.check_output(
                [sys.executable, "-IB", "-c", cmd, str(batch.ROOT / "runner"), str(run)], text=True
            )
            self.assertEqual(result.strip(), "['A', 'B', 'Z']")
            self.assertEqual(batch.replay_codes(run, plan, []), [])
            with self.assertRaises(ValueError):
                batch.replay_codes(run, plan, rows[::-1])
            foreign = copy.deepcopy(plan)
            foreign["segments"][0]["register_sha256"] = "other"
            with self.assertRaises(ValueError):
                batch.replay_codes(run, foreign, rows)
            # Even recomputing every hash in segment two cannot justify a fabricated incoming history.
            path = run / "01" / "batch" / "ops.jsonl"
            events = [json.loads(line) for line in path.read_bytes().splitlines()]
            events[0]["prior_codes"] = ["forged"]
            path.unlink()
            self.write_events(path.parent, events)
            rows[1]["ops_sha256"] = batch.digest(path)
            with self.assertRaisesRegex(ValueError, "inconsistent prior"):
                batch.replay_codes(run, plan, rows)


class WindowTests(unittest.TestCase):
    def test_single_pipe_and_hold(self):
        with mock.patch.object(batch.subprocess, "Popen") as popen, mock.patch.object(batch.time, "sleep") as sleep:
            child = popen.return_value
            child.poll.return_value = None
            child.wait.return_value = 0
            window = batch.Window(18791, 7)
            for _ in range(10):
                window.ready()
            popen.assert_called_once_with(
                ["/usr/bin/swift", batch.ROOT / "cockpit/window.swift", "18791", "--segments"],
                cwd=batch.ROOT,
                stdin=subprocess.PIPE,
                start_new_session=True,
            )
            child.stdin.close.assert_not_called()
            window.close(True)
            sleep.assert_called_once_with(7)
            child.stdin.close.assert_called_once()
            child.wait.assert_called_once_with(timeout=10)

    def test_failed_window(self):
        with mock.patch.object(batch.subprocess, "Popen") as popen, mock.patch.object(batch.time, "sleep") as sleep:
            child = popen.return_value
            child.poll.return_value = None
            child.wait.side_effect = [subprocess.TimeoutExpired("swift", 10), subprocess.TimeoutExpired("swift", 3), -9]
            window = batch.Window(18791, 7)
            window.ready()
            with self.assertRaisesRegex(RuntimeError, "cleanup timed out"):
                window.close(False)
            sleep.assert_not_called()
            child.stdin.close.assert_called_once()
            child.terminate.assert_called_once()
            child.kill.assert_called_once()
            self.assertEqual(child.wait.call_count, 3)


class Schedule(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        out = subprocess.check_output(batch.command("runner/batch.py", "layout"), text=True)
        cls.run_dir = Path(out.splitlines()[0])
        cls.plan = batch.read(cls.run_dir / "prepared/plan.json")

    def test_layout(self):
        names = []
        faults = {}
        for group in self.plan["segments"]:
            folder = self.run_dir / "prepared" / f"{group['index']:02d}"
            front = 0.10
            for parcel in batch.read(folder / "input.json")["parcels"]:
                x, y, z = parcel["pos"]
                half = parcel["size"][0] / 2
                self.assertGreaterEqual(x - half, -1.9)
                self.assertLess(x + half, front)
                self.assertEqual(y, 0)
                self.assertAlmostEqual(z, 0.7501 + parcel["size"][2] / 2)
                front = x - half
                names.append(parcel["name"])
            spec = batch.read(folder / "faults.json")
            self.assertTrue(spec.keys() <= set(group["names"]))
            faults.update(spec)
        self.assertEqual(names, self.plan["order"])
        self.assertLess(len(self.plan["segments"]), 30)
        self.assertCountEqual([v["kind"] for v in faults.values()], ["air_cut", "leak"])
        items = batch.read(self.run_dir / "data/truth/truth.json")["items"]
        self.assertEqual(faults, {i["name"]: i["fault"] for i in items if "fault" in i})
        self.assertEqual(len({i["kind"] for i in items if i["category"] == "abnormal" and "fault" not in i}), 8)

    def test_invalid(self):
        for case in ("duplicate", "partial", "swap", "oversize", "missing", "replay", "index", "substitute"):
            plan = copy.deepcopy(self.plan)
            groups = plan["segments"]
            names = groups[0]["names"]
            match case:
                case "duplicate":
                    names[0] = names[1]
                case "partial":
                    del groups[2:]
                case "swap":
                    names.reverse()
                case "oversize":
                    names.extend(groups.pop(1)["names"])
                case "missing":
                    names.pop()
                case "replay":
                    groups.append(groups[-1])
                case "index":
                    groups[1]["index"] = 0
                case "substitute":
                    names[0] = "foreign"
            with self.subTest(case=case), self.assertRaises(ValueError):
                batch.check_order(plan, self.plan["order"])


def wait_for(fn, limit=4):
    deadline = time.monotonic() + limit
    while time.monotonic() < deadline:
        if value := fn():
            return value
        time.sleep(0.05)
    raise TimeoutError("gateway condition")


def api(url, token, cmd=None):
    req = urllib.request.Request(
        url + ("api/cmd" if cmd else "api/state"),
        data=json.dumps(cmd).encode() if cmd else None,
        headers={"X-Cockpit-Session": token, "Content-Type": "application/json"},
    )
    with urllib.request.urlopen(req, timeout=2) as response:
        return json.load(response)


@unittest.skipUnless(os.environ.get("SKYARM_RUN_SIM") == "1", "opt-in development smoke")
class Live(unittest.TestCase):
    def test_pneumatics(self):
        # Unregistered development fixtures, never a subset selected for scoring.
        out = subprocess.check_output(batch.command("runner/batch.py", "layout"), text=True)
        run = Path(out.splitlines()[0])
        fired = []
        for path in sorted((run / "prepared").glob("*/faults.json")):
            for name, fault in batch.read(path).items():
                parcels = batch.read(path.parent / "input.json")["parcels"]
                p = next(x for x in parcels if x["name"] == name)
                p["pos"][0] = -0.57 - p["size"][0] / 2
                spec = run / (name + ".json")
                batch.write(spec, {"parcels": [p]})
                request = dict(
                    input=str(spec),
                    names=[name],
                    faults={name: fault},
                    source="fixture",
                    routes=batch.read(run / "data/routes.json"),
                    port=18791,
                    timeout=14,
                    register_sha256=None,
                    seed_sha256=None,
                    seen=[],
                    prior_codes=[],
                    support=False,
                    line=None,
                )
                batch.launch(run / name, request, True)
                fired.extend(e["kind"] for e in batch.read(run / name / "plant.json") if "kind" in e)
        self.assertCountEqual(fired, ["air_cut", "leak"])

    def test_handoff(self):
        with subprocess.Popen(batch.command("runner/batch.py", "smoke"), stdout=subprocess.PIPE, text=True) as child:
            run = Path(child.stdout.readline().strip())
            old = None
            for i in range(2):
                ready = run / f"{i:02d}" / "ready"
                wait_for(lambda ready=ready: child.poll() is not None or ready.exists() and ready.stat().st_size, 60)
                self.assertIsNone(child.poll(), str(run))
                self.assertFalse((run / "data/truth/truth.json").exists())
                self.assertFalse(any((run / "prepared").glob("*/faults.json")))
                url = ready.read_text()
                self.assertEqual(url, "http://127.0.0.1:18791/")
                with urllib.request.urlopen(url, timeout=2) as page:
                    token = re.search(r'name="cockpit-session" content="([a-f0-9]{32})"', page.read().decode())[1]
                obs = wait_for(lambda url=url, token=token: state_with_frame(url, token))
                self.assertFalse({"expected", "score", "fault", "truth", "parcels"} & obs.keys())
                cmd = dict(
                    v=1,
                    session=token,
                    cmd_id="stop-0001",
                    item_seq=obs["item_seq"],
                    frame_id=obs["frame_id"],
                    client_ms=0,
                    skill="estop",
                    args={},
                )
                if old:
                    self.assertNotEqual(token, old)
                    with self.assertRaises(urllib.error.HTTPError) as err:
                        api(url, old, cmd)
                    self.assertEqual(err.exception.code, 403)
                    self.assertEqual(api(url, token, dict(cmd, session=old))["reason"], "bad_session")
                    self.assertEqual(api(url, token, cmd)["reason"], "duplicate")
                    self.assertFalse(api(url, token)["estop"])
                else:
                    self.assertEqual(api(url, token, cmd)["status"], "done")
                    wait_for(lambda url=url, token=token: api(url, token)["estop"])
                    obs = wait_for(lambda url=url, token=token: state_with_frame(url, token))
                    reset = dict(cmd, skill="reset", cmd_id="reset-001", frame_id=obs["frame_id"])
                    self.assertEqual(api(url, token, reset)["status"], "queued")
                    wait_for(lambda url=url, token=token: not api(url, token)["estop"])
                    self.assertEqual(api(url, token, dict(reset, cmd_id="reset-002"))["status"], "rejected")
                old = token
            self.assertEqual(child.wait(timeout=60), 0)
            rows = batch.read(run / "segments.json")["segments"]
            self.assertEqual([r["end_reason"] for r in rows], ["batch_timeout"] * 2)
            self.assertLess(rows[0]["end_ns"], rows[1]["start_ns"])
            self.assertFalse((run / "grade").exists())
            # Independent evaluator must reject a partial submission, even with real references.
            result = subprocess.run(
                batch.command(
                    "evaluation/grade.py",
                    "grade-plan",
                    run / "segments.json",
                    "--truth",
                    run / "data/truth/truth.json",
                    "--registry",
                    run / "registry",
                    "--out",
                    run / "negative",
                ),
                cwd=run,
            )
            self.assertEqual(result.returncode, 1)
            report = batch.read(run / "negative/report.json")
            self.assertFalse(report["valid"])
            self.assertEqual(len(report["items"]), 30)
            self.assertTrue(any("missing" in p for p in report["problems"]))


def state_with_frame(url, token):
    state = api(url, token)
    return state if state["frame_id"] else None


if __name__ == "__main__":
    unittest.main()
