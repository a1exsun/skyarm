"""Mutation tests use strings, never live apps, system logs or captures."""

import ast
import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_boundaries as checks  # noqa: E402


class CellSources(unittest.TestCase):
    def test_station_archive_covers_dependencies(self):
        import policy_lint as policy

        # Read the source declaration as data. Do not import the station or open a port.
        for entry, variable, roots in (
            (policy.STATION, "SOURCES", (policy.STATION, policy.CLIENT)),
            (policy.INTERACTIVE, "FILES", (policy.INTERACTIVE,)),
            (policy.SUPERVISOR, "SOURCES", (policy.SESSION,)),
        ):
            tree = ast.parse((checks.ROOT / entry).read_text())
            (manifest,) = [
                n.value for n in tree.body if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == variable
            ]
            groups = ast.literal_eval(manifest.generators[0].iter.func.value)
            archive = [f"{folder}/{name}" for folder, names in groups.items() for name in names.split()]
            required = {"cockpit/nero.html", "cockpit/nero.css", "cockpit/nero.js"}
            pending = list(roots)
            while pending:
                name = pending.pop()
                if name not in required:
                    required.add(name)
                    pending.extend(policy.OFFLINE_IMPORTS.get(name, ()))
            self.assertCountEqual(archive, required)
            self.assertFalse(required - checks.EXPERIMENTS.keys())

    def test_only_reviewed_sources(self):
        cases = [
            ("cockpit/native/v4/HostV4.swift", "!admitted && prohibited && !active && !hasStation", "true"),
            ("cockpit/native/v4/HostV4.swift", "event.window === self", "true"),
            (
                "cockpit/native/v4/Backdrop.swift",
                'appendingPathComponent("Host-v4")',
                'appendingPathComponent("Host-v3")',
            ),
            ("cockpit/j02_gateway.py", "continuous is not True", "False"),
            ("cockpit/j02_gateway.py", "self.index_step != self.step", "False"),
            ("cockpit/j02_gateway.py", "self.step != self.next_capture + 3000", "False"),
            ("sim/nero_operator.py", "if not permit(", "if False and not permit("),
            ("runner/j02_station.py", "j02_gateway.digest(raw) not in (RULES, RULES_V2)", "False"),
            ("render/nero_raw.py", "read(file, PAPERS[index])", "pass"),
            ("cockpit/j02.js", "shown.intent_open === true", "true"),
            ("cockpit/j02.js", "t.actual_lane !== requestedLane", "false"),
            ("cockpit/j02.js", "s.renew_frame === s.intent_frame + 2", "true"),
            ("sim/feed_pair.py", "if moving and not ready", "if False"),
            ("sim/nero_handover_h04.py", "data.ctrl[:] = command", "data.ctrl[:] = other"),
            ("sim/feed_dock_trial.py", '("receive_C", "grade_C_0", "fixed_C")', '("receive_A",)'),
            ("sim/nero_printed_trial.py", "actual.geom_contype[paper].any()", "False"),
            ("sim/nero_printed.py", 'narrow["t"] != wide["t"]', "False"),
            ("sim/nero_printed.py", 'lane == "Q"', "True"),
            ("cockpit/j01_gateway.py", "len(codes) == 1", "True"),
            ("cockpit/j01_gateway.py", 'self.phase != "moving"', "False"),
            ("cockpit/j01_gateway.py", "digest(v) == PINS[k]", "True"),
            ("validation/pick.py", "len(np.unique(points, axis=0)) == 4", "True"),
            ("sim/feed_tail.py", "not seam or rack_empty", "False"),
            ("sim/feed_tail.py", "lane != self.lane", "False"),
            (
                "validation/pick.py",
                'digest(path / "report.json") == (PRINT_REPORTS if printed else J_REPORTS)[name]',
                "True",
            ),
            ("validation/pick.py", "not np.diff(ctrl, axis=0).any()", "True"),
            ("cockpit/j01.js", "t.actual_lane !== requestedLane", "false"),
            ("cockpit/j01.js", "shown.fresh === true", "true"),
            ("cockpit/j01.js", 'r.result === "done"', 'r.result === "queued"'),
            ("cockpit/j01.js", "r.request_ack === ack", "true"),
            ("sim/nero_integrated_score.py", "recorded != expected", "False"),
            ("sim/nero_integrated_trial.py", "idx.validate(reference)", "pass"),
            ("sim/nero_integrated_trial.py", "idx.permit(lane, enc, ranges, True, True)", "True"),
            ("sim/nero_integrated_trial.py", "model.geom_surfacevel[receivers, 0]", "model.geom_surfacevel[:, 0]"),
            ("sim/nero_integrated.py", "not np.isfinite(pose).all()", "False"),
            ("evaluation/click_audit.py", 'bound < number(native["edges"][0]["ns"])', "0 < bound"),
            ("evaluation/click_audit.py", 'release["release"] == "confirmed"', "True"),
            ("evaluation/click_audit.py", 'result["evidence"] == evidence', "True"),
            ("perception/f01_capture.py", "feed_transfer_trial.advance(cell, gate)", "receipts[k // 10]"),
            ("perception/f01_score.py", "len(support) >= len(expected)", "True"),
            ("perception/feed_read.py", 'wide["shot"] + 1', 'wide["shot"] + 2'),
            ("runner/nero_foreground.py", "allow_enable and not self.enabled", "True"),
            ("runner/nero_foreground.py", "stopped {self.release_token}", "stopped {self.enable_token}"),
            ("runner/nero_foreground.py", "and record == expected", "and True"),
            ("cockpit/native/Backdrop.swift", "guard state.prepare()", "guard true"),
            ("cockpit/native/Backdrop.swift", "binary.path == expected.path", "true"),
            ("cockpit/native/Backdrop.swift", "NSApp.yieldActivation(to: target)", "target.activate()"),
            ("cockpit/native/Host.swift", "!admitted, active, key, visible", "!admitted"),
            ("runner/nero_foreground.py", 'child.pid == self.diagnostics["host_pid"]', "True"),
            ("runner/nero_foreground.py", 'line == b"inactive"', "False"),
            ("runner/nero_supervisor.py", "read(binary, pin)", "pass"),
            ("cockpit/native/Backdrop.swift", "window.isKeyWindow", "true"),
            ("cockpit/native/Backdrop.swift", "!failed, !confirmed, count == 0", "true"),
            ("cockpit/native/Backdrop.swift", "frame == screen, closeVisible", "true"),
            ("cockpit/native/Backdrop.swift", "byte == Self.stop[count]", "true"),
            ("cockpit/native/Backdrop.swift", "NSApp.activate()", "other.activate()"),
            ("runner/nero_foreground.py", "self.background.kill()", "other.kill()"),
            ("runner/nero_foreground.py", 'and "terminate_requested_ns" not in self.diagnostics', "or True"),
            ("cockpit/native/Backdrop.swift", "info.st_mode & S_IFMT == S_IFIFO", "true"),
            ("runner/nero_supervisor.py", 'report["identity"] == "unverified"', "True"),
            ("runner/nero_supervisor.py", 'native["stopped"] is False', "True"),
            ("runner/nero_session.py", 'source="unverified"', 'source="human"'),
            ("cockpit/native/Host.swift", "output.st_nlink == 1", "true"),
            ("cockpit/native/Audit.swift", "current.edges.last?.down != true", "true"),
            ("evaluation/click_audit.py", 'alignment="incomplete"', 'alignment="consistent"'),
            ("cockpit/native/Offscreen.swift", "guard applied == expected", "guard true"),
            ("cockpit/nero_panel.py", "object_pairs_hook=unique_fields", "object_pairs_hook=dict"),
            ("runner/nero_interactive.py", "self._decide(obj)", "self._decide(click)"),
            ("runner/nero_interactive.py", "len(self.transport) < 4096", "True"),
            ("runner/nero_station.py", "certified=False", "certified=True"),
            ("cockpit/nero_live.py", 'watch["samples"] < 16', 'watch["samples"] < 1'),
            ("cockpit/nero_live.py", 'self.phase = "review_only"', 'self.phase = "ready"'),
            ("cockpit/nero_live.py", "if self.motion is not None:", "if False:"),
            ("cockpit/nero.js", "o.frame < latestFrame", "false"),
            ("cockpit/nero.js", "bytes.length !== size", "false"),
            ("cockpit/nero.js", '["rgb", "depth"]', '["rgb"]'),
            ("cockpit/native/Offscreen.swift", "view.window == nil", "true"),
            ("cockpit/native/Host.swift", "event.window === self", "true"),
            (
                "cockpit/native/Host.swift",
                "config.userContentController.add(rules)",
                "view.evaluateJavaScript(payload)",
            ),
            ("cockpit/native/Audit.swift", "down == expected, sameSize", "down == expected"),
            ("cockpit/native/Audit.swift", "clickSeq: clicks.count + 1", "clickSeq: 1"),
            ("cockpit/native/Audit.swift", "127.0.0.1", "0.0.0.0"),
            ("cockpit/native/Audit.swift", '"unverified"', '"verified"'),
            ("runner/nero_station.py", "queue.Queue(maxsize=1)", "queue.Queue()"),
            ("runner/nero_station.py", "not self.panel.allowed(key)", "False"),
            ("runner/nero_station.py", 'source="script"', 'source="human"'),
            ("runner/nero_interactive.py", "self.box.stop.set()", "pass"),
            ("runner/nero_interactive.py", 'source="unverified"', 'source="human"'),
            ("runner/nero_interactive.py", "and page.root:", "and False:"),
            ("cockpit/nero.js", "if (terminal || o.waiting) return false", "if (false) return false"),
            ("runner/nero_client.py", "127.0.0.1", "example.org"),
            ("sim/nero.py", "nero_arm.xml", "nero.xml"),
            ("sim/nero.py", 'prefix=side + "_"', 'prefix=""'),
            ("sim/nero.py", "arm.option", "spec.option"),
            ("sim/nero.py", "self.gravity(q)", "self.data.xpos[0]"),
            ("sim/nero_trial.py", "station.command(side, q, opening)", "station.command(side, data.xpos, opening)"),
            ("evaluation/click_audit.py", '"unverified"', '"verified"'),
            ("telemetry/nero_replay.py", 'd.ctrl[:] = z["ctrl"][k]', 'd.qpos[:] = z["qpos"][k]'),
            ("perception/belt_predict.py", "estimate(*read_packet(path))", "estimate(index)"),
            ("render/nero_raw.py", "report.json", "scores.json"),
        ]
        for path, old, new in cases:
            with self.subTest(path=path, old=old):
                original = (checks.ROOT / path).read_bytes()
                self.assertTrue(checks.reviewed(path, original))
                self.assertFalse(checks.reviewed(path, original.replace(old.encode(), new.encode(), 1)))


class StockAssets(unittest.TestCase):
    def test_exact_xml_references(self):
        import hashlib
        import tempfile

        import check_stock

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp).resolve()
            (root / "mjcf").mkdir()
            (root / "meshes").mkdir()
            xml = "mjcf/arm.xml"
            mesh = root / "meshes/pad.stl"
            mesh.write_bytes(b"test")
            (root / xml).write_text(
                '<mujoco><compiler meshdir="../meshes"/><asset><mesh file="pad.stl"/></asset></mujoco>'
            )
            lines = [f"{hashlib.sha256((root / p).read_bytes()).hexdigest()}  {p}" for p in (xml, "meshes/pad.stl")]
            check_stock.verify_meshes(root, xml, lines)
            for bad in (lines[:1], lines[1:], lines * 2, lines + ["a  ../pad.stl"], lines + ["a  extra.stl"]):
                with self.assertRaises(ValueError):
                    check_stock.verify_meshes(root, xml, bad)
            with self.assertRaises(ValueError):
                check_stock.verify_meshes(root, "mjcf/other.xml", lines)
            original = (root / xml).read_bytes()
            (root / xml).write_bytes(original.replace(b"<asset>", b'<include file="extra.xml"/><asset>'))
            changed = hashlib.sha256((root / xml).read_bytes()).hexdigest()
            with self.assertRaisesRegex(ValueError, "unexpected external resource"):
                check_stock.verify_meshes(root, xml, [f"{changed}  {xml}", lines[1]])
            (root / xml).write_bytes(original)
            mesh.write_bytes(b"changed")
            with self.assertRaises(ValueError):
                check_stock.verify_meshes(root, xml, lines)
            mesh.unlink()
            (root / "copy").write_bytes(b"test")
            mesh.symlink_to(root / "copy")
            with self.assertRaises(ValueError):
                check_stock.verify_meshes(root, xml, lines)


class Discovery(unittest.TestCase):
    def test_stream_case_cannot_hide_behind_green_siblings(self):
        import check_discovery as discovery

        methods = discovery.inventory("telemetry")
        stream = "test_physbench.Strict.test_stream_rejects_rehashed_contact_and_sensor_across_noncheckpoint_boundary"
        log = "".join(f"{case.split('.')[-1]} ({case}) ... ok\n" for case in methods - {stream})
        self.assertEqual(discovery.missing("telemetry", log), [stream])
        skipped = log + f"{stream.split('.')[-1]} ({stream}) ... skipped 'disabled'\n"
        self.assertEqual(discovery.missing("telemetry", skipped), [stream])
        self.assertEqual(discovery.missing("telemetry", log + f"{stream.split('.')[-1]} ({stream}) ... ok\n"), [])


class RecordedBreach(unittest.TestCase):
    def test_inside_corners_do_not_clear_an_exposed_edge(self):
        # Frozen observation, not a new tolerance or a rerun of the solver.
        report = json.loads((checks.ROOT / "validation/enclosure/dev_47_soft_1000us.json").read_text())
        self.assertEqual(
            report["sha256"],
            {
                "47_soft_1000us.xml": "b75779445374d5bc37a202b2660570678fd34aee618af628329b694404caff7e",
                "47_soft_1000us.npz": "c0be868c1b11595fe5eaab00f142ed26825210aa12a27959a8afcbfec6231625",
            },
        )
        self.assertEqual(report["step_ms"], 1)
        self.assertEqual(report["half_mm"], [51, 36, 20])
        self.assertEqual([faces for a, b, faces in report["hits"] if a <= 631 <= b], [[88, 95]])
        frame = report["at631ms"]
        self.assertEqual(len(frame["corners"]), 8)
        for winding in frame["corners"]:
            self.assertAlmostEqual(winding, 1)
        (outside,) = frame["outside"]
        self.assertEqual(frame["cuts"], {"88": outside["start"], "95": outside["end"]})
        self.assertAlmostEqual(outside["start"], 0.248709216, places=9)
        self.assertAlmostEqual(outside["end"], 0.581958631, places=9)
        self.assertAlmostEqual(outside["length_mm"], 102 * (outside["end"] - outside["start"]))
        self.assertAlmostEqual(outside["length_mm"], 33.991, places=3)


class Replay(unittest.TestCase):
    def test_no_recorded_state_as_input(self):
        src = (checks.ROOT / "telemetry/mixed_replay.py").read_text()
        self.assertFalse(checks.replay_errors(src))
        for old, new in (
            ("mj.mj_step(m, d)", "d.qvel[:] = measured; mj.mj_step(m, d)"),
            ("mj.mj_step(m, d)", "d = mj.MjData(m); mj.mj_step(m, d)"),
            ('z["speed"][k]', 'z["spin"][k]'),
            ('z["stroke"][k]', 'z["force"][k]'),
            ('m.geom("belt")', 'm.geom("cargo")'),
            ("mj.mj_forward(m, d)", "mj.mj_resetData(m, d)"),
        ):
            with self.subTest(new=new):
                self.assertTrue(checks.replay_errors(src.replace(old, new)))


class FeedControls(unittest.TestCase):
    def test_same_frozen_inputs_and_bare_mode(self):
        plant = ast.parse((checks.ROOT / "sim/mixed_feed.py").read_text())
        verifier = ast.parse((checks.ROOT / "telemetry/mixed_replay.py").read_text())
        functions = {fn.name: fn for fn in plant.body if isinstance(fn, ast.FunctionDef)}
        expected = {
            "cells": "c9d63d2e653d932dfad0f48f5fc5b81a7ceaaf1803684b1d027a4e8ec85d8036",
            "layers_exact": "c2103b16dd707aef7ec5a90e0748c88e563a3b6b4799546571a9e6b59e7f6ff8",
        }
        for scope, name in ((functions["frozen_input"], "sealed"), (verifier, "PINS")):
            pins = [
                ast.literal_eval(n.value)
                for n in scope.body
                if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == name
            ]
            self.assertEqual(pins, [expected])
        self.assertIn("if bare:\n    return None", [ast.unparse(n) for n in functions["record"].body])
        profile = {ast.unparse(n) for n in ast.walk(functions["profile"]) if isinstance(n, ast.Call)}
        self.assertIn("folder.mkdir(parents=True, exist_ok=False)", profile)
        self.assertIn("np.savez_compressed(archive, **z)", profile)

    def test_diagnostic_functions_are_present_once(self):
        import policy_lint as policy

        source = (checks.ROOT / policy.FEED).read_text()
        names = [fn.name for fn in ast.parse(source).body if isinstance(fn, ast.FunctionDef)]
        limits = [
            ast.unparse(stmt)
            for stmt in ast.parse(source).body
            if isinstance(stmt, ast.Assign) and ast.unparse(stmt.targets[0]) == "SOLVER_LIMITS"
        ]
        self.assertEqual(
            limits,
            [
                "SOLVER_LIMITS = dict(depth_mm=1.0, arrival_s=0.005, bend_mm=0.1, "
                "node_mm=2.0, peak_fraction=0.1, momentum_ns=0.01)"
            ],
        )
        grid = [
            ast.unparse(stmt)
            for stmt in ast.parse(source).body
            if isinstance(stmt, ast.Assign) and ast.unparse(stmt.targets[0]) == "GRID_LIMITS"
        ]
        self.assertEqual(grid, ["GRID_LIMITS = dict(**SOLVER_LIMITS, end_mm=5.0)"])
        for name in policy.ENGINE:
            self.assertEqual(names.count(name), 1, name)
        for old, new in [
            ("common_ids(coarse)]", "common_ids(False)]"),
            ('reference["t"][::stride]', 'z["t"]'),
            ("timing=timing, witness=True", "timing=timing, witness=False"),
            ('failures.append("baseline_drift")', "pass"),
            ('("t", "speed", "stroke")', '("t", "speed")'),
            ('option.set("solver", "CG")', 'option.set("solver", "PGS")'),
            ('timing["convergence"].append(island_stats(d))', "d.qvel[:] = 0"),
        ]:
            self.assertIn(old, source)
            self.assertIn("B4", {r for _, r, _ in policy.check_source(policy.FEED, source.replace(old, new))})

    def test_original_witness_and_level_controls(self):
        root = checks.ROOT / "validation/enclosure"
        witness = json.loads((root / "contact_layers_exact_KP_rigid.json").read_text())
        for stem in ("KP_rigid", "PB_rigid", "PB_soft"):
            original = json.loads((root / f"layers_exact_{stem}.json").read_text())
            level = json.loads((root / f"level_{stem}.json").read_text())
            self.assertEqual(level["ridge_sha256"], original["sha256"])
            self.assertEqual(level["frames"], 3000)
            if stem == "KP_rigid":
                self.assertEqual(witness["sha256"], original["sha256"])
        frames = witness["frames"]
        self.assertEqual([r["frame"] for r in frames], list(range(1739, 1746)))
        peak = max(frames, key=lambda r: r["depth_mm"])
        self.assertEqual((peak["frame"], peak["row"], peak["index"]), (1742, 627763, 145))
        self.assertAlmostEqual(peak["depth_mm"], 1.9814939747894045)
        self.assertAlmostEqual(peak["global_overlap_mm"], 0.01845488055893263)
        for row in frames:
            normal_force = sum(x * y for x, y in zip(row["world_N"], row["normal"], strict=True))
            self.assertAlmostEqual(normal_force, row["force_N"], places=12)

    def test_off_surface_load_coverage(self):
        import math

        root = checks.ROOT / "validation/enclosure"
        for case in ("base", "cg", "dense"):
            source = json.loads((root / f"matrix_pb01_{case}.json").read_text())
            report = json.loads((root / f"load_pb01_{case}.json").read_text())
            self.assertEqual(report["sha256"], {k: source["sha256"][k] for k in (case + ".xml", case + ".npz")})
            records = report["records"]
            self.assertEqual(len({r["row"] for r in records}), len(records))
            self.assertEqual(len(records), source["suspect_count"])
            self.assertAlmostEqual(report["impulses_Ns"][0], sum(r["fn_N"] for r in records) * 0.0005, places=14)
            frame = report["frame2411"]
            target = frame["target"]
            self.assertEqual((target["frame"], target["faces"]), (2411, [58, 19]))
            vectors = {"normal_N", "world_N", "normal_Nmm", "total_Nmm", "side_Nmm"}
            for row in records:
                self.assertGreater(max(row["error_mm"]), 1)
                known = case == "base" and row["row"] == target["row"]
                self.assertEqual((vectors | {"local"}) & row.keys(), vectors | {"local"} if known else set())
                bound = math.dist(*row["points_mm"]) * row["fn_N"] * math.hypot(1, 0.38)
                self.assertAlmostEqual(row["bound_Nmm"], bound, places=12)
            for entry in (frame, target):
                self.assertTrue(vectors <= entry.keys())
                for a, b, total in zip(*entry["side_Nmm"], entry["total_Nmm"], strict=True):
                    self.assertAlmostEqual(a + b, total, places=11)

    def test_single_step_path(self):
        tree = ast.parse((checks.ROOT / "sim/mixed_feed.py").read_text())
        record = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "record")
        loops = [n for n in record.body if isinstance(n, ast.For) and ast.unparse(n.iter) == "range(steps)"]
        self.assertEqual(len(loops), 1)
        drive = "drive(m, d, speed, stroke)"
        step = "mj.mj_step(m, d)"
        direct = [ast.unparse(n) for n in loops[0].body if isinstance(n, ast.Expr)]
        self.assertEqual([x for x in direct if x in {drive, step}], [drive, step])
        calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)]
        self.assertEqual([ast.unparse(n) for n in calls if ast.unparse(n.func) == "mj.mj_step"], [step])
        self.assertEqual([ast.unparse(n) for n in calls if ast.unparse(n.func) == "drive"], [drive])

    def test_contact_witness_uses_measured_peak(self):
        for path, function, peak in (
            ("validation/enclosure.py", "contact_audit", "peak = int(c[:, 5].argmin())"),
            ("sim/mixed_feed.py", "witness_check", "idx = int(c[:, 5].argmin())"),
        ):
            tree = ast.parse((checks.ROOT / path).read_text())
            functions = {fn.name: fn for fn in tree.body if isinstance(fn, ast.FunctionDef)}
            assignments = {ast.unparse(n) for n in functions[function].body if isinstance(n, ast.Assign)}
            self.assertIn(peak, assignments)
            if function == "contact_audit":
                calls = {ast.unparse(n) for n in ast.walk(functions["identity_check"]) if isinstance(n, ast.Call)}
                self.assertIn("match_trace(d, z)", calls)
                self.assertIn("checked_indices(w['contact_flex'][row], (2, 2))", calls)
            else:
                self.assertIn("indices = c[idx, 3:5].astype(int)", assignments)

    def test_level_changes_only_ridge(self):
        tree = ast.parse((checks.ROOT / "sim/mixed_feed.py").read_text())
        fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "level_xml")
        expected = """def level_xml(xml):
    root = ET.fromstring(xml)
    world = root.find("worldbody")
    ridge = world.find("geom[@name='ridge']")
    if ridge is None:
        raise ValueError("missing ridge")
    world.remove(ridge)
    return ET.tostring(root, encoding="unicode")
"""
        self.assertEqual(checks.structure(fn), checks.structure(ast.parse(expected).body[0]))


class PublicPacket(unittest.TestCase):
    def test_visibility_verifies_before_attribution(self):
        tree = ast.parse((checks.ROOT / "perception/visibility.py").read_text())
        run = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "run")
        self.assertEqual(ast.unparse(run.body[0]), "verify()")
        calls = sorted((n.lineno, ast.unparse(n)) for n in ast.walk(run) if isinstance(n, ast.Call))
        self.assertEqual(
            [call for _, call in calls if call.startswith(("compare(", "purity(", "classify("))],
            [
                "compare(gray, packet[view])",
                "compare(depth, packet[view + '_depth'])",
                "purity(stem, prediction, views, packet)",
                "classify(xyz, axes, index, views[index], name)",
            ],
        )

    def test_unreadable_cylinder_counterexamples(self):
        import csv

        def rows(name):
            with (checks.ROOT / "perception" / name).open(newline="") as stream:
                return list(csv.DictReader(stream))

        fits = [r for r in rows("unwrap_fits.csv") if r["reason"] == "accepted"]
        self.assertEqual([r["packet"] for r in fits], ["02", "05", "06", "07", "21", "22", "23"])
        samples = rows("visibility_sources.csv")
        self.assertEqual(len(samples), 2 * len(fits))
        for fit in fits:
            self.assertEqual(
                (fit["entity"], fit["status"], fit["raw_texts"], fit["complete_texts"]), ("drum", "none", "", "")
            )
            pair = [r for r in samples if (r["packet"], r["group"]) == (fit["packet"], fit["group"])]
            self.assertEqual([r["view"] for r in pair], ["top", "side"])
            for r in pair:
                self.assertEqual(r["samples"], fit[r["view"]])
                self.assertEqual((r["core"], r["finder"], r["other"]), ("0", "0", "0"))
                self.assertEqual(int(r["samples"]), sum(int(r[k]) for k in ("bare", "paper_margin", "quiet")))

    def test_pair_requires_complete_source_and_union(self):
        import check_packets

        old = dict(frame="0", kind="marked", focal="1600", angle="0", status="ok", texts="A")
        new = dict(old, native="ok", native_texts="A", raw_texts="B", accepted="B", combined="A B")
        native = dict(frame="0", text="A", method="native", missing="0")
        strip = dict(native, method="strip", text="B")
        check_packets.check_pairs([old], [new], [native, strip])
        for altered, codes in (
            (dict(new, frame="1"), [native, strip]),
            (dict(new, combined="A"), [native, strip]),
            (new, [native, dict(strip, missing="1")]),
            (new, [native]),
            (new, [native, strip, strip]),
        ):
            with self.assertRaises(ValueError):
                check_packets.check_pairs([old], [altered], codes)
        with self.assertRaises(ValueError):
            check_packets.check_pairs([old], [], [])

    def test_single_frame_pairs_have_one_attempt(self):
        tree = ast.parse((checks.ROOT / "perception/drum_unwrap.py").read_text())
        main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "main")
        (loop,) = [n for n in main.body if isinstance(n, ast.For)]
        self.assertEqual(ast.unparse(loop.iter), "range(26)")
        self.assertEqual(
            [ast.unparse(n) for n in loop.body[:2]],
            [
                "gray, depth, focal = read_packet(ROOT / 'input' / f'{index:02d}.npz')",
                "result, arrays = infer(gray, depth, focal)",
            ],
        )
        calls = [
            ast.unparse(n)
            for n in ast.walk(tree)
            if isinstance(n, ast.Call) and ast.unparse(n.func) in {"decoder.decode", "unwrap.fit", "flatten"}
        ]
        self.assertCountEqual(
            calls, ["unwrap.fit(points)", "flatten(model, gray, depth, focal)", "decoder.decode(strip, None, None)"]
        )

    def test_changed_manifest_is_rejected(self):
        from unittest.mock import patch

        import check_packets

        with patch.dict(check_packets.PREDICTION, {"v3_frozen.sha256": "0" * 64}):
            with self.assertRaisesRegex(ValueError, "changed frozen evidence"):
                check_packets.check_predictions(False)

    def test_changed_or_reordered_packets(self):
        import csv

        import check_packets

        with (check_packets.BASE / "dual_scores.csv").open(newline="") as stream:
            hashes = [row["input_sha256"] for row in csv.DictReader(stream)]
        check_packets.verify(hashes)
        for changed in (hashes[1:], hashes[::-1], ["0" * 64, *hashes[1:]]):
            with self.assertRaises(ValueError):
                check_packets.verify(changed)

    def test_unwrap_only_registered_pixels(self):
        tree = ast.parse((checks.ROOT / "perception/unwrap.py").read_text())
        functions = {fn.name: fn for fn in tree.body if isinstance(fn, ast.FunctionDef)}
        expected = {
            "main": [
                "top, top_depth, side, side_depth = instances.read_packet("
                "instances.ROOT / 'input' / f'{index:02d}.npz')",
                "ids, result, strips = infer(top, top_depth, side, side_depth)",
            ],
            "infer": [
                "ids, base = instances.assign(top, top_depth, side, side_depth)",
                "reason, stats, model = fit(points)",
                "strip, source = flatten(model, top, top_depth, side, side_depth)",
                "read = decoder.decode(strip, None, None)",
            ],
            "flatten": ["strip[start:start + 32].ravel()[use] = image.ravel()[native[use]]"],
        }
        for name, required in expected.items():
            writes = [n for n in ast.walk(functions[name]) if isinstance(n, ast.Assign)]
            ordered = [ast.unparse(n) for n in sorted(writes, key=lambda n: n.lineno)]
            self.assertEqual([stmt for stmt in ordered if stmt in required], required)

    def test_input_before_assignment(self):
        tree = ast.parse((checks.ROOT / "perception/instances.py").read_text())
        functions = {fn.name: fn for fn in tree.body if isinstance(fn, ast.FunctionDef)}
        calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)]
        inputs = [ast.unparse(n) for n in calls if ast.unparse(n.func) in {"read_packet", "np.load", "assign"}]
        self.assertCountEqual(
            inputs,
            [
                "np.load(path, allow_pickle=False)",
                "read_packet(ROOT / 'input' / f'{index:02d}.npz')",
                "assign(top, top_depth, side, side_depth)",
            ],
        )
        self.assertEqual(
            ast.unparse(functions["assign"].body[0]),
            "reads = [decoder.decode(top, None, None), decoder.decode(side, None, None)]",
        )
        scene = ast.parse((checks.ROOT / "perception/mixed_sensor.py").read_text())
        capture = next(n for n in scene.body if isinstance(n, ast.FunctionDef) and n.name == "dual_capture")
        statements = {ast.unparse(n) for n in ast.walk(capture) if isinstance(n, ast.Assign)}
        self.assertLessEqual(
            {
                "out = DUAL / 'input'",
                "private = DUAL / 'audit'",
                "top, top_depth, entities = observation(xml, faces, data, step, textures, j == 13, False)",
                "side, side_depth, _ = observation(xml, faces, data, step, textures, j == 13, True)",
            },
            statements,
        )


class OfflineMesh(unittest.TestCase):
    def test_cut_labels_and_recorded_clock(self):
        tree = ast.parse((checks.ROOT / "render/feed_scene.py").read_text())
        still = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "still")
        checks_for_cut = [n for n in still.body if isinstance(n, ast.If) and ast.unparse(n.test) == "cut is not None"]
        nodes = {ast.unparse(n) for block in checks_for_cut for n in ast.walk(block)}
        self.assertIn("'离线仿真开发试验 · 材料未标定'", nodes)
        self.assertIn("feed.caption(cut, frame['t'])", nodes)
        self.assertIn("frame['frame'] == round(t * 1000) and abs(frame['t'] - t) < 1e-09", nodes)
        self.assertEqual(ast.unparse(still.body[-2]), "compose(scene, path, lines)")

    def test_input_and_output_are_separate(self):
        tree = ast.parse((checks.ROOT / "render/feed.py").read_text())
        functions = {fn.name: fn for fn in tree.body if isinstance(fn, ast.FunctionDef)}
        expected = {
            "read": [
                "path = SOURCE / case",
                "path != SOURCE and not Path(case).is_absolute() and path.resolve() == path "
                "and path.is_relative_to(SOURCE)",
                "not file.is_symlink()",
                "np.load(io.BytesIO(raw['npz']), allow_pickle=False)",
            ],
            "output": [
                "out = ROOT / 'out'",
                "out.resolve() == out and re.fullmatch('[a-zA-Z0-9_-]+', tag)",
                "folder = out / tag",
                "folder.mkdir(exist_ok=False)",
            ],
        }
        for name, snippets in expected.items():
            nodes = {checks.structure(n) for n in ast.walk(functions[name])}
            for snippet in snippets:
                stmt = ast.parse(snippet).body[0]
                with self.subTest(function=name, expression=snippet):
                    self.assertIn(checks.structure(stmt.value if isinstance(stmt, ast.Expr) else stmt), nodes)


class Witness(unittest.TestCase):
    def test_no_extra_capabilities(self):
        name = "capture.py"
        source = (checks.ROOT / "evaluation" / name).read_bytes()
        self.assertEqual(checks.witness_errors(name, source), [])
        for before, after in (
            (b"get-app-state", b"click"),
            (b"get-app-state", b"get-screen"),
            (b"--no-screenshot", b"--restore-window"),
            (b"--window-id", b"--window-index"),
            (b"local", b"remote"),
            (b"os.O_EXCL", b"os.O_TRUNC"),
            (b"os.O_NOFOLLOW", b"0"),
            (b"json.loads(r.stdout)", b'json.loads(Path("ops.jsonl").read_bytes())'),
            (b"subprocess.run(", b"subprocess.Popen("),
        ):
            with self.subTest(after=after):
                self.assertIn(before, source)
                self.assertTrue(checks.witness_errors(name, source.replace(before, after)))


class Window(unittest.TestCase):
    def test_only_the_reviewed_helper(self):
        data = (checks.ROOT / "cockpit/window.swift").read_bytes()
        self.assertEqual(checks.window_errors(data), [])
        for before, after in (
            (b"--app=http://127.0.0.1", b"--app=https://example.org"),
            (b"<-loopback>;127.0.0.1", b"*"),
            (b"--disable-quic", b"--remote-debugging-port=9222"),
            (b"--disable-sync", b"--remote-debugging-pipe"),
            (b"UUID().uuidString", b"NSUserName()"),
            (b"profile.path", b"NSHomeDirectory()"),
            (b"createsNewApplicationInstance = true", b"createsNewApplicationInstance = false"),
            (b"--disable-background-mode", b"--no-startup-window"),
            (b"FileHandle.standardInput.readDataToEndOfFile()", b"sleep(999999)"),
            (b"app.forceTerminate()", b"app.isTerminated"),
            (b"removeItem(at: profile)", b"removeItem(at: output)"),
            (b"lstat(profile.path", b"stat(profile.path"),
            (b"current.st_ino == created.st_ino", b"true"),
            (b"current.st_dev == created.st_dev", b"true"),
            (b"exit(1)", b"RunLoop.main.run()"),
        ):
            with self.subTest(after=after):
                self.assertIn(before, data)
                self.assertTrue(checks.window_errors(data.replace(before, after)))


class Runner(unittest.TestCase):
    def test_independent_handoff(self):
        source = (checks.ROOT / "runner/batch.py").read_text(encoding="utf-8")
        self.assertEqual(checks.runner_errors(source), [])
        for before, after in (
            ('"--segments"', '"--remote-debugging-port=9222"'),
            ("str(self.port)", "str(request)"),
            ("self.child.stdin.close()", "pass"),
            ("self.child.stdin.close()", "self.child.stdin.write(b'cmd')"),
            ('f"{i:02d}.json"', '"00.json"'),
            ('row["evidence"] = str', 'row["evidence"] = read'),
            ("rows.append(row)", 'write(run / "evidence" / "00.json", events)'),
            ("rows.append(row)", "row.update(evidence=summary)"),
        ):
            with self.subTest(after=after):
                self.assertIn(before, source)
                self.assertTrue(checks.runner_errors(source.replace(before, after)))


if __name__ == "__main__":
    unittest.main()
