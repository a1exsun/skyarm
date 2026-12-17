"""SkyArm segmented runs and an opt-in continuous development line. No resumption."""

import argparse
import fcntl
import hashlib
import json
import math
import os
import re
import select
import shutil
import signal
import subprocess
import sys
import time
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runner/out"
BASELINE = ROOT / "cockpit/baseline.py"
LINE = "continuous30_v1"
SUPPORT_CONTRACT = {
    "model": "support_stage/v2",
    "spread_m": [0.0, 0.051],
    "spread_force_n": 40,
    "spread_tolerance_m": 0.0004,
    "thin_m": 0.026,
}


def command(script, *args):
    return [sys.executable, "-I", "-B", ROOT / script, *args]


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def write(path, obj):
    with path.open("x") as stream:
        json.dump(obj, stream, indent=1)


def check_order(plan, names, line=None):
    if len(names) != 30 or len(set(names)) != 30 or plan["order"] != names:
        raise ValueError("expected exactly 30 different registered parcels in input order")
    if plan.get("line") != line:
        raise ValueError("line differs from registration")
    if line is not None:
        if (
            line != LINE
            or "segments" in plan
            or any(plan.get(k) is not None for k in ("plan_sha256", "segment", "items"))
        ):
            raise ValueError("continuous runs require one whole-batch registration")
        return
    groups = plan["segments"]
    if any(g["index"] != i or not 1 <= len(g["names"]) <= 3 for i, g in enumerate(groups)):
        raise ValueError("bad segment number or size")
    if [n for g in groups for n in g["names"]] != names:
        raise ValueError("missing, repeated or reordered parcel")


def capacity(parcels, *, placed=False):
    """Offline geometry and raw telemetry budget. No simulator or scoring imports."""
    names = [p["name"] for p in parcels]
    check_order({"line": LINE, "order": names}, names, LINE)
    edge = -0.57
    worst = 0.35 * math.cos(0.05) + 0.25 * math.sin(0.05)
    for p in parcels:
        length, width, height = p["size"]
        yaw = abs(p["yaw"])
        if not (0 < length <= 0.35 and 0 < width <= 0.25 and 0 < height <= 0.20 and yaw <= 0.05):
            raise ValueError("outside the development box envelope")
        extent = length * math.cos(yaw) + width * math.sin(yaw)
        if placed and not all(
            math.isclose(x, y, abs_tol=1e-9, rel_tol=0)
            for x, y in zip(p["pos"], (edge - extent / 2, 0, 0.7501 + height / 2), strict=True)
        ):
            raise ValueError("continuous placement changed")
        edge -= extent + 0.1
    # Allow 20 mm behind the last box. A rotated box can occupy its full diagonal downstream.
    required = -edge - 0.1 + 0.02
    worst_in = 0.57 + 30 * worst + 29 * 0.1 + 0.02
    worst_out = 30 * math.hypot(0.35, 0.25) + 29 * 0.1
    if max(required, worst_in) > 16 or worst_out > 18:
        raise ValueError("insufficient queue length")
    return dict(
        line=LINE,
        kind="geometry_only",
        count=30,
        infeed_required_m=required,
        worst_infeed_m=worst_in,
        worst_per_outlet_m=worst_out,
        indexed_outlet_m=30 * 0.56,
        infeed_m=16,
        per_outlet_m=18,
        **storage(1),
    )


def storage(remaining):
    # Explicit planning assumptions, independent of compression ratio.
    budget = dict(bodies=90, cameras=8, belts=16, controls=24, sensors=128, contacts=120)
    row_bytes = (
        28
        + 28 * (budget["bodies"] + budget["cameras"])
        + 56 * budget["belts"]
        + 8 * budget["controls"]
        + 4 * budget["sensors"]
        + 80 * budget["contacts"]
    )
    raw = 5400 * 500 * row_bytes / 2**30
    extra = dict(frames=6, reference_and_model=3, checkpoints_and_logs=4)
    return dict(
        assumed_counts=budget,
        raw_step_bytes=row_bytes,
        raw_90min_gib=raw,
        extra_gib=extra,
        system_gib=16,
        remaining=remaining,
        required_gib=16 + remaining * (math.ceil(raw) + sum(extra.values())),
    )


def preflight(run, remaining):
    budget = storage(remaining)
    free = shutil.disk_usage(run).free
    write(run / "space.json", dict(free_bytes=free, **budget))
    if free < budget["required_gib"] * 2**30:
        raise OSError(f"need {budget['required_gib']} GiB for {remaining} remaining attempts")


def frozen(commit):
    git = ["git", "-C", ROOT]
    if (
        subprocess.check_output([*git, "status", "--porcelain"])
        or subprocess.check_output([*git, "rev-parse", "HEAD"], text=True).strip() != commit
    ):
        raise ValueError("requires a clean frozen commit")


def check_support(plan, expected, *registrations):
    if type(expected) is not bool:
        raise ValueError("support must be boolean")
    if any("support" in g or "line" in g for g in plan.get("segments", [])):
        raise ValueError("per-segment support overrides forbidden")
    for record in (plan, *registrations):
        if record.get("support", False) is not expected:
            raise ValueError("support differs from batch")
        if expected:
            rules = record.get("support_rules")
            if (
                not isinstance(rules, dict)
                or any(rules.get(k) != v for k, v in SUPPORT_CONTRACT.items())
                or rules != plan["support_rules"]
                or record.get("support_audit_sha256") != digest(ROOT / "evaluation/support_audit.py")
            ):
                raise ValueError("inconsistent support audit registration")
        elif "support_rules" in record or "support_audit_sha256" in record:
            raise ValueError("unexpected support metadata")


def check_reference(folder, expected):
    if not isinstance(expected, str) or not re.fullmatch("[0-9a-f]{64}", expected):
        raise ValueError("invalid reference digest")
    # The CLI imports its sibling reader. Keep the script directory, ignore user packages and PYTHONPATH.
    result = subprocess.check_output(
        [sys.executable, "-EsB", ROOT / "telemetry/physbench.py", "digest", folder],
        cwd=folder.parent,
        text=True,
    )
    if result.strip() != expected:
        raise ValueError("reference differs from registration")


def replicate_digest(rep):
    if type(rep) is not int or rep not in range(5):
        raise ValueError("unknown development replicate")
    seed = "skyarm-dev-2026-12-17" + (f"/replicate/{rep}" if rep else "")
    return hashlib.sha256(seed.encode()).hexdigest()


def prepare(run, args, registry):
    data, prepared = run / "data", run / "prepared"
    generate = ["dev"]
    extra = []
    if args.freeze:
        raise ValueError("development preparation cannot accept a freeze")
    if args.mode == "layout":
        extra = ["--layout-only"]
    if args.support:
        extra.append("--support")
    if args.line:
        extra.extend(["--line", args.line])
        generate.extend(["--replicate", str(args.replicate)])
    prompt = run / "prompt"
    prompt.write_bytes(args.prompt.read_bytes() if args.prompt else BASELINE.read_bytes())
    if not prompt.read_bytes().strip():
        raise ValueError("empty prompt")
    subprocess.run(command("evaluation/dataset.py", *generate, "--out", data), cwd=run, check=True)
    subprocess.run(
        command(
            "evaluation/prepare.py",
            "--dataset",
            data,
            "--out",
            prepared,
            "--registry",
            registry,
            "--source",
            args.source,
            "--prompt-sha256",
            digest(prompt),
            *extra,
        ),
        cwd=run,
        check=True,
    )
    plan = read(prepared / "plan.json")
    check_support(plan, args.support)
    station = data / "station/station_input.json"
    check_order(plan, [p["name"] for p in read(station)["parcels"]], args.line)
    if (plan["source"], plan["split"], plan["clock"]) != (
        args.source,
        "dev",
        "continuous",
    ):
        raise ValueError("registration mismatch")
    for field, path in [
        ("prompt", prompt),
        ("station_input", station),
        ("routes", data / "routes.json"),
        ("truth", data / "truth/truth.json"),
    ]:
        if digest(path) != plan[field + "_sha256"]:
            raise ValueError("input hash mismatch")
    if args.line:
        rep = args.replicate
        if (
            type(plan["replicate"]) is not int
            or plan["replicate"] != rep
            or plan["seed_sha256"] != replicate_digest(rep)
        ):
            raise ValueError("wrong development replicate")
        parcels = read(prepared / "input.json")["parcels"]
        check_order(plan, [p["name"] for p in parcels], args.line)
        write(run / "capacity.json", capacity(parcels, placed=True))
        if args.mode != "layout":
            path = registry / (plan["batch_id"] + ".json")
            record = read(path)
            check_support(plan, args.support, record)
            if digest(path) != plan["register_sha256"] or record != {
                k: v for k, v in plan.items() if k != "register_sha256"
            }:
                raise ValueError("continuous registration mismatch")
            check_reference(prepared / "reference", record["reference_digest"])
    elif args.mode != "layout":
        plan_path = registry / (plan["plan_id"] + ".json")
        if digest(plan_path) != plan["plan_sha256"]:
            raise ValueError("wrong registered plan")
        registered = read(plan_path)
        check_support(plan, args.support, registered)
        if any(plan[k] != v for k, v in registered.items() if k != "segments"):
            raise ValueError("plan differs from registration")
        for group, original in zip(plan["segments"], registered["segments"], strict=True):
            if any(group[k] != v for k, v in original.items()):
                raise ValueError("segment differs from registration")
            reg = registry / (group["batch_id"] + ".json")
            record = read(reg)
            check_support(plan, args.support, record)
            if (
                digest(reg) != group["register_sha256"]
                or not record["reference_digest"]
                or record["items"] != group["names"]
                or record["segment"] != group["index"]
                or record["plan_sha256"] != plan["plan_sha256"]
            ):
                raise ValueError("missing registration or reference")
            check_reference(prepared / f"{group['index']:02d}" / "reference", record["reference_digest"])
    return plan


class Window:
    """One pipe across all gateway restarts. Only the port goes to the helper."""

    def __init__(self, port, hold):
        self.port, self.hold = port, hold
        self.child = None

    def ready(self):
        if self.child is None:
            self.child = subprocess.Popen(
                ["/usr/bin/swift", ROOT / "cockpit/window.swift", str(self.port), "--segments"],
                cwd=ROOT,
                stdin=subprocess.PIPE,
                start_new_session=True,
            )
        self.check()

    def check(self):
        if self.child is not None and self.child.poll() is not None:
            raise RuntimeError("window helper exited early")

    def close(self, completed):
        if self.child is None:
            return
        try:
            if completed:
                time.sleep(self.hold)
                self.check()
        finally:
            self.child.stdin.close()
            try:
                code = self.child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.child.terminate()
                try:
                    self.child.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    self.child.kill()
                    self.child.wait()
                raise RuntimeError("window helper cleanup timed out") from None
            if code:
                raise RuntimeError(f"window helper failed: {code}")


def launch(folder, request, script, window=None, *, assessor=None):
    folder.mkdir()
    operator = None
    end = time.monotonic() + request["timeout"]
    with (folder / "plant.log").open("xb") as log, (folder / "operator.log").open("xb") as client:
        plant = subprocess.Popen(
            command("runner/segment.py"), cwd=folder, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT
        )
        try:
            with plant.stdin:
                plant.stdin.write(json.dumps(request).encode())
            deadline = min(end, time.monotonic() + 60)
            url = f"http://127.0.0.1:{request['port']}/"
            while not (folder / "ready").exists() or (folder / "ready").read_text() != url:
                if plant.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f"gateway startup failed, see {log.name}")
                time.sleep(0.05)
            print(url, flush=True)
            if window:
                window.ready()
            if script:
                operator = subprocess.Popen(
                    command(BASELINE, url, "--items", str(len(request["names"])), "--wait", "45"),
                    cwd=OUT,
                    stdin=subprocess.DEVNULL,
                    stdout=client,
                    stderr=subprocess.STDOUT,
                )
            failure = None
            while plant.poll() is None:
                if window:
                    window.check()
                if assessor is not None and assessor.poll() is not None:
                    failure = "assessor_exit"
                elif request.get("line") and shutil.disk_usage(folder).free < 16 * 2**30:
                    failure = "disk_reserve"
                elif operator and operator.poll() not in (None, 0):
                    failure = "operator_exit"
                elif time.monotonic() > end + 5:
                    failure = "deadline"
                if failure:
                    # run_batch handles SIGINT by flushing a closed, aborted recording.
                    write(folder / "interrupt.json", {"reason": failure, "at_ns": time.monotonic_ns()})
                    plant.send_signal(signal.SIGINT)
                    break
                time.sleep(0.1)
            if plant.wait(timeout=35):
                raise RuntimeError(f"plant failed, see {log.name}")
        finally:
            for child in (operator, plant):
                if child is not None and child.poll() is None:
                    child.kill()
                    child.wait()
    return operator.returncode if operator else None


def published_codes(events):
    """Use publication order, never the exposure timestamp or a retrospective scan history."""
    by_item = {}
    active = None
    frames = {}
    current = set()
    for e in events:
        kind, item = e["kind"], e.get("item_seq")
        if kind == "item_start":
            if active is not None or type(item) is not int or item != len(by_item) + 1:
                raise ValueError("invalid item order")
            active = item
        elif kind == "item_end":
            if active is None or item != active:
                raise ValueError("unmatched item end")
            by_item[item] = sorted(current)
            active = None
            current.clear()
            frames.clear()
        elif active is not None and item == active and kind in ("decode", "scan_public"):
            frame = e["frame_id"]
            if type(frame) is not int or frame <= 0:
                raise ValueError("invalid scan frame")
            if kind == "decode":
                if frame in frames or not isinstance(e["texts"], list):
                    raise ValueError("ambiguous decode")
                frames[frame] = {t for t in e["texts"] if isinstance(t, str) and t}
            elif frame in frames:
                current.update(frames[frame])
    if active is not None:
        raise ValueError("unclosed item")
    return by_item


def check_station_support(session, row, support):
    if (
        row.get("support", False) is not support
        or session.get("support", False) is not support
        or session.get("sim_kwargs", {}).get("support", False) is not support
    ):
        raise ValueError("mixed support history")


def replay_codes(run, plan, rows):
    """Rebuild the prefix of this plan only. Never trust a previous process's cache."""
    codes = set()
    sessions = set()
    support = plan.get("support", False)
    check_support(plan, support)
    if len(rows) > len(plan["segments"]):
        raise ValueError("too many segments")
    for i, row in enumerate(rows):
        group = plan["segments"][i]
        folder = run / f"{i:02d}" / "batch"
        if row["index"] != i or group["index"] != i or Path(row["batch_dir"]) != folder:
            raise ValueError("foreign or reordered segment")
        raw = (folder / "ops.jsonl").read_bytes()
        if hashlib.sha256(raw).hexdigest() != row["ops_sha256"]:
            raise ValueError("handoff digest mismatch")
        prev = "0" * 64
        events = []
        for seq, line in enumerate(raw.splitlines(keepends=True)):
            event = json.loads(line)
            if event["seq"] != seq or event["prev"] != prev:
                raise ValueError("broken ops chain")
            prev = hashlib.sha256(line).hexdigest()
            events.append(event)
        if not events or events[0]["kind"] != "session" or events[-1]["kind"] != "end":
            raise ValueError("segment did not close")
        session = events[0]
        check_station_support(session, row, support)
        if (
            not group["register_sha256"]
            or session["register_sha256"] != group["register_sha256"]
            or session.get("prior_codes") != sorted(codes)
            or not session["challenge"]
            or session["challenge"] in sessions
            or any(e["kind"] in ("session", "end") for e in events[1:-1])
            or hashlib.sha256(session["challenge"].encode()).hexdigest() != row["session_sha256"]
        ):
            raise ValueError("unregistered segment or inconsistent prior codes")
        sessions.add(session["challenge"])
        for texts in published_codes(events).values():
            codes.update(texts)
    return sorted(codes)


def segments(run, plan, args, locked, private, rows, window):
    support = plan.get("support", False)
    if type(support) is not bool or support is not args.support:
        raise ValueError("invalid batch support")
    check_support(plan, support)
    start = time.monotonic()
    seen, sessions = set(), set()
    prior_codes = []
    for g in plan["segments"]:
        i = g["index"]
        smoke = args.mode == "smoke"
        if smoke and i >= 2:
            break
        if args.freeze:
            frozen(args.freeze)
        if any(digest(p) != h for p, h in locked.items()):
            raise ValueError("sealed inputs changed")
        if shutil.disk_usage(run).free < 8 * 1024**3:
            raise OSError("less than 8 GiB free before next segment")
        remaining = 5400 - (time.monotonic() - start)
        timeout = 5 if smoke else remaining
        if timeout <= 0:
            break
        src = run / "prepared" / f"{i:02d}"
        folder = run / f"{i:02d}"
        req = dict(
            names=g["names"],
            line=None,
            input=str(src / "input.json"),
            routes=read(run / "data/routes.json"),
            faults=json.loads(private[src / "faults.json"]),
            port=args.port,
            source=args.source,
            register_sha256=g["register_sha256"],
            seed_sha256=plan["seed_sha256"],
            seen=sorted(seen),
            prior_codes=prior_codes,
            support=support,
            timeout=timeout,
        )
        begin = time.monotonic_ns()
        status = launch(folder, req, args.source == "script" and not smoke, window)
        batch = folder / "batch"
        summary = read(batch / "batch.json")
        ops = batch / "ops.jsonl"
        events = [json.loads(line) for line in ops.read_bytes().splitlines()]
        session = events[0]
        if session.get("line") is not None or session.get("sim_kwargs", {}).get("line") is not None:
            raise ValueError("continuous session in segmented plan")
        if session.get("sim_kwargs", {}).get("support") is not support:
            raise ValueError("station did not attest the requested support configuration")
        if (
            digest(ops) != summary["ops_sha256"]
            or session["challenge"] in sessions
            or (
                session["register_sha256"],
                session["source"],
                session["seed_sha256"],
                session["dt"],
                [p["name"] for p in session["parcels"]],
            )
            != (g["register_sha256"], args.source, plan["seed_sha256"], 0.002, g["names"])
        ):
            raise ValueError("station identity mismatch")
        sessions.add(session["challenge"])
        for e in events:
            if e["kind"] == "command" and isinstance(e["cmd"].get("cmd_id"), str):
                seen.add(e["cmd"]["cmd_id"])
        row = dict(
            index=i,
            support=support,
            batch_dir=str(batch),
            reference_dir=str(src / "reference"),
            start_ns=begin,
            end_ns=time.monotonic_ns(),
            session_sha256=hashlib.sha256(session["challenge"].encode()).hexdigest(),
            ops_sha256=summary["ops_sha256"],
            operator_exit=status,
            interrupt=read(folder / "interrupt.json") if (folder / "interrupt.json").exists() else None,
            link_lost=any(e["kind"] == "estop" and e.get("reason") == "link_lost" for e in events),
            opened=summary["items"],
            end_reason=summary["end_reason"],
        )
        if args.source != "script":
            # A path reserved for independent post-run evidence. Never synthesize it from ops.
            row["evidence"] = str(run / "evidence" / f"{i:02d}.json")
        prior_codes = replay_codes(run, plan, [*rows, row])
        rows.append(row)
        write(folder / "handoff.json", row)
        # A stuck item cannot be removed by software. Preserve its failed segment and
        # continue the remaining independent loads. Never retry or renumber one.
        if not smoke and summary["end_reason"] not in ("complete", "idle"):
            if not row["interrupt"] or row["interrupt"]["reason"] != "operator_exit":
                break


def capture_size(plant, summary):
    """Measure the actual line after close. Read ZIP directories only, never decompress trajectories."""
    steps = plant / "telemetry/steps"
    compressed = raw = 0
    for file in steps.glob("*.npz"):
        compressed += file.stat().st_size
        with zipfile.ZipFile(file) as archive:
            raw += sum(member.file_size for member in archive.infolist())
    if not compressed or not raw:
        raise ValueError("missing trajectory")
    return dict(
        steps=summary["steps"],
        wall_s=summary["wall_s"],
        simulation_s=summary["t_sim"],
        compressed_npz_bytes=compressed,
        uncompressed_npy_bytes=raw,
        compression_ratio=raw / compressed,
        frame_bytes=sum(p.stat().st_size for p in (plant / "frames").rglob("*") if p.is_file()),
        capture_bytes=sum(p.stat().st_size for p in plant.rglob("*") if p.is_file()),
    )


def continuous(run, plan, args, locked, faults, *, assessor=None):
    """Exactly one process and one gateway session. No segment loop or previous history."""
    support = plan.get("support", False)
    check_support(plan, args.support)
    sealed = assessor is not None
    if (
        args.line != LINE
        or args.source != "script"
        or bool(args.freeze) != sealed
        or plan["split"] != ("unseen" if sealed else "dev")
    ):
        raise ValueError("continuous source or split mismatch")
    src = run / "prepared"
    check_order(plan, [p["name"] for p in read(src / "input.json")["parcels"]], LINE)
    if any(digest(p) != h for p, h in locked.items()):
        raise ValueError("sealed inputs changed")
    req = dict(
        names=plan["order"],
        input=str(src / "input.json"),
        routes=read(src / "routes.json" if sealed else run / "data/routes.json"),
        faults=faults,
        port=args.port,
        source=args.source,
        register_sha256=plan["register_sha256"],
        seed_sha256=plan["seed_sha256"],
        seen=[],
        prior_codes=[],
        support=support,
        line=plan["line"],
        timeout=5400,
    )
    folder = run / "line"
    status = launch(folder, req, True, assessor=assessor)
    plant = folder / "batch"
    summary = read(plant / "batch.json")
    write(run / "capture-size.json", capture_size(plant, summary))
    ops = plant / "ops.jsonl"
    with ops.open("rb") as stream:
        session = json.loads(next(stream))
        last = session
        for line in stream:
            event = json.loads(line)
            if event["kind"] == "session" or last["kind"] == "end":
                raise ValueError("multiple sessions in continuous recording")
            last = event
    check_station_support(session, {"support": support}, support)
    if (
        digest(ops) != summary["ops_sha256"]
        or session["kind"] != "session"
        or last["kind"] != "end"
        or last["manifest_sha256"] != summary["telemetry_manifest_sha256"]
        or last["step"] != summary["steps"]
        or last["reason"] != summary["end_reason"]
        or session["sim_kwargs"].get("support") is not support
        or session.get("line") != LINE
        or session["sim_kwargs"].get("line") != LINE
        or summary.get("line") != LINE
        or summary.get("support") is not support
        or session.get("prior_codes") != []
        or session["source"] != "script"
        or session["dt"] != 0.002
        or session["clock"] != "continuous"
        or session["realtime"] != 1
        or session["register_sha256"] != plan["register_sha256"]
        or session["seed_sha256"] != plan["seed_sha256"]
        or [p["name"] for p in session["parcels"]] != plan["order"]
    ):
        raise ValueError("continuous station identity mismatch")
    write(
        run / "session.json",
        dict(
            line=LINE,
            support=support,
            batch_id=plan["batch_id"],
            register_sha256=plan["register_sha256"],
            source=args.source,
            session_sha256=hashlib.sha256(session["challenge"].encode()).hexdigest(),
            ops_sha256=summary["ops_sha256"],
            operator_exit=status,
            opened=summary["items"],
            end_reason=summary["end_reason"],
        ),
    )
    return status == 0 and summary["end_reason"] == "complete" and summary["items"] == 30 and summary["valid"]


def receive_ticket(stream, timeout=300):
    """Bound both time and length, including a sender stalled partway through a line."""
    until = time.monotonic() + timeout
    raw = bytearray()
    while len(raw) < 65536:
        remaining = until - time.monotonic()
        if remaining <= 0 or not select.select([stream], [], [], remaining)[0]:
            raise TimeoutError("assessment handshake timed out")
        chunk = os.read(stream.fileno(), 65536 - len(raw))
        if not chunk:
            raise EOFError("assessment closed before registration")
        raw.extend(chunk)
        if b"\n" in chunk:
            if raw.count(b"\n") != 1 or not raw.endswith(b"\n"):
                break
            try:
                ticket = json.loads(raw)
            except (ValueError, UnicodeError):
                break
            if isinstance(ticket, dict) and ticket.keys() == {"batch_id", "register_sha256", "faults"}:
                return ticket
            break
    raise ValueError("invalid assessment envelope")


def validate_ticket(plan, ticket, commit):
    if (
        plan["split"] != "unseen"
        or plan["source"] != "script"
        or plan["clock"] != "continuous"
        or plan["line"] != LINE
        or plan["replicate"] is not None
        or plan["code"]["commit"] != commit
        or plan["code"]["dirty"] is not False
        or not re.fullmatch("[A-Za-z0-9_-]+", plan["batch_id"])
        or any(plan[k] != ticket[k] for k in ("register_sha256", "batch_id"))
        or not all(re.fullmatch("[0-9a-f]{64}", plan[k]) for k in ("register_sha256", "seed_sha256", "truth_sha256"))
    ):
        raise ValueError("sealed registration mismatch")
    faults = ticket["faults"]
    if (
        not isinstance(faults, dict)
        or not faults.keys() <= set(plan["order"])
        or hashlib.sha256(json.dumps(faults, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
        != plan["faults_sha256"]
        or any(
            f not in (dict(kind="air_cut", rise_m=0.1), dict(kind="leak", rise_m=0.1, leak_extra=400.0))
            for f in faults.values()
        )
    ):
        raise ValueError("invalid plant payload")


def seal_receipt(run, plan):
    plant = run / "line/batch"
    batch_file = plant / "batch.json"
    summary = read(batch_file)
    session = read(run / "session.json")
    ops = digest(plant / "ops.jsonl")
    manifest = digest(plant / "telemetry/manifest.json")
    if (
        session["batch_id"] != plan["batch_id"]
        or session["register_sha256"] != plan["register_sha256"]
        or ops != session["ops_sha256"]
        or ops != summary["ops_sha256"]
        or manifest != summary["telemetry_manifest_sha256"]
    ):
        raise ValueError("unsealed recording")
    return dict(
        batch_id=plan["batch_id"],
        register_sha256=plan["register_sha256"],
        batch_sha256=digest(batch_file),
        ops_sha256=ops,
        manifest_sha256=manifest,
    )


def sealed_run(run, args):
    if (
        args.mode != "run"
        or args.line != LINE
        or args.source != "script"
        or args.window
        or args.prompt
        or not re.fullmatch("[0-9a-f]{40}", args.freeze or "")
    ):
        raise ValueError("sealed mode requires one frozen continuous baseline")
    frozen(args.freeze)
    src = run / "prepared"
    registry = OUT / "registry"
    prompt = run / "prompt"
    prompt.write_bytes(BASELINE.read_bytes())
    cmd = command(
        "evaluation/prepare.py",
        "--sealed-stdin",
        "--line",
        LINE,
        "--out",
        src,
        "--registry",
        registry,
        "--source",
        args.source,
        "--prompt-sha256",
        digest(prompt),
        "--freeze-tag",
        args.freeze,
    )
    if args.support:
        cmd.append("--support")
    write(
        run / "intent.json",
        dict(
            commit=args.freeze,
            line=LINE,
            source=args.source,
            support=args.support,
            prompt_sha256=digest(prompt),
            total=30,
        ),
    )
    proc = subprocess.Popen(
        cmd, cwd=run, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0
    )
    try:
        ticket = receive_ticket(proc.stdout)
        plan = read(src / "plan.json")
        validate_ticket(plan, ticket, args.freeze)
        check_order(plan, [p["name"] for p in read(src / "input.json")["parcels"]], LINE)
        capacity(read(src / "input.json")["parcels"], placed=True)
        reg = registry / (plan["batch_id"] + ".json")
        record = read(reg)
        check_support(plan, args.support, record)
        if (
            digest(reg) != plan["register_sha256"]
            or record != {k: v for k, v in plan.items() if k != "register_sha256"}
            or digest(src / "input.json") != plan["input_sha256"]
            or digest(src / "routes.json") != plan["routes_sha256"]
            or digest(prompt) != plan["prompt_sha256"]
            or digest(BASELINE) != digest(prompt)
            or any(p.name in {"faults.json", "truth.json"} for p in src.rglob("*"))
        ):
            raise ValueError("inconsistent sealed inputs")
        check_reference(src / "reference", record["reference_digest"])
        locked = {p: digest(p) for p in [reg, prompt, BASELINE, run / "intent.json", *src.rglob("*")] if p.is_file()}
        write(run / "lock.json", dict(register_sha256=digest(reg), sha256={str(p): v for p, v in locked.items()}))
        locked[run / "lock.json"] = digest(run / "lock.json")
        frozen(args.freeze)
        if proc.poll() is not None:
            raise EOFError("assessment ended before start")
        complete = continuous(run, plan, args, locked, ticket["faults"], assessor=proc)
        frozen(args.freeze)
        if any(digest(p) != v for p, v in locked.items()):
            raise ValueError("sealed run inputs changed")
        receipt = seal_receipt(run, plan)
        write(run / "seal.json", receipt)
        proc.stdin.write(json.dumps(receipt).encode() + b"\n")
        proc.stdin.close()
        if (
            proc.wait(timeout=7200)
            or proc.stdout.read(1)
            or read(run / "grade/report.json")["batch_id"] != plan["batch_id"]
        ):
            raise RuntimeError("sealed assessment failed")
        return int(not complete)
    except BaseException as exc:
        write(run / "failure.json", dict(failed=True, stage=type(exc).__name__, total=30))
        raise
    finally:
        proc.stdout.close()
        if not proc.stdin.closed:
            proc.stdin.close()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def display_span(samples, challenge):
    expected = hashlib.sha256(challenge.encode()).hexdigest()
    if not samples or any(s["session"] != expected or not math.isfinite(s["ms"]) for s in samples):
        raise ValueError("display session changed")
    for a, b in zip(samples, samples[1:], strict=False):
        if not 0 < b["ms"] - a["ms"] <= 3000 or b["frame"] <= a["frame"]:
            raise ValueError("display stalled")
    span = (samples[-1]["ms"] - samples[0]["ms"]) / 1000
    if span < 600:
        raise ValueError("short display interval")
    return span


def load_clock(folder, verified, reference, steps, a4):
    import numpy as np

    summary = verified["summary"]
    if (
        not verified["ok"]
        or verified["physics_benchmark"] != "pass"
        or verified["reference_digest"] != reference
        or summary["realtime_guard_tripped"] is not False
        or verified["steps_replayed"] != summary["steps"] - 1
        or summary["last_step"] != steps
        or summary["first_step"] != 0
        or summary["steps"] != steps + 1
    ):
        raise ValueError("incomplete or invalid physics stream")
    start = None
    count = 0
    worst = 0
    for path in sorted(folder.glob("*.npz")):
        with np.load(path, allow_pickle=False) as data:
            wall, sim = data["t_wall_ns"], data["t_sim"]
            if start is None:
                start = int(wall[0])
            seconds = (wall - start) / 1e9
            worst = max(worst, float(np.abs(seconds - sim).max()))
            elapsed = float(seconds[-1])
            duration = float(sim[-1])
            count += len(wall)
    if (
        count != steps + 1
        or not elapsed > 0
        or not 0.99 <= duration / elapsed <= 1.01
        or not worst <= 0.5
        or (a4 and elapsed < 600)
    ):
        raise ValueError("clock outside real-time limits")
    return dict(rows=count, wall_s=elapsed, sim_s=duration, ratio=duration / elapsed, max_abs_lag_s=worst)


def execute(run, args):
    if args.line and args.mode != "layout":
        preflight(run, 5 - args.replicate if args.mode == "series" else 1)
    if args.mode == "run" and shutil.disk_usage(run).free < 24 * 1024**3:
        raise OSError("need 24 GiB free before starting a run")
    if args.freeze is not None:
        return sealed_run(run, args)
    registry = run / "registry"
    plan = prepare(run, args, registry)
    if args.mode == "layout":
        return 0
    if args.source != "script":
        (run / "evidence").mkdir()
    truth = run / "data/truth/truth.json"
    fault_paths = [run / "prepared/faults.json"] if args.line else sorted((run / "prepared").glob("*/faults.json"))
    private = {p: p.read_bytes() for p in [truth, *fault_paths]}
    files = [run / "prompt", BASELINE]
    if args.support:
        files.extend([ROOT / "evaluation/support_audit.py", ROOT / "sim/support.py"])
    if args.window:
        files.append(ROOT / "cockpit/window.swift")
    for root in (run / "data", run / "prepared", registry):
        files.extend(p for p in root.rglob("*") if p.is_file())
    locked = {p: digest(p) for p in files if p not in private}
    write(
        run / "lock.json",
        dict(
            mode=args.mode,
            support=args.support,
            port=args.port,
            window=args.window,
            result_hold=args.result_hold,
            code_history="scan_public/v1",
            line=args.line,
            plan_sha256=plan.get("plan_sha256"),
            register_sha256=plan.get("register_sha256"),
            sha256={str(p): digest(p) for p in files},
            start_ns=time.monotonic_ns(),
        ),
    )
    locked[run / "lock.json"] = digest(run / "lock.json")
    rows = []
    completed = False
    window = Window(args.port, args.result_hold) if args.window else None
    try:
        for p in private:
            p.unlink()
        try:
            if args.line:
                completed = continuous(run, plan, args, locked, json.loads(private[run / "prepared/faults.json"]))
            else:
                segments(run, plan, args, locked, private, rows, window)
        finally:
            if window:
                window.close(len(rows) == len(plan["segments"]) and rows[-1]["end_reason"] == "complete")
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
        write(run / "failure.json", {"failure": str(exc), "completed_handoffs": len(rows)})
        if not args.line and len(rows) == len(plan["segments"]):
            raise
    finally:
        for p, body in private.items():
            if not p.exists():
                p.write_bytes(body)
    if any(digest(p) != h for p, h in locked.items()) or any(p.read_bytes() != body for p, body in private.items()):
        raise ValueError("sealed inputs changed")
    if args.line:
        result = subprocess.run(
            command(
                "evaluation/grade.py",
                "grade",
                run / "line/batch",
                "--truth",
                truth,
                "--registry",
                registry,
                "--reference",
                run / "prepared/reference",
                "--out",
                run / "grade",
            ),
            cwd=run,
        )
        return result.returncode or int(not completed)
    index = run / "segments.json"
    write(index, dict(mode="segmented", support=args.support, plan_sha256=plan["plan_sha256"], segments=rows))
    if args.mode == "smoke":
        return int(len(rows) != 2 or any(r["end_reason"] != "batch_timeout" for r in rows))
    result = subprocess.run(
        command(
            "evaluation/grade.py", "grade-plan", index, "--truth", truth, "--registry", registry, "--out", run / "grade"
        ),
        cwd=run,
    )
    return result.returncode or int(
        len(rows) != len(plan["segments"]) or any(r["end_reason"] != "complete" for r in rows)
    )


def series(root, args):
    """All five planned attempts stay in the record, including any never reached."""
    if args.freeze is not None or args.source != "script" or args.line != LINE:
        raise ValueError("only continuous development scripts may run a series")
    ids = list(range(5))
    sources = {
        p: digest(p)
        for name in ("runner", "sim", "cockpit", "perception", "evaluation", "telemetry")
        for p in (ROOT / name).glob("*.py")
    }
    if args.prompt:
        sources[args.prompt] = digest(args.prompt)
    write(
        root / "schedule.json",
        dict(
            line=LINE,
            source="script",
            split="dev",
            support=args.support,
            replicates=ids,
            seed_sha256=[replicate_digest(i) for i in ids],
            source_sha256={str(p): v for p, v in sources.items()},
            normal=100,
            abnormal=50,
            total=150,
        ),
    )
    sources[root / "schedule.json"] = digest(root / "schedule.json")
    records = [dict(replicate=i, state="not_started") for i in ids]
    try:
        for i in ids:
            if any(digest(p) != v for p, v in sources.items()):
                raise ValueError("series inputs changed before attempt")
            folder = root / f"dev-{i}"
            folder.mkdir()
            records[i]["state"] = "started"
            options = argparse.Namespace(**{**vars(args), "replicate": i})
            try:
                code = execute(folder, options)
                if any(digest(p) != v for p, v in sources.items()):
                    raise ValueError("series inputs changed during attempt")
            except BaseException as exc:
                records[i].update(state="aborted", error=type(exc).__name__)
                write(folder / "attempt.json", records[i])
                raise
            report = folder / "grade/report.json"
            records[i].update(state="ended", exit=code, report_sha256=digest(report) if report.is_file() else None)
            write(folder / "attempt.json", records[i])
    finally:
        write(root / "attempts.json", dict(total=150, attempts=records))
    return int(any(r.get("exit") != 0 or not r.get("report_sha256") for r in records))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["layout", "smoke", "run", "series", "capacity"])
    parser.add_argument("--line", choices=[LINE])
    parser.add_argument("--input", type=Path, help="public station input for offline capacity only")
    parser.add_argument("--source", choices=["script", "human", "skydive"], default="script")
    parser.add_argument("--port", type=int, default=18791)
    parser.add_argument("--prompt", type=Path)
    parser.add_argument("--support", action="store_true", help="use support forks throughout this batch")
    parser.add_argument("--window", action="store_true", help="one local Chrome app for the whole segmented run")
    parser.add_argument("--result-hold", type=float, default=5, help="seconds to retain the final window before EOF")
    parser.add_argument("--freeze", help="sealed continuous script only, full clean HEAD, assessor generates seed")
    args = parser.parse_args()
    if args.mode == "capacity":
        if not args.input or args.window or args.freeze:
            parser.error("capacity needs only --input station_input.json")
        print(json.dumps(capacity(read(args.input)["parcels"]), indent=2))
        return 0
    if args.input or (args.mode == "series" and args.line != LINE):
        parser.error("series requires --line continuous30_v1 and --input is for capacity only")
    if args.line and (args.window or args.source != "script" or args.mode == "smoke"):
        parser.error("continuous line requires script layout, run or series")
    args.replicate = 0
    if not 0 <= args.result_hold <= 600:
        parser.error("--result-hold must be between 0 and 600 seconds")
    if args.window and (
        args.source == "script"
        or args.mode != "run"
        or sys.platform != "darwin"
        or not Path("/Applications/Google Chrome.app").is_dir()
    ):
        parser.error("--window requires a non-script run and Chrome on macOS")
    if (
        args.freeze is not None
        and (args.mode != "run" or args.line != LINE or args.prompt)
        or not 1024 <= args.port <= 65535
    ):
        parser.error("invalid freeze mode or port")
    if args.source != "script" and not args.prompt or args.mode == "smoke" and args.source != "script":
        parser.error("non-script requires --prompt and cannot smoke test")
    os.umask(0o077)
    OUT.mkdir(exist_ok=True)
    with (OUT / "active").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run = OUT / f"{args.mode}-{time.time_ns()}"
        run.mkdir()
        print(run, flush=True)
        return series(run, args) if args.mode == "series" else execute(run, args)


if __name__ == "__main__":
    sys.exit(main())
