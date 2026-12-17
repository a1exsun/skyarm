"""Serial segmented SkyArm runs. Re-entry is deliberately unsupported."""

import argparse
import fcntl
import hashlib
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runner/out"
BASELINE = ROOT / "cockpit/baseline.py"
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
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, obj):
    with path.open("x") as stream:
        json.dump(obj, stream, indent=1)


def check_order(plan, names):
    groups = plan["segments"]
    if len(names) != 30 or len(set(names)) != 30 or plan["order"] != names:
        raise ValueError("expected exactly 30 different registered parcels in input order")
    if any(g["index"] != i or not 1 <= len(g["names"]) <= 3 for i, g in enumerate(groups)):
        raise ValueError("bad segment number or size")
    if [n for g in groups for n in g["names"]] != names:
        raise ValueError("missing, repeated or reordered parcel")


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
    if any("support" in g for g in plan["segments"]):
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


def prepare(run, args, registry):
    data, prepared = run / "data", run / "prepared"
    generate = ["dev"]
    extra = []
    if args.freeze:
        frozen(args.freeze)
        ledger = OUT / "seeds.jsonl"
        generate = ["unseen", "--ledger", ledger, "--freeze-tag", args.freeze]
        extra = ["--seed-ledger", ledger]
    if args.mode == "layout":
        extra = ["--layout-only"]
    if args.support:
        extra.append("--support")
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
    check_order(plan, [p["name"] for p in read(station)["parcels"]])
    if (plan["source"], plan["split"], plan["clock"]) != (
        args.source,
        "unseen" if args.freeze else "dev",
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
    if args.mode != "layout":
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


def launch(folder, request, script, window=None):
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
                if operator and operator.poll() not in (None, 0):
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


def execute(run, args):
    if args.mode == "run" and shutil.disk_usage(run).free < 24 * 1024**3:
        raise OSError("need 24 GiB free before starting a run")
    registry = OUT / "registry" if args.freeze else run / "registry"
    plan = prepare(run, args, registry)
    if args.mode == "layout":
        return 0
    if args.source != "script":
        (run / "evidence").mkdir()
    truth = run / "data/truth/truth.json"
    private = {p: p.read_bytes() for p in [truth, *sorted((run / "prepared").glob("*/faults.json"))]}
    files = [run / "prompt", BASELINE]
    if args.support:
        files.extend([ROOT / "evaluation/support_audit.py", ROOT / "sim/support.py"])
    if args.window:
        files.append(ROOT / "cockpit/window.swift")
    for root in (run / "data", run / "prepared", registry):
        files.extend(p for p in root.rglob("*") if p.is_file())
    if args.freeze:
        files.append(OUT / "seeds.jsonl")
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
            plan_sha256=plan["plan_sha256"],
            sha256={str(p): digest(p) for p in files},
            start_ns=time.monotonic_ns(),
        ),
    )
    locked[run / "lock.json"] = digest(run / "lock.json")
    rows = []
    window = Window(args.port, args.result_hold) if args.window else None
    try:
        for p in private:
            p.unlink()
        try:
            segments(run, plan, args, locked, private, rows, window)
        finally:
            if window:
                window.close(len(rows) == len(plan["segments"]) and rows[-1]["end_reason"] == "complete")
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
        write(run / "failure.json", {"failure": str(exc), "completed_handoffs": len(rows)})
        if len(rows) == len(plan["segments"]):
            raise
    finally:
        for p, body in private.items():
            if not p.exists():
                p.write_bytes(body)
    if args.freeze:
        frozen(args.freeze)
    if any(digest(p) != h for p, h in locked.items()) or any(p.read_bytes() != body for p, body in private.items()):
        raise ValueError("sealed inputs changed")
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["layout", "smoke", "run"])
    parser.add_argument("--source", choices=["script", "human", "skydive"], default="script")
    parser.add_argument("--port", type=int, default=18791)
    parser.add_argument("--prompt", type=Path)
    parser.add_argument("--support", action="store_true", help="use support forks throughout this batch")
    parser.add_argument("--window", action="store_true", help="one local Chrome app for the whole segmented run")
    parser.add_argument("--result-hold", type=float, default=5, help="seconds to retain the final window before EOF")
    parser.add_argument("--freeze", help="full clean HEAD commit, unseen seed hex on stdin")
    args = parser.parse_args()
    if not 0 <= args.result_hold <= 600:
        parser.error("--result-hold must be between 0 and 600 seconds")
    if args.window and (
        args.source == "script"
        or args.mode != "run"
        or sys.platform != "darwin"
        or not Path("/Applications/Google Chrome.app").is_dir()
    ):
        parser.error("--window requires a non-script run and Chrome on macOS")
    if args.freeze and args.mode != "run" or not 1024 <= args.port <= 65535:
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
        return execute(run, args)


if __name__ == "__main__":
    sys.exit(main())
