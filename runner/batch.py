"""Serial segmented SkyArm runs. Re-entry is deliberately unsupported."""

import argparse
import fcntl
import hashlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runner/out"
BASELINE = ROOT / "cockpit/baseline.py"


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
        if any(plan[k] != v for k, v in registered.items() if k != "segments"):
            raise ValueError("plan differs from registration")
        for group, original in zip(plan["segments"], registered["segments"], strict=True):
            if any(group[k] != v for k, v in original.items()):
                raise ValueError("segment differs from registration")
            reg = registry / (group["batch_id"] + ".json")
            record = read(reg)
            if (
                digest(reg) != group["register_sha256"]
                or not record["reference_digest"]
                or record["items"] != group["names"]
                or record["segment"] != group["index"]
                or record["plan_sha256"] != plan["plan_sha256"]
            ):
                raise ValueError("missing registration or reference")
    return plan


def launch(folder, request, script):
    folder.mkdir()
    operator = None
    with (folder / "plant.log").open("xb") as log, (folder / "operator.log").open("xb") as client:
        plant = subprocess.Popen(
            command("runner/segment.py"), cwd=folder, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT
        )
        try:
            with plant.stdin:
                plant.stdin.write(json.dumps(request).encode())
            deadline = time.monotonic() + 60
            url = f"http://127.0.0.1:{request['port']}/"
            while not (folder / "ready").exists() or (folder / "ready").read_text() != url:
                if plant.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f"gateway startup failed, see {log.name}")
                time.sleep(0.05)
            print(url, flush=True)
            if script:
                operator = subprocess.Popen(
                    command(BASELINE, url, "--items", str(len(request["names"]))),
                    cwd=OUT,
                    stdin=subprocess.DEVNULL,
                    stdout=client,
                    stderr=subprocess.STDOUT,
                )
            if plant.wait(timeout=request["timeout"] + 120):
                raise RuntimeError(f"plant failed, see {log.name}")
        finally:
            for child in (operator, plant):
                if child is not None and child.poll() is None:
                    child.kill()
                    child.wait()
    return operator.returncode if operator else None


def segments(run, plan, args, locked, private):
    start = time.monotonic()
    seen, sessions = set(), set()
    rows = []
    for g in plan["segments"]:
        i = g["index"]
        smoke = args.mode == "smoke"
        if smoke and i >= 2:
            break
        if args.freeze:
            frozen(args.freeze)
        if any(digest(p) != h for p, h in locked.items()):
            raise ValueError("sealed inputs changed")
        timeout = 5 if smoke else 5400 - (time.monotonic() - start)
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
            timeout=timeout,
        )
        begin = time.monotonic_ns()
        status = launch(folder, req, args.source == "script" and not smoke)
        batch = folder / "batch"
        summary = read(batch / "batch.json")
        ops = batch / "ops.jsonl"
        events = [json.loads(line) for line in ops.read_bytes().splitlines()]
        session = events[0]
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
            batch_dir=str(batch),
            reference_dir=str(src / "reference"),
            start_ns=begin,
            end_ns=time.monotonic_ns(),
            session_sha256=hashlib.sha256(session["challenge"].encode()).hexdigest(),
            ops_sha256=summary["ops_sha256"],
            operator_exit=status,
            end_reason=summary["end_reason"],
        )
        rows.append(row)
        write(folder / "handoff.json", row)
        # A stuck item cannot be removed by software. Preserve its failed segment and
        # continue the remaining independent loads. Never retry or renumber one.
        if not smoke and summary["end_reason"] not in ("complete", "idle"):
            break
    return rows


def execute(run, args):
    registry = OUT / "registry" if args.freeze else run / "registry"
    plan = prepare(run, args, registry)
    if args.mode == "layout":
        return 0
    truth = run / "data/truth/truth.json"
    private = {p: p.read_bytes() for p in [truth, *sorted((run / "prepared").glob("*/faults.json"))]}
    files = [run / "prompt", BASELINE]
    for root in (run / "data", run / "prepared", registry):
        files.extend(p for p in root.rglob("*") if p.is_file())
    if args.freeze:
        files.append(OUT / "seeds.jsonl")
    locked = {p: digest(p) for p in files if p not in private}
    write(
        run / "lock.json",
        dict(
            mode=args.mode,
            port=args.port,
            plan_sha256=plan["plan_sha256"],
            sha256={str(p): digest(p) for p in files},
            start_ns=time.monotonic_ns(),
        ),
    )
    locked[run / "lock.json"] = digest(run / "lock.json")
    try:
        for p in private:
            p.unlink()
        rows = segments(run, plan, args, locked, private)
    finally:
        for p, body in private.items():
            if not p.exists():
                p.write_bytes(body)
    if args.freeze:
        frozen(args.freeze)
    if any(digest(p) != h for p, h in locked.items()) or any(p.read_bytes() != body for p, body in private.items()):
        raise ValueError("sealed inputs changed")
    index = run / "segments.json"
    write(index, dict(mode="segmented", plan_sha256=plan["plan_sha256"], segments=rows))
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
    parser.add_argument("--freeze", help="full clean HEAD commit, unseen seed hex on stdin")
    args = parser.parse_args()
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
