"""One-shot script assessment. Only the plant ticket crosses the private output pipe."""

import json
import os
import re
import secrets
import select
import stat
import sys
import time
from pathlib import Path

import dataset
import grade

ROOT = grade.ROOT
BASE = ROOT / "runner/out"
REGISTRY = BASE / "registry"
LEDGER = ROOT / "evaluation/out/sealed-ledger"
sha = grade.sha256_bytes


def require(ok):
    if not ok:
        raise ValueError("sealed assessment rejected")


def write(path, data):
    with path.open("xb") as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())


def encoded(data):
    return json.dumps(data, sort_keys=True, separators=(",", ":")).encode()


def read(path):
    require(path == path.resolve() and path.is_file() and path.stat().st_nlink == 1)
    return path.read_bytes()


def check_options(a):
    require(a["source"] == "script" and a["line"] == grade.LINE and type(a["support"]) is bool)
    require(a["dataset_dir"] is None and a["seed_ledger"] is None and a["layout_only"] is False)
    require(re.fullmatch("[a-f0-9]{40}", a["freeze_tag"] or ""))
    require(re.fullmatch("[a-f0-9]{64}", a["prompt_sha256"]))


def frozen(commit):
    code = grade._code()
    require(code["commit"] == commit and code["dirty"] is False)


def reserve(root, commit, source, prompt):
    slot = root / source / commit
    require(slot.resolve() == slot)
    slot.mkdir(mode=0o700, parents=True, exist_ok=False)
    write(slot / "running.json", encoded(dict(commit=commit, source=source, prompt_sha256=prompt, total=30)))
    return slot


def receipt(fd, timeout):
    deadline = time.monotonic() + timeout
    raw = bytearray()
    while len(raw) < 4096:
        left = deadline - time.monotonic()
        if left <= 0 or not select.select([fd], [], [], left)[0]:
            raise TimeoutError
        chunk = os.read(fd, 4096 - len(raw))
        if not chunk:
            require(raw.endswith(b"\n") and raw.count(b"\n") == 1)
            pairs = json.loads(raw, object_pairs_hook=list)
            require(isinstance(pairs, list) and len(pairs) == 5 and len(dict(pairs)) == 5 and raw.startswith(b"{"))
            return dict(pairs)
        raw.extend(chunk)
    raise ValueError("oversized seal")


def verify(run, plan, reply, registry, truth):
    batch = run / "line/batch"
    summary = read(batch / "batch.json")
    ops = read(batch / "ops.jsonl")
    manifest = read(batch / "telemetry/manifest.json")
    ident = dict(batch_id=plan["batch_id"], register_sha256=plan["register_sha256"])
    require(reply == dict(ident, batch_sha256=sha(summary), ops_sha256=sha(ops), manifest_sha256=sha(manifest)))
    reg = read(registry / (plan["batch_id"] + ".json"))
    require(sha(reg) == plan["register_sha256"] and dict(json.loads(reg), **ident) == plan)
    session = json.loads(read(run / "session.json"))
    require(all(session[k] == v for k, v in ident.items()) and session["ops_sha256"] == sha(ops))
    info, errors = grade.integrity(batch, truth, registry, False)
    require(not errors and info["register"] == json.loads(reg))
    start, end = info["ops"][0], info["ops"][-1]
    require(
        start["seed_sha256"] == plan["seed_sha256"] and session["session_sha256"] == sha(start["challenge"].encode())
    )
    require(session["operator_exit"] == 0 and session["opened"] == 30 and session["end_reason"] == "complete")
    require(start["sim_kwargs"]["support"] is plan.get("support", False))
    require(start["identity"]["git_commit"] == plan["code"]["commit"] and start["identity"]["dirty_paths"] == [])
    require(start["identity"]["purpose"] == "frozen_candidate")
    data = json.loads(summary)
    require(data["ops_sha256"] == sha(ops) and data["telemetry_manifest_sha256"] == sha(manifest))
    require(data["steps"] == end["step"] and data["items"] == 30 and data["end_reason"] == "complete")
    require(data["valid"] is True and data["ops_lines"] == len(info["ops"]))
    require(
        all(
            r["line"] == grade.LINE and r["source"] == "script" and r["support"] is plan.get("support", False)
            for r in (data, session)
        )
    )
    man = info["manifest"]
    require(
        man["complete"] is True
        and man["dt"] == 0.002
        and man["git"]["commit"] == plan["code"]["commit"]
        and man["git"]["dirty"] is False
    )
    return batch


def prepare_ticket(out, slot, a, seed):
    commit = a["freeze_tag"]
    commitment = sha(commit.encode() + seed)
    binding = dict(frozen_commit=commit, source=a["source"], seed_commitment=commitment)
    ledger = slot / "seed.jsonl"
    dataset.ledger_line(ledger, dict(binding, kind="unseen_seed"))
    out.mkdir(mode=0o700)
    truth = dataset.build(seed, out, "unseen", commitment, persist_truth=False)
    raw = (json.dumps(truth, indent=1, ensure_ascii=False) + "\n").encode()
    dataset.ledger_line(ledger, dict(binding, kind="unseen_truth", truth_sha256=sha(raw)))
    station = out / "station"
    names = [it["name"] for it in truth["items"]]
    parcels = dataset.to_parcels(station, names, line=grade.LINE)
    source = read(station / "station_input.json")
    require(sha(source) == truth["station_input_sha256"] and sha(read(out / "routes.json")) == truth["routes_sha256"])
    specs = json.loads(source)["parcels"]
    require([s["name"] for s in specs] == names)
    for spec, p in zip(specs, parcels, strict=True):
        spec["pos"] = p.pos
        for lab, want in zip(spec["labels"], truth["label_png_sha256"][p.name], strict=True):
            path = station / lab["png"]
            require(path.is_relative_to(station) and sha(read(path)) == want)
            lab["png"] = str(path)
    inputs = encoded(dict(parcels=specs))
    write(out / "input.json", inputs)
    faults = grade.fault_spec(truth, names)
    hashes = dict(input_sha256=sha(inputs), faults_sha256=sha(encoded(faults)))
    digest = grade.build_reference(station, names, out / "reference", support=a["support"], line=grade.LINE)
    key, path = grade.register(
        raw,
        a["source"],
        "continuous",
        REGISTRY,
        reference_digest=digest,
        seed_ledger=ledger,
        support=a["support"],
        line=grade.LINE,
        prompt_sha256=a["prompt_sha256"],
        sealed_inputs=hashes,
    )
    plan = dict(json.loads(read(path)), register_sha256=key)
    write(out / "plan.json", encoded(plan))
    ticket = dict(batch_id=plan["batch_id"], register_sha256=key, faults=faults)
    write(slot / "registered.json", encoded(dict(batch_id=plan["batch_id"], register_sha256=key)))
    return ticket, plan, dict(truth, _path=raw)


def check_registration(registry, commit, source, expected=None):
    ids = []
    for row in grade.read_ledger(registry):
        if row["source"] == source and row["split"] == "unseen":
            rec = json.loads(read(registry / (row["id"] + ".json")))
            if rec["code"]["commit"] == commit:
                ids.append(row["register_sha256"])
    require(ids == ([] if expected is None else [expected]))


def check_slot(slot, plan, raw):
    commit = plan["code"]["commit"]
    require(
        read(slot / "running.json")
        == encoded(dict(commit=commit, source=plan["source"], prompt_sha256=plan["prompt_sha256"], total=30))
    )
    require(
        read(slot / "registered.json")
        == encoded(dict(batch_id=plan["batch_id"], register_sha256=plan["register_sha256"]))
    )
    path = slot / "seed.jsonl"
    records = [json.loads(line) for line in read(path).splitlines()]
    require(len(records) == 2 and all(r["source"] == plan["source"] for r in records))
    require(grade.seed_record(plan, sha(raw), path) == commit)


def run_once(a, out, slot):
    run = out.parent
    seed = secrets.token_bytes(32)
    ticket, plan, truth = prepare_ticket(out, slot, a, seed)
    locked = {p: sha(read(p)) for p in out.rglob("*") if p.is_file()}
    require(not any(p.name in {"truth.json", "faults.json"} for p in locked))
    check_registration(REGISTRY, a["freeze_tag"], a["source"], plan["register_sha256"])
    check_slot(slot, plan, truth["_path"])
    locked.update({p: sha(read(p)) for p in slot.iterdir()})
    frozen(a["freeze_tag"])
    sys.stdout.buffer.write(encoded(ticket) + b"\n")
    sys.stdout.buffer.flush()
    reply = receipt(sys.stdin.fileno(), grade.RULES["batch_timeout_s"] + 300)
    frozen(a["freeze_tag"])
    require(all(sha(read(p)) == h for p, h in locked.items()))
    check_registration(REGISTRY, a["freeze_tag"], a["source"], plan["register_sha256"])
    check_slot(slot, plan, truth["_path"])
    batch = verify(run, plan, reply, REGISTRY, truth)
    write(slot / "sealed.json", encoded(reply))
    private = slot / "private"
    private.mkdir(mode=0o700)
    write(private / "seed.bin", seed)
    write(private / "truth.json", truth["_path"])
    write(private / "faults.json", encoded(ticket["faults"]))
    report = grade.grade(batch, private / "truth.json", REGISTRY, reference=out / "reference")
    dest = run / "grade"
    dest.mkdir(mode=0o700)
    write(dest / "report.json", encoded(report))
    require(report["valid"] and report["batch_id"] == plan["batch_id"] and report["physics_benchmark"]["accepted"])
    write(
        slot / "graded.json",
        encoded(dict(report_sha256=sha(read(dest / "report.json")), passed=report["gate"]["pass"])),
    )


def main(a):
    slot = None
    try:
        check_options(a)
        require(all(stat.S_ISFIFO(os.fstat(s.fileno()).st_mode) for s in (sys.stdin, sys.stdout)))
        out = Path(a["out"])
        require(out == out.resolve() and out.name == "prepared" and out.parent.parent == BASE and not out.exists())
        require(Path(a["registry"]) == REGISTRY == REGISTRY.resolve())
        require(sha(read(out.parent / "prompt")) == a["prompt_sha256"] == sha(read(ROOT / "cockpit/baseline.py")))
        frozen(a["freeze_tag"])
        check_registration(REGISTRY, a["freeze_tag"], a["source"])
        slot = reserve(LEDGER, a["freeze_tag"], a["source"], a["prompt_sha256"])
        run_once(a, out, slot)
        return 0
    except Exception:
        if slot is not None:
            write(slot / "failed.json", encoded(dict(total=30, failed=True)))
        return 1
