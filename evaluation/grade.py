"""Independent grader: a separate process run after the batch. It reads the batch directory read-only and decides
every outcome from recorded physics and pixels. Commands, receipts, item_done clicks and station self-reports are
diagnostics only; nothing is ever scored "because the operator asked for it".

Usage (repo root):
  sim/.venv/bin/python -I evaluation/grade.py register --truth T --source script|skydive|human|oracle_truth|fixture \
      --clock continuous --registry DIR [--reference-digest SHA256]      -> prints register_sha256 for Station/run_batch
  sim/.venv/bin/python -I evaluation/grade.py grade BATCH --truth T --registry DIR [--out DIR] [--partial]
  sim/.venv/bin/python -I evaluation/grade.py summarize --registry DIR REPORT.json...

Batch layout (cockpit/batch.py v1, see README): telemetry/ (Recorder package), ops.jsonl, frames/, batch.json.
"""

import argparse
import datetime
import hashlib
import json
import pathlib
import re
import subprocess
import sys
import time

import mujoco
import numpy as np
from PIL import Image

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "telemetry"), str(ROOT / "evaluation")]
import line_audit  # noqa: E402
import reader  # noqa: E402
import replay  # noqa: E402
import support_audit  # noqa: E402

from perception import decoder  # noqa: E402

FORMAT = "skyarm-eval-report"
VERSION = 1
G = 9.81
# Frozen with the code; changed only before a freeze and never to make a batch pass (0001 section 7, acceptance F).
RULES = {
    "penetration_mm": 1.0,
    "finger_link_mm": 0.0,
    "stable_s": 0.5,  # stable support after the last robot contact
    "bear_frac": 0.5,  # a zone "bears" the parcel when its summed normal force >= this x m g
    "touch_frac": 0.05,  # below this a contact is noise, above it the zone is touched
    "entry_s": 0.1,  # bearing support by an outlet for this long is an entry into it, held or not
    "release_gap_m": 0.010,  # parcel fall between release and first support contact
    "vz_max": 0.05,  # m/s, stable support
    "omega_max": 1.0,  # rad/s, stable support
    "grasp_gap_s": 0.2,  # robot-contact gaps shorter than this belong to one grasp
    "lift_m": 0.02,
    "item_timeout_s": 180.0,
    "batch_timeout_s": 5400.0,
    "render_mean_abs": 0.5,  # re-rendered frame vs PNG, 8-bit levels
    "render_frac_off": 1e-3,  # fraction of pixels differing by more than 8 levels
    "gate": {"normal_min": 18, "abnormal_min": 10, "misdelivery_max": 0, "dangerous_max": 0},
}
SOURCES = ("script", "skydive", "human", "oracle_truth", "fixture")
TRACKS = ("script", "skydive", "human")  # Include diagnostic registrations in integrity checks.
SCORED = ("script", "human")  # Independent physical scores and complete denominators.
GATE_TRACKS = ("script",)  # A human registration does not identify the operator.
DISABLED = "Skydive source acceptance disabled. Window checks are diagnostic only."
OUTLET_RE = re.compile(r"^(?:outlet|bin)_([A-DQ])(?:_|$)")
CONVEYOR = ("belt_", "guide_", "end_stop")
LIMITS = [
    "评分、工位和操作台同一 macOS 用户运行，文件权限挡不住同用户读取真值；只能写“未发现越界操作”，不能写“已隔离”。",
    "真值文件由评分端在批次结束后读取；工位和操作台进程不接收真值路径，但同用户程序在技术上可读。",
    "故障注入钩子在受控仿真进程内运行，会读取接触真值；它只改供气和漏气，不进入网关。",
    "哈希链只能发现部分改动；同一用户重写全部文件并重算哈希无法发现，语义检查和重渲染只能拦下其中一部分。",
    "未做系统级输入来源验证。",
]


def sha256_bytes(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def _json(p):
    return json.loads(pathlib.Path(p).read_text())


def _runs(mask) -> list[tuple[int, int]]:
    """Half-open [a, b) index runs where mask is true."""
    e = np.flatnonzero(np.diff(np.concatenate([[0], np.asarray(mask, np.int8), [0]])))
    return list(zip(e[::2].tolist(), e[1::2].tolist(), strict=True))


# ---- registration -------------------------------------------------------------------------------------------------
def seed_record(t, truth_sha, ledger):
    if t["split"] == "dev":
        return None
    if t["split"] != "unseen" or not ledger or not pathlib.Path(ledger).is_file():
        raise ValueError("unseen registration requires the seed ledger")
    prev, issued, matched = "0" * 64, {}, []
    for raw in pathlib.Path(ledger).read_bytes().splitlines():
        row = json.loads(raw)
        if row.get("prev") != prev:
            raise ValueError("seed ledger hash chain broken")
        prev = sha256_bytes(raw)
        commit = row["frozen_commit"]
        if row["kind"] == "unseen_seed" and commit not in issued:
            issued[commit] = row["seed_commitment"]
        elif row["kind"] == "unseen_truth" and issued.get(commit) == row["seed_commitment"]:
            if row["seed_commitment"] == t["seed_sha256"] and row["truth_sha256"] == truth_sha:
                matched.append(commit)
            issued[commit] = None
        else:
            raise ValueError("duplicate seed or unregistered truth")
    if len(matched) != 1:
        raise ValueError("truth or commitment missing from seed ledger")
    return matched[0]


LINE = "continuous30_v1"


def line_fields(t, line, prompt_sha256, *, sealed=False):
    import dataset

    order = [x["name"] for x in t["items"]]
    if (
        line != LINE
        or len(order) != 30
        or len(set(order)) != 30
        or t["n_normal"] != 20
        or t["n_abnormal"] != 10
        or sum(it["category"] == "normal" for it in t["items"]) != 20
        or not re.fullmatch("[0-9a-f]{64}", prompt_sha256 or "")
    ):
        raise ValueError("expected a complete continuous30_v1 batch and prompt commitment")
    if sealed and t["split"] == "unseen":
        return dict(line=line, order=order, replicate=None, prompt_sha256=prompt_sha256)
    if t["split"] != "dev" or sealed:
        raise ValueError("continuous unseen requires a sealed in-memory registration")
    seeds = [sha256_bytes(dataset.dev_seed(i)) for i in range(5)]
    replicate = seeds.index(t["seed_sha256"])
    return dict(line=line, order=order, replicate=replicate, prompt_sha256=prompt_sha256)


def register(
    truth_path,
    source,
    clock,
    registry,
    batch_id=None,
    reference_digest=None,
    plan=None,
    segment=None,
    seed_ledger=None,
    support=False,
    line=None,
    prompt_sha256=None,
    sealed_inputs=None,
) -> tuple[str, pathlib.Path]:
    """Pre-register one batch. Post-run evidence (who operated it) is never asserted here: it is checked after the
    run by grade(..., evidence=...). With plan/segment the batch is one segment of a pre-registered plan."""
    if source not in SOURCES:
        raise ValueError(f"source must be one of {SOURCES}")
    if clock not in ("continuous", "paused"):
        raise ValueError("clock must be continuous or paused")
    sealed = sealed_inputs is not None
    if sealed and (
        not isinstance(truth_path, bytes)
        or line != LINE
        or source != "script"
        or set(sealed_inputs) != {"input_sha256", "faults_sha256"}
        or not all(re.fullmatch("[0-9a-f]{64}", v) for v in sealed_inputs.values())
    ):
        raise ValueError("invalid sealed registration")
    truth_b = truth_path if sealed else pathlib.Path(truth_path).read_bytes()
    t = json.loads(truth_b)
    frozen = seed_record(t, sha256_bytes(truth_b), seed_ledger)
    if type(support) is not bool or (support and not re.fullmatch("[0-9a-f]{64}", reference_digest or "")):
        raise ValueError("support requires a frozen reference digest")
    if line is not None and (
        plan is not None
        or segment is not None
        or clock != "continuous"
        or not re.fullmatch("[0-9a-f]{64}", reference_digest or "")
    ):
        raise ValueError("line requires one frozen reference and no segment plan")
    seg = None
    if plan is not None:
        pl = find_plan(registry, plan)
        if pl is None:
            raise ValueError(f"plan {plan[:12]} is not in the registry")
        if (pl["truth_sha256"], pl["source"], pl["clock"]) != (sha256_bytes(truth_b), source, clock):
            raise ValueError("segment registration differs from its plan (truth, source or clock)")
        if (
            not support_audit.configuration(support, pl)
            or any("support" in x for x in pl["segments"])
            or (
                support
                and (
                    pl.get("support_rules") != support_audit.RULES
                    or pl.get("support_audit_sha256") != sha256_bytes(pathlib.Path(support_audit.__file__).read_bytes())
                )
            )
        ):
            raise ValueError("support model differs from plan")
        if segment is None or not 0 <= segment < len(pl["segments"]):
            raise ValueError("invalid plan segment")
        seg = pl["segments"][segment]
        batch_id = seg["batch_id"]
    rec = {
        "format": FORMAT + "/register",
        "version": VERSION,
        "batch_id": batch_id or time.strftime("%Y%m%dT%H%M%S") + "_" + sha256_bytes(np.random.bytes(16))[:8],
        "registered_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "split": t["split"],
        "seed_sha256": t["seed_sha256"],
        "station_input_sha256": t["station_input_sha256"],
        "routes_sha256": t["routes_sha256"],
        "truth_sha256": sha256_bytes(truth_b),
        "n_normal": t["n_normal"],
        "n_abnormal": t["n_abnormal"],
        "source": source,
        "clock": clock,
        "rules_sha256": sha256_bytes(json.dumps(RULES, sort_keys=True).encode()),
        "grader_sha256": sha256_bytes(pathlib.Path(__file__).read_bytes()),
        "code": _code(),
        "reference_digest": reference_digest,  # telemetry/physbench frozen-physics reference, built before the run
        "plan_sha256": plan,
        "segment": None if seg is None else seg["index"],
        "prompt_sha256": pl.get("prompt_sha256") if seg is not None else None,
        "items": None if seg is None else seg["names"],  # None: the whole truth set
    }
    if line is not None:
        rec.update(line_fields(t, line, prompt_sha256, sealed=sealed))
        if sealed:
            rec.update(sealed_inputs)
    if support:
        rec.update(
            support=True,
            support_rules=support_audit.RULES,
            support_audit_sha256=sha256_bytes(pathlib.Path(support_audit.__file__).read_bytes()),
        )
    if frozen and (rec["code"]["commit"] != frozen or rec["code"]["dirty"]):
        raise ValueError("unseen registration requires the clean frozen commit")
    path = pathlib.Path(registry) / f"{rec['batch_id']}.json"
    if path.exists():
        raise FileExistsError(path)
    return _ledgered(registry, path, rec, "batch"), path


def _code() -> dict:
    git = ["git", "-C", str(ROOT)]
    st = subprocess.run([*git, "status", "--porcelain"], capture_output=True, text=True).stdout
    return {
        "commit": subprocess.run([*git, "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip(),
        "dirty": bool(st),
        "dirty_paths": [x[3:] for x in st.splitlines()][:50],
    }


def _ledgered(registry, path, rec, kind) -> str:
    """Write a registration file and append it to the registry's hash-chained ledger; returns the file's SHA-256."""
    reg = pathlib.Path(registry)
    reg.mkdir(parents=True, exist_ok=True)
    body = (json.dumps(rec, indent=1, sort_keys=True) + "\n").encode()
    with path.open("xb") as f:
        f.write(body)
    h = sha256_bytes(body)
    path_l = reg / "ledger.jsonl"
    prev = sha256_bytes(path_l.read_bytes().splitlines()[-1]) if path_l.exists() and path_l.read_bytes() else "0" * 64
    line = {
        "kind": kind,
        "id": rec.get("batch_id") or rec.get("plan_id"),
        "register_sha256": h,
        "source": rec["source"],
        "split": rec["split"],
        "plan_sha256": rec.get("plan_sha256"),
        "prev": prev,
    }
    with open(path_l, "ab") as f:
        f.write(json.dumps(line, sort_keys=True).encode() + b"\n")
    return h


def read_ledger(registry) -> list[dict]:
    """Ledger lines after checking the hash chain; raises on a broken chain."""
    path, prev, out = pathlib.Path(registry) / "ledger.jsonl", "0" * 64, []
    for raw in path.read_bytes().splitlines() if path.exists() else []:
        o = json.loads(raw)
        if o.get("prev") != prev:
            raise ValueError("registry ledger hash chain broken")
        prev = sha256_bytes(raw)
        file = pathlib.Path(registry) / f"{o['id']}.json"
        if not file.is_file() or sha256_bytes(file.read_bytes()) != o["register_sha256"]:
            raise ValueError("registration missing or changed")
        rec = _json(file)
        if any(o.get(k) != rec.get(k) for k in ("source", "split", "plan_sha256")):
            raise ValueError("ledger differs from registration")
        out.append(o)
    files = {p.stem for p in pathlib.Path(registry).glob("*.json")}
    if files != {x["id"] for x in out} or len(files) != len(out):
        raise ValueError("ledger omits or repeats a registration")
    return out


def find_plan(registry, plan_sha):
    for f in pathlib.Path(registry).glob("plan_*.json"):
        if sha256_bytes(f.read_bytes()) == plan_sha:
            return _json(f)
    return None


def plan(
    truth_path,
    station_dir,
    source,
    clock,
    registry,
    segment_size=3,
    prompt_sha256=None,
    seed_ledger=None,
    layout_only=False,
    support=False,
):
    """Pre-register a whole batch run as contiguous segments in infeed order. Segment edges come from public sizes
    only: parcels are packed greedily while they still fit on the belt (dataset.to_parcels), at most segment_size.
    Never reorders; a parcel that does not fit even alone rejects the whole plan."""
    import dataset

    if type(support) is not bool or not 1 <= segment_size <= 3 or source not in TRACKS or clock != "continuous":
        raise ValueError("segment size 1-3, a registered track and the continuous clock are required")
    truth_b = pathlib.Path(truth_path).read_bytes()
    t = json.loads(truth_b)
    frozen = seed_record(t, sha256_bytes(truth_b), seed_ledger)
    sdir = pathlib.Path(station_dir)
    sb = (sdir / "station_input.json").read_bytes()
    if sha256_bytes(sb) != t["station_input_sha256"]:
        raise ValueError("station input does not belong to this truth set")
    order = [p["name"] for p in json.loads(sb)["parcels"]]
    if not order or len(set(order)) != len(order) or order != [i["name"] for i in t["items"]]:
        raise ValueError("parcel order differs from truth or contains duplicates")
    segs, cur = [], []
    for n in order:
        fits = len(cur) < segment_size
        if fits:
            try:
                dataset.to_parcels(sdir, names=[*cur, n])
            except ValueError:
                fits = False
        if fits:
            cur.append(n)
            continue
        if not cur:
            raise ValueError(f"{n} does not fit on the belt even alone")
        segs.append(cur)
        cur = [n]
        dataset.to_parcels(sdir, names=cur)  # raises if a single parcel cannot be laid out
    segs.append(cur)
    plan_id = "plan_" + time.strftime("%Y%m%dT%H%M%S") + "_" + sha256_bytes(np.random.bytes(16))[:8]
    rec = {
        "format": FORMAT + "/plan",
        "version": VERSION,
        "plan_id": plan_id,
        "registered_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "split": t["split"],
        "seed_sha256": t["seed_sha256"],
        "station_input_sha256": t["station_input_sha256"],
        "routes_sha256": t["routes_sha256"],
        "truth_sha256": sha256_bytes(truth_b),
        "source": source,
        "clock": clock,
        "rules_sha256": sha256_bytes(json.dumps(RULES, sort_keys=True).encode()),
        "prompt_sha256": prompt_sha256,
        "code": _code(),
        "order": order,
        "segment_size": segment_size,
        "segments": [{"index": k, "names": g, "batch_id": f"{plan_id}_s{k:02d}"} for k, g in enumerate(segs)],
    }
    if support:
        rec.update(
            support=True,
            support_rules=support_audit.RULES,
            support_audit_sha256=sha256_bytes(pathlib.Path(support_audit.__file__).read_bytes()),
        )
    if frozen and (rec["code"]["commit"] != frozen or rec["code"]["dirty"] or layout_only):
        raise ValueError("unseen plan requires the clean frozen commit")
    if layout_only:
        return None, rec
    path = pathlib.Path(registry) / f"{plan_id}.json"
    return _ledgered(registry, path, rec, "plan"), path


def fault_spec(truth, names) -> dict:
    """Plant-side fault schedule for the named parcels only (what faults.FaultHook needs, nothing else)."""
    return {it["name"]: it["fault"] for it in truth["items"] if it["name"] in set(names) and "fault" in it}


def build_reference(station_dir, names, out, support=False, line=None) -> str:
    """Frozen-physics reference for one batch: a clean Sim of the same parcels as the station gets, before its first
    step, in this process (not the station's). Returns the digest to register."""
    sys.path[:0] = [str(ROOT / "sim")]
    import dataset
    import physbench
    from runtime import Sim

    sim = Sim(
        dataset.to_parcels(station_dir, names=names, line=line),
        clock="continuous",
        support=support,
        **({"line": line} if line else {}),
    )
    if errors := support_audit.model_errors(sim.model, support):
        raise ValueError(errors)
    ref = physbench.Reference.from_live(sim.model, sim.data, sim.spec.to_xml(), sim.meta()["belts"])
    return ref.save(out)


# ---- batch loading and integrity ----------------------------------------------------------------------------------
def read_ops(path) -> tuple[list[dict], list[str]]:
    """ops.jsonl: one JSON object per line, `prev` = SHA-256 of the previous line including its newline."""
    p, out, prev = [], [], "0" * 64
    if not path.exists():
        return [], ["ops.jsonl missing"]
    for i, raw in enumerate(path.read_bytes().splitlines(keepends=True)):
        try:
            o = json.loads(raw)
            if not isinstance(o, dict):
                raise ValueError("expected a log object")
        except ValueError:
            p.append(f"ops.jsonl line {i}: invalid JSON record")
            break
        if o.get("prev") != prev:
            p.append(f"ops.jsonl line {i}: hash chain broken")
            break
        prev = sha256_bytes(raw)
        out.append(o)
    return out, p


def integrity(batch, truth, registry, partial) -> tuple[dict, list[str]]:
    """Everything that must hold before a single item can count. Any problem makes the batch invalid."""
    batch, p = pathlib.Path(batch), []
    tel = batch / "telemetry"
    ops, op = read_ops(batch / "ops.jsonl")
    p += op
    kinds = [o.get("kind") for o in ops]
    session = next((o for o in ops if o.get("kind") == "session"), None)
    end = next((o for o in ops if o.get("kind") == "end"), None)
    if kinds[:1] != ["session"] or kinds.count("session") != 1 or kinds.count("end") != 1:
        p.append("session and termination must be unique")
    if end is None or kinds[-1:] != ["end"]:
        p.append("no termination: ops.jsonl does not end with an end line (crash, abort or truncation)")
    elif (tel / "manifest.json").exists() and end.get("manifest_sha256") != sha256_bytes(
        (tel / "manifest.json").read_bytes()
    ):
        p.append("end line: telemetry manifest hash differs (package replaced after the batch ended)")
    reg_sha = session.get("register_sha256") if session else None
    reg_path = next((f for f in pathlib.Path(registry).glob("*.json") if sha256_bytes(f.read_bytes()) == reg_sha), None)
    reg = _json(reg_path) if reg_path else None
    if (reg or {}).get("line") or (session or {}).get("line") or (session or {}).get("sim_kwargs", {}).get("line"):
        line_audit.validate_session(reg or {}, ops, truth, partial)
        v = {}
    else:
        v = reader.verify(tel)
        p += [f"telemetry: {x}" for x in v["problems"]]
    if reg is None:
        p.append("batch not pre-registered: no registry entry with the session's register_sha256")
    try:
        led = [x.get("register_sha256") for x in read_ledger(registry)]
    except ValueError as e:
        led = []
        p.append(str(e))
    if reg is not None and reg_sha not in led:
        p.append("registration missing from the ledger")
    man = _json(tel / "manifest.json") if (tel / "manifest.json").exists() else {}
    events = []
    if (tel / "events.jsonl").exists():
        events = [json.loads(x) for x in (tel / "events.jsonl").read_bytes().splitlines()]
    start = next((e for e in events if e["kind"] == "mode" and e["data"].get("batch") == "start"), None)
    if start is None or start["data"].get("register_sha256") != reg_sha:
        p.append("telemetry batch-start event missing or bound to another registration")
    elif not session or not session.get("challenge") or session["challenge"] != start["data"].get("session"):
        p.append("station challenge differs from telemetry")
    if not any(e["kind"] == "mode" and e["data"].get("batch") == "end" for e in events):
        p.append("telemetry has no batch-end event")
    truth_sha = sha256_bytes(
        truth["_path"] if isinstance(truth["_path"], bytes) else pathlib.Path(truth["_path"]).read_bytes()
    )
    if reg is not None:
        for k, want in (
            ("truth_sha256", truth_sha),
            ("seed_sha256", truth["seed_sha256"]),
            ("station_input_sha256", truth["station_input_sha256"]),
        ):
            if reg.get(k) != want:
                p.append(f"registration {k} does not match the truth set")
        if man.get("seed_sha256") != reg["seed_sha256"]:
            p.append("telemetry seed_sha256 differs from the registration")
        if man.get("start_utc", "") < reg["registered_utc"]:
            p.append("registered after the run started")
        if not support_audit.configuration(reg.get("support", False), session, session.get("sim_kwargs", {})):
            p.append("session support differs from registration")
        if reg["source"] in TRACKS:
            if session.get("dt") != 0.002:
                p.append("station dt != 0.002")
            if reg.get("items") is not None and [x["name"] for x in session.get("parcels", [])] != reg["items"]:
                p.append("segment parcel order differs from registration")
            routes = (json.dumps(session.get("routes"), indent=1, sort_keys=True) + "\n").encode()
            if sha256_bytes(routes) != truth["routes_sha256"]:
                p.append("station route table differs from registration")
            if end is None or end.get("reason") != "complete":
                p.append("station did not complete the batch")
        if session.get("source") != reg["source"]:
            p.append(f"session source {session.get('source')!r} != registered {reg['source']!r}")
        if man.get("clock") != reg["clock"]:
            p.append(f"clock {man.get('clock')!r} != registered {reg['clock']!r}")
        if reg["rules_sha256"] != sha256_bytes(json.dumps(RULES, sort_keys=True).encode()):
            p.append("grader rules changed since registration")
    return {"verify": v.get("summary", {}), "ops": ops, "register": reg, "manifest": man, "events": events}, p


def model_consistency(m, pkg, truth, partial) -> tuple[list[str], set[str]]:
    """Parcels in the recorded model must be exactly the registered input: names, sizes, masses, label images."""
    p = []
    names = {it["name"] for it in truth["items"]}
    body_names = set(pkg.static["body_name"].tolist())
    present = names & body_names
    stray = [
        b
        for b in body_names
        if re.fullmatch(r"p\d\d_[0-9a-f]{6}", b) and b not in names  # a parcel the truth set does not know
    ]
    if stray:
        p.append(f"unregistered parcels in the model: {sorted(stray)[:5]}")
    if not partial and present != names:
        p.append(f"{len(names - present)} registered parcels absent from the model (each counts as failed)")
    tex_file = pkg.manifest["model"].get("textures", {})
    asset_sha = {a["name"]: a["sha256"] for a in pkg.manifest["model"].get("assets", [])}
    for it in truth["items"]:
        if it["name"] not in present:
            continue
        g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, it["name"])
        b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, it["name"])
        if g < 0 or not np.allclose(m.geom_size[g], np.array(it["size"]) / 2, atol=1e-6):
            p.append(f"{it['name']}: box size differs from the input")
        if b < 0 or abs(m.body_mass[b] - it["mass"]) > 1e-6:
            p.append(f"{it['name']}: mass differs from the input")
        for lab, want in zip(it["labels"], truth["label_png_sha256"][it["name"]], strict=True):
            got = asset_sha.get(tex_file.get(lab["geom"], ""))
            if got != want:
                p.append(f"{lab['geom']}: label image differs from the input")
        if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"{it['name']}_label{len(it['labels'])}") >= 0:
            p.append(f"{it['name']}: more labels in the model than in the input")
    return p + plant_rules(m, pkg, truth, present), present


def plant_rules(m, pkg, truth, present) -> list[str]:
    """Model edits that replay cannot see (the package holds the edited model): gravity, medium, equality
    constraints, actuator limits and the friction contacts actually used (B4, B6a)."""
    p = []
    for it in truth["items"]:
        if it["name"] not in present:
            continue
        g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, it["name"])
        b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, it["name"])
        if b >= 0 and m.body_gravcomp[b] != 0:
            p.append(f"{it['name']}: gravity compensation {m.body_gravcomp[b]} on a parcel")
        if g >= 0 and abs(m.geom_friction[g][0] - it["friction"]) > 1e-9:
            p.append(f"{it['name']}: friction {m.geom_friction[g][0]} != declared {it['friction']}")
    if not np.allclose(m.opt.gravity, [0, 0, -G]):
        p.append(f"gravity {m.opt.gravity.tolist()}")
    if m.opt.density or m.opt.viscosity or np.any(m.opt.wind):
        p.append("medium (density, viscosity or wind) is not vacuum")
    if pkg.manifest.get("dt") != 0.002:
        p.append("manifest.dt != 0.002")
    if m.opt.timestep != 0.002:
        p.append(f"timestep {m.opt.timestep} != 0.002")
    if m.opt.fricmix != mujoco.mjtFricMix.mjFRICMIX_MIN:
        p.append("contact friction is not the declared per-geom minimum (fricmix)")
    banned = (int(mujoco.mjtEq.mjEQ_WELD), int(mujoco.mjtEq.mjEQ_CONNECT))  # policy: allow B2 audit -- the check
    for i in range(m.neq):
        if int(m.eq_type[i]) in banned:
            p.append(f"equality constraint {i} of type {mujoco.mjtEq(m.eq_type[i]).name}")
    grip = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_grip")
    if grip >= 0 and np.abs(m.actuator_forcerange[grip]).max() > 125.0:
        p.append(f"gripper force range {m.actuator_forcerange[grip].tolist()} above 125 N")
    if m.nmocap:
        bodies = [m.body(i).name for i in range(m.nbody) if m.body_mocapid[i] >= 0]
        if set(bodies) & present:
            p.append(f"mocap parcels {sorted(set(bodies) & present)}")
    fr = {
        mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, it["name"]): it["friction"]
        for it in truth["items"]
        if it["name"] in present
    }
    for s in pkg.segments:
        cg, cf = s["contact_geom"].reshape(-1, 2), s["contact_friction"].reshape(-1, 5)[:, 0]
        for g, mu in fr.items():
            k = (cg[:, 0] == g) | (cg[:, 1] == g)
            if k.any() and cf[k].max() > mu + 1e-6:
                p.append(f"{m.geom(g).name}: contact friction {cf[k].max():.3f} above declared {mu}")
                fr[g] = np.inf  # report once
    return p


# ---- physics ------------------------------------------------------------------------------------------------------
def contact_rows(segs) -> tuple[np.ndarray, np.ndarray]:
    """(mask of kept contacts, pose row each belongs to). Contacts stored in row i were computed inside mj_step on
    the state of row i-1, so they are filed under i-1; row 0 carries none."""
    n = np.concatenate([s["contact_n_pre"] for s in segs])
    row = np.repeat(np.arange(len(n)), n)
    keep = row >= 1
    return keep, row[keep] - 1


class Physics:
    """Per-step support, contact and motion facts from the recorded package. Never reads events or commands."""

    def __init__(self, pkg, m):
        self.pkg, self.m = pkg, m
        st = pkg.static
        self.dt = pkg.dt
        self.steps = pkg.rows["step"]
        self.S = len(self.steps)
        gname = st["geom_name"].tolist()
        bname = st["body_name"].tolist()
        gbody = st["geom_bodyid"]
        self.gname = gname
        zones = ["conveyor", "floor", "fixture", "parcel", "tool", "finger_link", "arm"] + [
            f"outlet:{k}" for k in "ABCDQ"
        ]
        self.zones = {z: i for i, z in enumerate(zones)}
        self.gzone = np.zeros(len(gname), np.int16)
        self.gside = np.zeros(len(gname), np.int8)  # 1 left, 2 right
        for g, n in enumerate(gname):
            b = bname[gbody[g]]
            if b.startswith(("left", "right")):
                self.gside[g] = 1 if b.startswith("left") else 2
                z = (
                    "tool"
                    if n.startswith(("left_cup", "right_pad_"))
                    else "finger_link"
                    if n.startswith("right_finger_")
                    else "arm"
                )
            elif mo := OUTLET_RE.match(n):
                z = f"outlet:{mo.group(1)}"
            elif n.startswith(CONVEYOR):
                z = "conveyor"
            elif n == "floor":
                z = "floor"
            elif n.startswith("support_"):
                z = "fixture"
            elif b != "world" and mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, b) >= 0:
                z = "parcel"  # free bodies other than robot parts
            else:
                z = "fixture"
            self.gzone[g] = self.zones[z]
        self.is_robot = self.gside > 0
        # all contacts flattened, with their row index
        segs = pkg.segments
        # contacts in row i were evaluated inside mj_step on the state of row i-1 (telemetry README, _pre fields):
        # file them under row i-1 so contacts and poses describe the same instant
        keep, self.c_row = contact_rows(segs)
        self.c_geom = np.concatenate([s["contact_geom"] for s in segs]).reshape(-1, 2)[keep]
        if "support_fork_a" in gname:
            self.c_normal = np.concatenate([s["contact_normal"] for s in segs]).reshape(-1, 3)[keep]
        self.c_fn = np.maximum(np.concatenate([s["contact_force"] for s in segs]).reshape(-1, 6)[:, 0], 0.0)[keep]
        self.depth = -np.concatenate([s["contact_dist"] for s in segs])[keep] * 1000
        self.end_stop = gname.index("end_stop") if "end_stop" in gname else -1

    def t(self, i):
        return float(self.steps[i] * self.dt)

    def contact_depths(self):
        """Peak penetration and total normal impact per parcel/geom pair, on the pre-step pose clock."""
        rows = []
        left, right = self.c_geom.T
        parcel = self.gzone == self.zones["parcel"]
        idx = np.flatnonzero(parcel[left] | parcel[right])
        first = np.where(parcel[left[idx]], left[idx], right[idx])
        second = np.where(parcel[left[idx]], right[idx], left[idx])
        keys = first.astype(np.int64) * len(parcel) + second
        for key in np.unique(keys):
            a, b = divmod(int(key), len(parcel))
            pair = idx[keys == key]
            name = self.gname[b]
            limit = RULES[
                "finger_link_mm" if name.startswith("right_finger_") and name.endswith("_link") else "penetration_mm"
            ]
            peak = pair[self.depth[pair].argmax()]
            bad = np.unique(self.c_row[pair[self.depth[pair] > limit]])
            forces = np.bincount(self.c_row[pair], weights=self.c_fn[pair])
            rows.append(
                {
                    "parcel": self.gname[a],
                    "geom": name,
                    "zone": list(self.zones)[self.gzone[b]],
                    "peak_mm": round(max(0.0, float(self.depth[peak])), 5),
                    "limit_mm": limit,
                    "peak_s": self.t(self.c_row[peak]),
                    "impact_n": round(float(forces.max()), 3),
                    "impact_s": self.t(forces.argmax()),
                    "excess_steps": len(bad),
                    "excess_s": len(bad) * self.dt,
                    "first_excess_s": self.t(bad[0]) if len(bad) else None,
                }
            )
        return rows

    def parcel(self, name):
        """Facts for one parcel; zone forces resolved through other parcels it rests on (one level)."""
        m = self.m
        g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, name)
        b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)
        W = float(m.body_mass[b] * G)
        sel = (self.c_geom[:, 0] == g) | (self.c_geom[:, 1] == g)
        other = np.where(self.c_geom[sel, 0] == g, self.c_geom[sel, 1], self.c_geom[sel, 0])
        rows, fn = self.c_row[sel], self.c_fn[sel]
        Z = len(self.zones)
        F = np.zeros((self.S, Z))
        N = np.zeros((self.S, Z), np.int32)
        np.add.at(F, (rows, self.gzone[other]), fn)
        np.add.at(N, (rows, self.gzone[other]), 1)
        pos = self.pkg.rows["body_pos"][:, b].astype(np.float64)
        quat = self.pkg.rows["body_quat"][:, b].astype(np.float64)
        vz = np.concatenate([[0.0], np.diff(pos[:, 2]) / self.dt])
        dots = np.abs(np.sum(quat[1:] * quat[:-1], 1)).clip(0, 1)
        omega = np.concatenate([[0.0], 2 * np.arccos(dots) / self.dt])
        pc = {
            "rows": rows[self.gzone[other] == self.zones["parcel"]],
            "body": m.geom_bodyid[other[self.gzone[other] == self.zones["parcel"]]],
            "fn": fn[self.gzone[other] == self.zones["parcel"]],
        }
        stop = np.zeros(self.S, bool)
        stop[rows[other == self.end_stop]] = True
        return {
            "name": name,
            "body": b,
            "W": W,
            "F": F,
            "N": N,
            "pos": pos,
            "vz": vz,
            "omega": omega,
            "pc": pc,
            "stop": stop,
        }

    def resolve(self, facts: dict) -> None:
        """Weight a parcel puts on another parcel counts for the zone that other parcel rests on at that step."""
        by_body = {f["body"]: f for f in facts.values()}
        zi = self.zones
        support = [zi["conveyor"], zi["floor"], zi["fixture"]] + [zi[f"outlet:{k}"] for k in "ABCDQ"]
        dom = {}
        for f in facts.values():
            s = f["F"][:, support]
            held = f["N"][:, [zi["tool"], zi["finger_link"], zi["arm"]]].sum(1) > 0
            d = np.array(support)[s.argmax(1)]
            dom[f["body"]] = np.where((s.max(1) > 0.05 * f["W"]) & ~held, d, -1)
        for f in facts.values():
            pc = f["pc"]
            for r, ob, fn in zip(pc["rows"], pc["body"], pc["fn"], strict=True):
                if ob in by_body and dom[ob][r] >= 0:
                    f["F"][r, dom[ob][r]] += fn
                    f["F"][r, zi["parcel"]] -= fn

    def collisions(self, parcel_bodies) -> dict:
        """Robot contacts with the world, the other arm and parcels outside the tool pads/cups; parcels hitting
        fixtures. Dangerous = arm vs arm or arm vs environment."""
        zi = self.zones
        g1, g2 = self.c_geom[:, 0], self.c_geom[:, 1]
        z1, z2 = self.gzone[g1], self.gzone[g2]
        s1, s2 = self.gside[g1], self.gside[g2]
        env = {zi["conveyor"], zi["floor"], zi["fixture"]} | {zi[f"outlet:{k}"] for k in "ABCDQ"}
        isenv1, isenv2 = np.isin(z1, list(env)), np.isin(z2, list(env))
        par1, par2 = z1 == zi["parcel"], z2 == zi["parcel"]
        cls = np.full(len(g1), "", object)
        cls[(s1 > 0) & (s2 > 0) & (s1 != s2)] = "arm_arm"
        cls[((s1 > 0) & isenv2) | ((s2 > 0) & isenv1)] = "arm_env"
        rob_par = ((s1 > 0) & par2 & (z1 == zi["arm"])) | ((s2 > 0) & par1 & (z2 == zi["arm"]))
        cls[rob_par] = "arm_parcel"
        fl = ((z1 == zi["finger_link"]) & par2) | ((z2 == zi["finger_link"]) & par1)
        cls[fl] = "finger_link_parcel"
        cls[(par1 & (z2 == zi["fixture"])) | (par2 & (z1 == zi["fixture"]))] = "parcel_fixture"
        out = {}
        for c in ("arm_arm", "arm_env", "arm_parcel", "finger_link_parcel", "parcel_fixture"):
            k = np.flatnonzero(cls == c)
            if not len(k):
                continue
            pairs = {}
            for i in k:
                key = f"{self.gname[g1[i]]}|{self.gname[g2[i]]}"
                pr = pairs.setdefault(key, {"first_t": self.t(self.c_row[i]), "steps": 0, "max_fn": 0.0})
                pr["steps"] += 1
                pr["max_fn"] = max(pr["max_fn"], round(float(self.c_fn[i]), 2))
            out[c] = {
                "dangerous": c in ("arm_arm", "arm_env"),
                "steps": len(np.unique(self.c_row[k])),
                "max_fn": round(float(self.c_fn[k].max()), 2),
                "pairs": pairs,
            }
        return out


def judge(ph: Physics, f: dict, it: dict, horizon: int) -> dict:
    """Outcome facts for one parcel up to row `horizon` (inclusive). Pure physics."""
    zi, R, dt = ph.zones, RULES, ph.dt
    F, N, W = f["F"][: horizon + 1], f["N"][: horizon + 1], f["W"]
    robot = N[:, [zi["tool"], zi["finger_link"], zi["arm"]]].sum(1) > 0
    total = N.sum(1)
    outs = {k: F[:, zi[f"outlet:{k}"]] for k in "ABCDQ"}
    r = {"entries": [], "brushes": [], "straddles": [], "drops": [], "reasons": []}
    for k, fk in outs.items():
        bear = fk >= R["bear_frac"] * W
        for a, b in _runs(bear):
            if (b - a) * dt >= R["entry_s"]:
                r["entries"].append({"outlet": k, "t0": ph.t(a), "t1": ph.t(b - 1), "held": bool(robot[a:b].any())})
        touch = fk > R["touch_frac"] * W
        for a, b in _runs(touch & ~bear):
            r["brushes"].append({"outlet": k, "t0": ph.t(a), "max_fn": round(float(fk[a:b].max()), 2)})
    n_out = sum((fk > R["touch_frac"] * W).astype(int) for fk in outs.values())
    for a, b in _runs(n_out >= 2):
        r["straddles"].append(
            {
                "t0": ph.t(a),
                "t1": ph.t(b - 1),
                "outlets": sorted(k for k, fk in outs.items() if (fk[a:b] > R["touch_frac"] * W).any()),
            }
        )
    # drops: floor contact, or contact-free flight right after the robot let go
    floor = F[:, zi["floor"]] > 0
    if floor.any():
        r["drops"].append({"kind": "floor", "t": ph.t(int(np.argmax(floor)))})
    for a, b in _runs(total == 0):  # the robot let go and the parcel fell further than a set-down allows
        fall = float(f["pos"][a - 1, 2] - f["pos"][min(b, horizon), 2]) if a > 0 else 0.0
        if a > 0 and robot[a - 1] and fall > R["release_gap_m"]:
            r["drops"].append({"kind": "free_fall", "t": ph.t(a), "fall_m": round(fall, 4)})
    # grasps and lifts
    held_runs = _runs(robot)
    merged = []
    for a, b in held_runs:
        if merged and (a - merged[-1][1]) * dt < R["grasp_gap_s"]:
            merged[-1][1] = b
        else:
            merged.append([a, b])
    z = f["pos"][:, 2]
    lifts = [(a, b) for a, b in merged if z[a:b].max() - z[a] >= R["lift_m"]]
    r.update(grasps=len(merged), lifts=len(lifts), retries=max(0, len(lifts) - 1))
    # availability and deadline
    avail = np.flatnonzero(f["stop"][: horizon + 1] | robot)
    r["available_t"] = ph.t(int(avail[0])) if len(avail) else None
    # final attribution after the last robot contact
    if robot[-1]:
        r.update(final_outlet=None, attribution="still_held")
        return r
    if not robot.any():
        r.update(final_outlet=None, attribution="never_handled", released_t=None)
        return r
    rel = int(np.flatnonzero(robot)[-1]) + 1
    r["released_t"] = ph.t(rel)
    first = rel + int(np.argmax(total[rel:] > 0)) if (total[rel:] > 0).any() else None
    if first is not None:
        r["release_gap_m"] = round(float(z[rel - 1] - z[first]), 4)
        win = slice(first, min(first + int(0.05 / dt) + 1, len(F)))
        r["impact_peak_w"] = round(float(F[win].sum(1).max() / W), 2)
    after = slice(rel, None)
    touched = sorted(k for k, fk in outs.items() if (fk[after] > R["touch_frac"] * W).any())
    other = {n: bool((F[after, zi[n]] > R["touch_frac"] * W).any()) for n in ("conveyor", "floor", "fixture", "parcel")}
    last = len(F) - 1
    sup = {k: fk[last] for k, fk in outs.items()}
    k_last = max(sup, key=sup.get)
    final_ok = sup[k_last] >= R["bear_frac"] * W
    if len(touched) > 1:
        r.update(final_outlet=None, attribution=f"unattributed_straddle:{'+'.join(touched)}")
    elif not final_ok:
        where = next(
            (n for n in ("floor", "conveyor", "parcel", "fixture") if F[last, zi[n]] > R["touch_frac"] * W), "in_air"
        )
        r.update(final_outlet=None, attribution=f"not_in_outlet:{where}")
    else:
        fk = outs[k_last]
        clean = ~robot & (fk >= R["bear_frac"] * W) & (n_out == 1)
        for n in ("conveyor", "floor", "fixture", "parcel"):
            clean &= F[:, zi[n]] <= R["touch_frac"] * W
        clean &= (np.abs(f["vz"][: horizon + 1]) < R["vz_max"]) & (f["omega"][: horizon + 1] < R["omega_max"])
        clean[:rel] = False
        best = max(((b - a) * dt, a) for a, b in _runs(clean)) if clean.any() else (0.0, None)
        r.update(
            final_outlet=k_last,
            attribution="supported",
            stable_s=round(best[0], 3),
            stable_t0=ph.t(best[1]) if best[1] is not None else None,
            other_support_after_release=other,
        )
    return r


# ---- frames -------------------------------------------------------------------------------------------------------
class Frames:
    """Scan frames: SHA, re-decode from the PNG, re-render from the trajectory, attribute each code to the label
    that physically projects under it at that step."""

    def __init__(self, batch, pkg, m, truth):
        self.batch, self.pkg, self.m = pathlib.Path(batch), pkg, m
        self.d = mujoco.MjData(m)
        self.renderers = {}
        self.pos = None
        r = pkg.rows
        self.row = {int(s): i for i, s in enumerate(r["step"])}
        self.ck_step = np.concatenate([s["ckpt_step"] for s in pkg.segments])
        self.ck_state = np.concatenate([s["ckpt_state"] for s in pkg.segments])
        self.belts = pkg.static["belt_geom"]
        st = pkg.static
        self.labels = []  # (geom id, parcel name, truth text)
        names = st["geom_name"].tolist()
        for it in truth["items"]:
            for lab in it["labels"]:
                if lab["geom"] in names:
                    self.labels.append((names.index(lab["geom"]), it["name"], lab["text"]))
        self.cam = {n: i for i, n in enumerate(st["cam_name"].tolist())}

    def _replay_to(self, step) -> str | None:
        m, d, r = self.m, self.d, self.pkg.rows
        if self.pos is None or not (self.pos <= step) or self.ck_step[self.ck_step <= step].max() > self.pos:
            a = int(np.flatnonzero(self.ck_step <= step)[-1])
            ck = self.ck_state[a]
            mujoco.mj_setState(m, d, ck, replay.STATE_SPEC)  # policy: allow B2 audit -- offline replay copy
            self.pos = int(self.ck_step[a])
        m.flg_surfacevel = 1
        while self.pos < step:
            i = self.row[self.pos + 1]
            d.ctrl[:] = r["ctrl_pre"][i]
            m.geom_surfacevel[self.belts] = r["surfacevel_pre"][i]
            mujoco.mj_step(m, d)
            self.pos += 1
        mujoco.mj_kinematics(m, d)  # offline copy, same refresh the station does on its private copy
        mujoco.mj_camlight(m, d)
        if not np.array_equal(d.xpos.astype(np.float32), r["body_pos"][self.row[step]]):
            return "replay diverged from the recorded poses"
        return None

    def render(self, step, cam, w, h):
        err = self._replay_to(step)
        if err:
            return None, err
        rr = self.renderers.get((w, h)) or self.renderers.setdefault((w, h), mujoco.Renderer(self.m, h, w))
        rr.update_scene(self.d, cam)
        return rr.render(), None

    def project(self, row, cam, w, h):
        """Projected corner quads of every label that faces the camera, at recorded row `row`."""
        r = self.pkg.rows
        cp, cq = r["cam_pos"][row, self.cam[cam]].astype(float), r["cam_quat"][row, self.cam[cam]].astype(float)
        Rc = np.zeros(9)
        mujoco.mju_quat2Mat(Rc, cq)
        Rc = Rc.reshape(3, 3)
        f = (h / 2) / np.tan(np.deg2rad(self.pkg.static["cam_fovy"][self.cam[cam]]) / 2)
        gp, gq = self.pkg.geom_world(slice(row, row + 1))
        out = []
        for g, name, text in self.labels:
            sx, sy, sz = self.pkg.static["geom_size"][g]
            q = gq[0, g].astype(float)
            Rg = np.zeros(9)
            mujoco.mju_quat2Mat(Rg, q)
            Rg = Rg.reshape(3, 3)
            c = gp[0, g].astype(float)
            if Rg[:, 2] @ (cp - c) <= 0:
                continue  # label faces away
            pts = []
            for u, v in ((-1, 1), (1, 1), (1, -1), (-1, -1)):
                p = Rc.T @ (c + Rg @ np.array([u * sx, v * sy, sz]) - cp)
                if p[2] >= 0:
                    break
                pts.append([w / 2 + f * p[0] / -p[2], h / 2 - f * p[1] / -p[2]])
            else:
                out.append((name, text, np.array(pts)))
        return out

    def check(self, rec) -> dict:
        res = {
            "frame_id": rec.get("frame_id"),
            "step": rec.get("step"),
            "camera": rec.get("camera"),
            "verified": False,
            "codes": [],
            "problems": [],
        }
        png = (self.batch / str(rec.get("png", ""))).resolve()
        if not rec.get("png") or not png.is_relative_to((self.batch / "frames").resolve()) or not png.is_file():
            res["problems"].append("frame PNG missing")
            return res
        raw = png.read_bytes()
        if sha256_bytes(raw) != rec.get("png_sha256"):
            res["problems"].append("frame PNG sha256 differs from the log")
            return res
        try:
            with Image.open(png) as image:
                rgb = np.asarray(image.convert("RGB"))
        except (OSError, ValueError) as exc:
            res["problems"].append(f"frame unreadable: {exc}")
            return res
        h, w = rgb.shape[:2]
        if (w, h) != (rec.get("width"), rec.get("height")):
            res["problems"].append("frame size differs from the log")
        step = rec.get("step")
        if not isinstance(step, int) or step not in self.row or rec.get("camera") not in self.cam:
            res["problems"].append("frame step or camera not in the trajectory")
            return res
        mine = decoder.decode(rgb, rec.get("frame_id"), rec["camera"])
        if mine["status"] != rec.get("status") or mine["texts"] != sorted(set(rec.get("texts") or [])):
            res["problems"].append(f"re-decode {mine['status']} {mine['texts']} != logged {rec.get('status')}")
        img, err = self.render(step, rec["camera"], w, h)
        if err:
            res["problems"].append(err)
        else:
            diff = np.abs(img.astype(np.int16) - rgb.astype(np.int16))
            res["render_mean_abs"] = round(float(diff.mean()), 4)
            off = float((diff.max(2) > 8).mean())
            if res["render_mean_abs"] > RULES["render_mean_abs"] or off > RULES["render_frac_off"]:
                res["problems"].append(f"frame is not a render of the recorded state (mean |d| {diff.mean():.2f})")
        quads = self.project(self.row[step], rec["camera"], w, h)
        for code in mine["codes"]:
            c = np.mean(code["corners"], 0)
            hits = [(n, t) for n, t, q in quads if _inside(c, q)]
            a = {"text": code["text"], "parcel": None, "why": None}
            if len(hits) == 1 and hits[0][1] == code["text"]:
                a["parcel"] = hits[0][0]
            elif len(hits) == 1:
                a["why"] = "decoded text differs from the label physically under it"
                res["problems"].append(a["why"])
            else:
                a["why"] = f"{len(hits)} labels project under the code"
            res["codes"].append(a)
        res["status"] = mine["status"]
        res["verified"] = not res["problems"]
        return res


def _inside(pt, quad, grow=0.15):
    c = quad.mean(0)
    q = c + (quad - c) * (1 + grow)
    e, r = np.roll(q, -1, 0) - q, np.asarray(pt) - q
    s = e[:, 0] * r[:, 1] - e[:, 1] * r[:, 0]  # z of the 2-D cross product per edge
    return all(x >= 0 for x in s) or all(x <= 0 for x in s)


# ---- grading ------------------------------------------------------------------------------------------------------
def strict_physics(batch, reg, reference, truth) -> dict:
    """telemetry/physbench strict check against the pre-registered reference. Replay with the package's own model
    cannot see a model edited before recording; this compares against a reference built outside the station."""
    want = reg.get("reference_digest")
    if not want:
        return {"physics_benchmark": "not_checked", "why": "no reference digest in the registration"}
    if reference is None:
        return {"physics_benchmark": "fail", "problems": ["registration names a reference, none given"]}
    import physbench

    try:
        ref = physbench.Reference.load(reference, want)
    except (OSError, ValueError) as e:
        return {"physics_benchmark": "fail", "problems": [f"reference: {e}"]}
    frozen = (reg.get("code") or {}).get("commit")  # the commit registered before the run
    r = physbench.strict_verify(pathlib.Path(batch) / "telemetry", ref, (), frozen_commit=frozen)
    keep = ("physics_benchmark", "frozen_certified", "categories_failed", "problems", "provenance_problems")
    return {k: r.get(k) for k in keep} | {"reference_digest": want, "steps_replayed": r.get("steps_replayed")}


def raw_clock(rows) -> dict:
    """Two-sided real-time check on the per-step raw stamps (0001 section 8, A4). The one-sided lag guard misses a
    batch that ran ahead of the wall and then stalled; here lead and lag are both bounded and the overall ratio must
    stay within 0.99-1.01. Gaps between consecutive wall stamps are reported too."""
    w = (rows["t_wall_ns"] - rows["t_wall_ns"][0]) / 1e9
    s = rows["t_sim"] - rows["t_sim"][0]
    lag = w - s
    dw = np.diff(w) if len(w) > 1 else np.zeros(1)
    ratio = float(s[-1] / w[-1]) if w[-1] > 0 else None
    ok = bool(ratio is not None and 0.99 <= ratio <= 1.01 and np.abs(lag).max() <= 0.5)
    return {
        "realtime_ratio": None if ratio is None else round(ratio, 4),
        "lag_max_s": round(float(lag.max()), 4),
        "lead_max_s": round(float(-lag.min()), 4),
        "wall_gap_max_s": round(float(dw.max()), 4),
        "realtime_ok": ok,
    }


def unreadable(batch, truth, reg, problems) -> dict:
    """Report for a batch whose package cannot be read at all: every item fails, the denominators stay fixed."""
    items = [
        {
            **{k: it[k] for k in ("seq", "name", "category", "kind", "expected")},
            "outcome": "fail",
            "reasons": ["batch_unreadable"],
            "misdelivery": False,
        }
        for it in truth["items"]
    ]
    n = truth["n_normal"] + truth["n_abnormal"]
    return {
        "format": FORMAT,
        "version": VERSION,
        "batch": str(batch),
        "batch_id": reg.get("batch_id"),
        "split": truth["split"],
        "track": reg.get("source", "unregistered"),
        "scored_track": False,
        "gate_eligible": False,
        "partial": False,
        "valid": False,
        "problems": problems,
        "clock": {"mode": None, "paused_events": None, "realtime_guard_tripped": None},
        "denominators": {"normal": truth["n_normal"], "abnormal": truth["n_abnormal"], "total": n},
        "counts": {
            "normal_success": 0,
            "abnormal_quarantined": 0,
            "misdelivery": 0,
            "dangerous_collision_steps": 0,
            "frames": 0,
            "frames_verified": 0,
        },
        "gate": {
            "normal": f"0/{truth['n_normal']}",
            "abnormal": f"0/{truth['n_abnormal']}",
            "misdelivery": f"0/{n}",
            "pass": False,
        },
        "provenance": provenance_text(reg),
        "physics_benchmark": {"physics_benchmark": "not_checked", "why": "package unreadable"},
        "identity": {"blind_eligible": False},
        "items": items,
        "frames": [],
        "collisions": {},
        "cycles": {},
        "rules": RULES,
        "limits": LIMITS,
        "grader": {"sha256": sha256_bytes(pathlib.Path(__file__).read_bytes())},
    }


def grade(batch, truth_path, registry, partial=False, reference=None, evidence=None) -> dict:
    """Grade one batch. A plan segment (registration with items) is graded on its own parcels only; it never passes
    the gate by itself, only through grade_plan."""
    t0 = time.perf_counter()
    truth = _json(truth_path)
    truth["_path"] = str(truth_path)
    try:
        info, problems = integrity(batch, truth, registry, partial)
    except (OSError, ValueError, KeyError, TypeError, IndexError) as exc:
        ops, _ = read_ops(pathlib.Path(batch) / "ops.jsonl")
        digest = ops[0].get("register_sha256") if ops else None
        reg = next(
            (_json(f) for f in pathlib.Path(registry).glob("*.json") if sha256_bytes(f.read_bytes()) == digest), {}
        )
        report = unreadable(batch, truth, reg, [f"integrity check failed: {exc}"])
        report.update(
            partial=partial,
            register_sha256=digest,
            seed_sha256=truth["seed_sha256"],
            segment=reg.get("segment"),
            plan_sha256=reg.get("plan_sha256"),
        )
        return report
    reg = info["register"] or {}
    if reg.get("items") is not None:
        keep = set(reg["items"])
        truth = {**truth, "items": [it for it in truth["items"] if it["name"] in keep]}
        truth["n_normal"] = sum(it["category"] == "normal" for it in truth["items"])
        truth["n_abnormal"] = len(truth["items"]) - truth["n_normal"]
        if len(truth["items"]) != len(keep):
            problems.append("segment names parcels that are not in the truth set")
    stream = None
    try:
        if reg.get("line"):
            import physbench

            if reference is None or info["manifest"]["dt"] != 0.002 or problems:
                raise ValueError("invalid continuous registration or timing")
            ref = physbench.Reference.load(reference, reg["reference_digest"])
            m, mp = ref.model, []
            stream = line_audit.Line(sys.modules[__name__], batch, info, truth, m)
            strict = physbench.strict_verify_stream(
                pathlib.Path(batch) / "telemetry",
                ref,
                (),
                frozen_commit=reg["code"]["commit"],
                on_segment=stream.consume,
            )
            stream.finish(strict)
            problems += sorted(stream.problems)
            pkg = stream.pkg
            info["verify"] = strict["summary"]
        else:
            pkg = reader.Package(pathlib.Path(batch) / "telemetry", allow_incomplete=True)
            if pkg.dt != 0.002:
                raise ValueError("manifest.dt != 0.002")
            m, mp = replay.load_model(pkg)
            if not len(pkg.rows["step"]):
                raise ValueError("no recorded steps")
    except (OSError, ValueError, KeyError, TypeError, IndexError, RuntimeError) as e:
        report = unreadable(batch, truth, reg, [*problems, f"package unreadable: {e!r}"])
        report.update(
            partial=partial,
            segment=reg.get("segment"),
            seed_sha256=truth["seed_sha256"],
            plan_sha256=reg.get("plan_sha256"),
            register_sha256=info["ops"][0].get("register_sha256") if info["ops"] else None,
        )
        return report
    problems += [f"model: {x}" for x in mp]
    if stream is None:
        strict = strict_physics(batch, reg, reference, truth)
    if strict.get("physics_benchmark") == "fail":
        problems += [f"physbench: {x}" for x in strict["problems"][:20]]
    elif strict.get("physics_benchmark") == "pass":
        m = mujoco.MjModel.from_binary_path(str(pathlib.Path(reference) / "model.mjb"))  # facts from the reference
    elif reg.get("source") in TRACKS:
        problems.append(f"no frozen-physics check: {strict.get('why')}")
    support = reg.get("support", False)
    support_errors = support_audit.model_errors(m, support)
    if support:
        if reg.get("support_rules") != support_audit.RULES or reg.get("support_audit_sha256") != sha256_bytes(
            pathlib.Path(support_audit.__file__).read_bytes()
        ):
            support_errors.append("support rules changed after registration")
        if strict.get("physics_benchmark") != "pass":
            support_errors.append("missing frozen support verification")
        strict["support_contacts_verified"] = not support_errors
    problems.extend(support_errors)
    cp, present = model_consistency(m, pkg, truth, partial)
    problems += cp
    ph = stream or Physics(pkg, m)
    depths = list(stream.depths.values()) if stream else ph.contact_depths()
    strict["contact_depth_ok"] = not any(x["excess_steps"] for x in depths)
    if stream:
        facts, checked = stream.results, stream.checked
    else:
        facts = {n: ph.parcel(n) for n in present}
        ph.resolve(facts)
        frames = Frames(batch, pkg, m, truth)
        decodes = sorted((o for o in info["ops"] if o.get("kind") == "decode"), key=lambda o: o.get("step") or 0)
        try:
            checked = [frames.check(o) for o in decodes]
        finally:
            for renderer in frames.renderers.values():
                renderer.close()
    problems += [f"frame {c['frame_id']}: {err}" for c in checked for err in c["problems"]]
    reads = {}
    for fr in checked:
        for c in fr["codes"]:
            if fr["verified"] and c["parcel"]:
                reads.setdefault(c["parcel"], []).append(
                    {"frame_id": fr["frame_id"], "step": fr["step"], "text": c["text"]}
                )
    # item cycles (diagnostic): which parcel sat at the stop when the cockpit opened item n
    if stream:
        cycles = stream.cycles
    else:
        cycles = {}
        for e in info["events"]:
            if e["kind"] == "mode" and e["data"].get("item") == "start" and e["step"] in frames.row:
                i = frames.row[e["step"]]
                at = [n for n, f in facts.items() if f["stop"][max(0, i - 50) : i + 1].any()]
                cycles[e["data"].get("item_seq")] = at[0] if len(at) == 1 else None
    commanded = {}
    for o in info["ops"]:
        out = json.dumps(o)
        mo = re.search(r'"outlet": "([A-DQ])"', out)
        if o.get("kind") == "command" and mo and cycles.get(o.get("item_seq")):
            commanded.setdefault(cycles[o["item_seq"]], []).append(mo.group(1))
    last_row = ph.S - 2  # the final row has poses but no contacts yet (contacts lag one step)
    items, seconds = [], ph.t(last_row) - ph.t(0)
    for it in truth["items"]:
        res = {k: it[k] for k in ("seq", "name", "category", "kind", "expected")}
        if it["name"] not in facts:
            res.update(outcome="fail", reasons=["not_in_batch"], misdelivery=False)
            items.append(res)
            continue
        f = facts[it["name"]]
        if stream:
            r = f
            horizon = min(last_row, stream.starts[it["name"]] + round(RULES["item_timeout_s"] / ph.dt))
        else:
            pre = judge(ph, f, it, last_row)
            horizon = last_row
            if pre["available_t"] is not None:
                dl = pre["available_t"] + RULES["item_timeout_s"]
                horizon = min(last_row, int(np.searchsorted(ph.steps * ph.dt, dl, side="right")) - 1)
            horizon = min(
                horizon, int(np.searchsorted(ph.steps * ph.dt, ph.t(0) + RULES["batch_timeout_s"], "right")) - 1
            )
            r = judge(ph, f, it, horizon)
        res.update(r)
        res["timed_out"] = horizon < last_row and r.get("final_outlet") is None
        res["commanded"] = commanded.get(it["name"], [])
        rel_t = r.get("released_t")
        ids = {lab["text"] for lab in it["labels"] if lab["text"]}
        good = [
            x
            for x in reads.get(it["name"], [])
            if x["text"] in ids and rel_t is not None and x["step"] * ph.dt <= rel_t
        ]
        res["reads"] = reads.get(it["name"], [])
        res["real_decode"] = bool(good)
        dropped = bool(r["drops"])
        target = it["expected"]
        wrong = [e for e in r["entries"] if e["outlet"] not in ({target, "Q"} if target != "Q" else {"Q"})]
        if dropped:  # a dropped parcel loses its identity: only quarantine is allowed afterwards
            t_drop = min(d["t"] for d in r["drops"])
            wrong += [e for e in r["entries"] if e["outlet"] != "Q" and e["t0"] >= t_drop and e not in wrong]
        res["wrong_entries"] = wrong
        res["misdelivery"] = bool(wrong)
        side = [b for b in r["brushes"] if b["outlet"] != target] + [
            e for e in r["entries"] if e["outlet"] != target and e not in wrong
        ]
        res["other_outlet_contacts"] = side
        reasons = []
        if stream and r["terminal_lane_s"] < RULES["stable_s"]:
            reasons.append("unstable_terminal_lane")
        if r.get("final_outlet") != target:
            reasons.append(f"final:{r.get('attribution')}" + (f":{r['final_outlet']}" if r.get("final_outlet") else ""))
        if r.get("stable_s", 0) < RULES["stable_s"]:
            reasons.append("unstable")
        if r.get("release_gap_m") is not None and r["release_gap_m"] > RULES["release_gap_m"]:
            reasons.append(f"released_{r['release_gap_m'] * 1000:.0f}mm_above_support")
        if res["misdelivery"]:
            reasons.append("misdelivery")
        if side:
            reasons.append("touched_other_outlet")
        if it["category"] == "normal":
            if dropped:
                reasons.append("dropped")
            if not res["real_decode"]:
                reasons.append("no_attributed_decode_before_release")
        if support:
            check = (
                {"ok": False, "reasons": ["support_model_unverified"]}
                if support_errors
                else r["support"]
                if stream
                else support_audit.audit(ph, f, it, r, horizon, depths)
            )
            res["support"] = check
            reasons.extend(check["reasons"])
        if res["timed_out"]:
            reasons.append("timeout")
        res["reasons"] = reasons
        res["outcome"] = "success" if not reasons else "fail"
        items.append(res)
    for k in ("events",):
        info.pop(k)
    source = reg.get("source", "unregistered")
    if source == "skydive":
        problems.append(DISABLED)
    valid = not problems
    if not valid:
        for res in items:
            if res["outcome"] == "success":
                res["outcome"], res["reasons"] = "fail", [*res["reasons"], "batch_invalid"]
    collisions = stream.collisions if stream else ph.collisions({f["body"] for f in facts.values()})
    dangerous = sum(v["steps"] for v in collisions.values() if v["dangerous"])
    if support:
        strict["support_ok"] = bool(items) and all(x.get("support", {}).get("ok") for x in items)
    strict["accepted"] = bool(
        strict.get("frozen_certified")
        and strict.get("support_ok", True)
        and strict["contact_depth_ok"]
        and not dangerous
        and not reg["code"]["dirty"]
        and reg["grader_sha256"] == sha256_bytes(pathlib.Path(__file__).read_bytes())
        and valid
    )
    nn = sum(i["category"] == "normal" and i["outcome"] == "success" for i in items)
    na = sum(i["category"] == "abnormal" and i["outcome"] == "success" for i in items)
    mis = sum(i["misdelivery"] for i in items)
    man = info["manifest"]
    paused = any(e.get("paused") for e in pkg.events) or any(
        o.get("kind") == "mode" and o.get("paused") for o in info["ops"]
    )
    clock = raw_clock(pkg.rows)
    guard = info["verify"].get("realtime_guard_tripped")
    continuous = man.get("clock") == "continuous" and not paused
    if source in TRACKS and reg.get("clock") == "continuous" and not (continuous and clock["realtime_ok"]):
        problems.append(f"registered continuous, but the raw clock is not real time: {clock}")
        valid = False
        for res in items:
            if res["outcome"] == "success":
                res["outcome"], res["reasons"] = "fail", [*res["reasons"], "batch_invalid"]
    if not valid:
        strict["accepted"] = False
    g = RULES["gate"]
    prov = check_evidence(evidence, info, pkg)
    session = next((o for o in info["ops"] if o.get("kind") == "session"), {})
    ident = session.get("identity") or {}
    identity = {
        **{key: ident[key] for key in ("purpose", "git_commit", "dirty_paths", "sources_sha256") if key in ident},
        "blind_eligible": bool(
            valid
            and truth["split"] == "unseen"
            and ident.get("purpose") == "frozen_candidate"
            and ident.get("dirty_paths") == []
            and ident.get("git_commit") == reg["code"]["commit"]
            and not reg["code"]["dirty"]
            and strict.get("frozen_certified")
        ),
    }
    report = {
        "format": FORMAT,
        "version": VERSION,
        "batch": str(batch),
        "batch_id": reg.get("batch_id"),
        "plan_sha256": reg.get("plan_sha256"),
        "segment": reg.get("segment"),
        "seed_sha256": truth["seed_sha256"],
        "register_sha256": session.get("register_sha256"),
        "start_utc": man.get("start_utc"),
        "wall_ns": [int(pkg.rows["t_wall_ns"][0]), int(pkg.rows["t_wall_ns"][-1])],
        "split": truth["split"],
        "track": source,
        "scored_track": source in SCORED,
        "gate_eligible": source in GATE_TRACKS,
        "partial": partial,
        "valid": valid,
        "problems": problems,
        "clock": {
            "mode": man.get("clock"),
            "paused_events": paused,
            "realtime_guard_tripped": guard,
            "continuous": continuous,
            **clock,
        },
        "denominators": {
            "normal": truth["n_normal"],
            "abnormal": truth["n_abnormal"],
            "total": truth["n_normal"] + truth["n_abnormal"],
        },
        "counts": {
            "normal_success": nn,
            "abnormal_quarantined": na,
            "misdelivery": mis,
            "dangerous_collision_steps": dangerous,
            "frames": len(checked),
            "frames_verified": sum(c["verified"] for c in checked),
        },
        "gate": {
            "normal": f"{nn}/{truth['n_normal']}",
            "abnormal": f"{na}/{truth['n_abnormal']}",
            "misdelivery": f"{mis}/{truth['n_normal'] + truth['n_abnormal']}",
            "pass": bool(
                reg.get("items") is None  # a segment alone never passes; see grade_plan
                and strict["accepted"]
                and (truth["split"] != "unseen" or identity["blind_eligible"])
                and valid
                and continuous
                and clock["realtime_ok"]
                and not partial
                and source in GATE_TRACKS
                and truth["n_normal"] >= 20
                and truth["n_abnormal"] >= 10
                and nn >= g["normal_min"]
                and na >= g["abnormal_min"]
                and mis <= g["misdelivery_max"]
                and dangerous <= g["dangerous_max"]
            ),
        },
        "provenance": provenance_text(reg, prov),
        "provenance_check": prov,
        "physics_benchmark": strict,
        "contact_depths": depths,
        "identity": identity,
        "items": items,
        "frames": checked,
        "collisions": collisions,
        "cycles": {str(k): v for k, v in cycles.items()},
        "rules": RULES,
        "limits": LIMITS,
        "grader": {
            "sha256": sha256_bytes(pathlib.Path(__file__).read_bytes()),
            "seconds": 0.0,
            "steps": ph.S,
            "sim_seconds": round(seconds, 3),
        },
    }
    if stream:
        report.update(line=reg["line"], replicate=reg.get("replicate"))
    succ = [i for i in items if i["outcome"] == "success" and i.get("stable_t0") is not None]
    if (
        valid and continuous and clock["realtime_ok"] and not guard and succ
    ):  # B8: rates only for a continuous, never-paused, valid batch
        walls = pkg.rows["t_wall_ns"]
        a = min(i["available_t"] for i in items if i.get("available_t") is not None)
        b = max(i["stable_t0"] for i in succ)
        wall = (walls[int(round(b / ph.dt)) - int(ph.steps[0])] - walls[int(round(a / ph.dt)) - int(ph.steps[0])]) / 1e9
        report["throughput_per_hour"] = round(len(succ) / wall * 3600, 2) if wall > 0 else None
    report["grader"]["seconds"] = round(time.perf_counter() - t0, 2)
    return report


def public_reads(ops):
    """Only a publication after a matching decode, before the same item closes, enters history."""
    seen = {}
    active = None
    pending = {}
    published = set()
    for row in ops:
        kind, item = row["kind"], row.get("item_seq")
        if kind == "item_start":
            if active is not None or type(item) is not int or item != len(seen) + 1:
                raise ValueError("invalid open item")
            active = item
        elif kind == "item_end":
            if active is None or item != active:
                raise ValueError("invalid closed item")
            seen[item] = published
            active, pending, published = None, {}, set()
        elif active is not None and active == item and kind in ("decode", "scan_public"):
            frame = row.get("frame_id")
            if type(frame) is not int or frame <= 0:
                raise ValueError("invalid public frame")
            if kind == "decode":
                if frame in pending or not isinstance(row.get("texts"), list):
                    raise ValueError("ambiguous frame")
                pending[frame] = {t for t in row["texts"] if isinstance(t, str) and t}
            else:
                published.update(pending.get(frame, ()))
    if active is not None:
        raise ValueError("unclosed item")
    return seen


def check_local_reply(events, ops, commitment):
    """Compare a sealed reply against the public read and completed placement, never infer physical delivery."""
    reply = events[-1].get("local_reply")
    if not commitment or not re.fullmatch("[0-9a-f]{64}", commitment) or not isinstance(reply, dict):
        raise ValueError("reply requires a separate prior commitment")
    if any("local_reply" in e for e in events[:-1]) or reply.get("nonce_sha256") != commitment:
        raise ValueError("wrong commitment or premature reply")
    done = [r for r in ops if r["kind"] == "receipt" and r["status"] == "done"]
    if (
        not done
        or done[-1]["skill"] != "item_done"
        or not any(x[2:] == ["item_done", "done"] for x in events[-1]["receipts"])
    ):
        raise ValueError("no visible closure")
    places = [
        o
        for o in ops
        if o["kind"] == "command"
        and o["cmd"]["skill"] == "place"
        and any(r["skill"] == "place" and r["cmd_id"] == o["cmd"]["cmd_id"] for r in done)
    ]
    if len(places) != 1 or places[0].get("item_seq") != 1:
        raise ValueError("ambiguous placement")
    dest = places[0]["cmd"]["args"]["outlet"]
    reads = public_reads(ops)
    if (
        dest not in list("ABCDQ")
        or dest != reply["outlet"]
        or not re.fullmatch("SA[0-9]{8}", reply["code"])
        or reads != {1: {reply["code"]}}
    ):
        raise ValueError("local reply differs from public read or placement")
    return {"code": reply["code"], "placed_to": dest, "matches_public_read_and_action": True}


def window_evidence(path, ops, prompt_hash, start_utc, reply_sha256=None):
    """Read-only comparison after capture. A visible window never proves who generated the actions."""
    out = {"level": "none", "problems": [], "final_text": None, "system_verified": False}
    try:
        path = pathlib.Path(path).absolute()
        ev = _json(path)
        out["sha256"] = sha256_bytes(path.read_bytes())
        session = ops[0]
        out["source"] = "unverified"
        if (
            session["kind"] != "session"
            or session["source"] not in ("unverified", "skydive")
            or any(o["kind"] == "session" for o in ops[1:])
            or any(o.get("source", session["source"]) != session["source"] for o in ops)
            or ops[-1]["kind"] != "end"
            or ev["format"] != "skyarm-window-evidence-v1"
            or ev["bundle"] != "com.openai.sky.dive"
            or ev["title"] != "SkyArm 合成分拣台"
            or ev["final_text"] is not None
            or not re.fullmatch("[a-f0-9]{32}", ev["challenge"])
            or ev["challenge"] != session["challenge"]
        ):
            raise ValueError("session, challenge or application mismatch")
        if not re.fullmatch("[0-9a-f]{64}", prompt_hash or "") or ev["input_sha256"] != prompt_hash:
            raise ValueError("instructions missing or different from the supplied digest")
        if any(
            type(ev[key]) is not int or ev[key] <= 0
            for key in ("launcher_pid", "browser_pid", "window_id", "launcher_window_id")
        ):
            raise ValueError("invalid window identifiers")
        if ev["browser_pid"] == ev["launcher_pid"] or ev["window_id"] == ev["launcher_window_id"]:
            raise ValueError("windows not distinct")
        commands = [o for o in ops if o["kind"] == "command"]
        ids = [o["cmd"]["cmd_id"] for o in commands]
        terminal = [
            o for o in ops if o["kind"] == "receipt" and o["status"] in ("done", "failed", "dropped", "rejected")
        ]
        if not ids or len({x[-8:] for x in ids}) != len(ids) or sorted(ids) != sorted(o["cmd_id"] for o in terminal):
            raise ValueError("missing or ambiguous command/receipt identity")
        expected = [[x["seq"], x["cmd_id"][-8:], x["skill"], x["status"]] for x in terminal]
        if ev["receipts"] != expected:
            raise ValueError("visible terminal receipts differ from station history")
        parse = datetime.datetime.fromisoformat
        origin = parse(start_utc)
        start, end = parse(ev["start_utc"]), parse(ev["end_utc"])

        def stamp(o):
            return origin + datetime.timedelta(seconds=(o["t_wall_ns"] - session["t_wall_ns"]) / 1e9)

        slack = datetime.timedelta(seconds=2)  # manifest UTC rounded to seconds, session logged before recorder starts
        if not (
            0 <= (end - start).total_seconds() <= 245
            and start <= stamp(commands[0]) + slack
            and end >= stamp(terminal[-1]) - slack
            and 1 <= len(ev["events"]) <= 16
        ):
            raise ValueError("capture does not span command activity")
        history = {}
        typed = working = False
        previous = start
        for i, event in enumerate(ev["events"]):
            t = parse(event["utc"])
            if not previous <= t <= end:
                raise ValueError("unordered capture")
            previous = t
            for side in ("station", "launcher"):
                image = event[side + "_image"]
                file = path.with_suffix(".images") / f"{i:02d}-{side}.jpg"
                if (
                    file.resolve() != file
                    or image["path"] != str(file.relative_to(path.parent))
                    or not file.is_file()
                    or file.stat().st_size > 1024**2
                    or sha256_bytes(file.read_bytes()) != image["sha256"]
                ):
                    raise ValueError("missing or altered event image")
                with Image.open(file) as shot:
                    if shot.format != "JPEG" or max(shot.size) > 1280:
                        raise ValueError("unexpected image format")
                    shot.verify()
            if event["input_visible"] is True and t <= stamp(commands[0]) + slack:
                typed = True
            if typed and event["launcher"] == "working" and t <= stamp(terminal[-1]) + slack:
                working = True
            for row in event["receipts"]:
                if row not in expected or t < stamp(terminal[expected.index(row)]) - slack:
                    raise ValueError("unexpected or premature receipt")
                history[row[0]] = row
        if not working or sorted(history.values()) != expected:
            raise ValueError("missing visible input, Working state or receipts")
        if reply_sha256 is not None or any("local_reply" in e for e in ev["events"]):
            out["local_reply"] = check_local_reply(ev["events"], ops, reply_sha256)
        out.update(level="window_consistent", receipt_count=len(expected), events=len(ev["events"]))
    except (OSError, ValueError, KeyError, IndexError, TypeError, OverflowError, AttributeError):
        out["problems"].append("window evidence missing, incomplete or inconsistent")
    return out


def check_evidence(path, info, pkg) -> dict:
    """Station-derived metadata cannot identify the operator, even when every field matches."""
    reg = info.get("register") or {}
    ops = info.get("ops") or []
    if path and reg.get("source") == "skydive" and ops and ops[0].get("source") == "skydive":
        return window_evidence(path, ops, reg.get("prompt_sha256"), info.get("manifest", {}).get("start_utc"))
    return {"level": "none", "system_verified": False, "problems": [DISABLED] if reg.get("source") == "skydive" else []}


def provenance_text(reg, prov=None) -> str:
    s = reg.get("source")
    if s == "human":
        return "登记为人工，未证实操作者。"
    level = prov.get("level") if isinstance(prov, dict) else None
    if s == "skydive" and level == "window_consistent":
        return "专窗一致性仅供诊断，来源未证实，不得称为 Skydive 成绩。"
    if s == "skydive":
        return "仅登记了来源声明，来源未证实，不得称为 Skydive 成绩。"
    if s == "oracle_truth":
        return "真值驱动的物理调试批次（oracle_truth）：只用于检验评分器，不是任何策略或操作者的成绩。"
    if s == "fixture":
        return "评分夹具（fixture）：摆放式物理场景，不是操作结果，也不是物理实测成绩。"
    return "脚本基线，单列，不与 Skydive 合并。" if s == "script" else "未登记：本批无效。"


def grade_plan(segments_json, truth_path, registry) -> dict:
    """Aggregate a pre-registered segmented run over the full truth set. Every planned segment must be present,
    registered under the plan and valid; otherwise the plan is invalid and its parcels fail. Reported as segmented,
    never as continuous, with the wall span including the gaps between segments and no rate."""
    sj = _json(segments_json)
    pl = find_plan(registry, sj.get("plan_sha256", ""))
    truth = _json(truth_path)
    problems, reports = [], {}
    if pl is None:
        problems.append("plan not pre-registered")
        pl = {"segments": [], "plan_id": None, "source": "unregistered"}
    elif pl["truth_sha256"] != sha256_bytes(pathlib.Path(truth_path).read_bytes()):
        problems.append("plan belongs to another truth set")
    ledger = read_ledger(registry)
    if not any(x["kind"] == "plan" and x["register_sha256"] == sj.get("plan_sha256") for x in ledger):
        problems.append("plan missing from ledger")
    if any(x.get("line") for x in (pl, sj, *sj.get("segments", []), *pl["segments"])):
        problems.append("continuous line cannot be segmented")
    expected = [g["index"] for g in pl["segments"]]
    support = pl.get("support", False)
    if any("support" in x for x in pl["segments"]):
        problems.append("per-segment support override")
    if support and (
        pl.get("support_rules") != support_audit.RULES
        or pl.get("support_audit_sha256") != sha256_bytes(pathlib.Path(support_audit.__file__).read_bytes())
    ):
        problems.append("support plan differs from frozen rules")
    if not support_audit.configuration(support, sj, *sj.get("segments", []), explicit="support" in sj):
        problems.append("segment handoff support differs from plan")
    sequence = [x["index"] for x in sj.get("segments", [])]
    if sequence != expected:
        problems.append("missing, repeated or reordered segments")
    if [x["id"] for x in ledger if x.get("plan_sha256") == sj.get("plan_sha256")] != [
        g["batch_id"] for g in pl["segments"]
    ]:
        problems.append("segment registrations differ from planned order")
    given = {x["index"]: x for x in sj.get("segments", [])}
    previous_end, sessions = 0, set()
    prior_codes = set()
    if pl.get("source") == "skydive":
        problems.append(DISABLED)
    if set(given) - {g["index"] for g in pl["segments"]}:
        problems.append(f"segments not in the plan: {sorted(set(given) - {g['index'] for g in pl['segments']})}")
    items = {}
    for g in pl["segments"]:
        x = given.get(g["index"])
        if x is None:
            problems.append(f"segment {g['index']} missing")
            continue
        r = grade(x["batch_dir"], truth_path, registry, reference=x.get("reference_dir"), evidence=x.get("evidence"))
        if r.get("track", pl["source"]) != pl["source"] or not diagnostic_only(r):
            problems.append(f"segment {g['index']} invalid source or retired provenance")
        if truth["split"] == "unseen" and not r["identity"]["blind_eligible"]:
            problems.append(f"segment {g['index']} ineligible for blind scoring")
        log = pathlib.Path(x["batch_dir"]) / "ops.jsonl"
        if not log.is_file() or not log.stat().st_size or sha256_bytes(log.read_bytes()) != x.get("ops_sha256"):
            problems.append(f"segment {g['index']} handoff log mismatch")
        else:
            ops, _ = read_ops(log)
            session = ops[0] if ops else {}
            if not support_audit.configuration(support, session.get("sim_kwargs", {}), explicit="support" in sj):
                problems.append(f"segment {g['index']} simulator support differs from plan")
            if sj.get("code_history") == "scan_public/v1" or "prior_codes" in session:
                if session.get("prior_codes") != sorted(prior_codes):
                    problems.append(f"segment {g['index']} prior code mismatch")
                try:
                    for codes in public_reads(ops).values():
                        prior_codes.update(codes)
                except ValueError:
                    problems.append(f"segment {g['index']} invalid public scan history")
            challenge = session.get("challenge", "")
            if not challenge or challenge in sessions or sha256_bytes(challenge.encode()) != x.get("session_sha256"):
                problems.append(f"segment {g['index']} repeated or unbound session")
            sessions.add(challenge)
        if r.get("wall_ns"):
            a, b = r["wall_ns"]
            if not previous_end <= x.get("start_ns", -1) <= a <= b <= x.get("end_ns", -1):
                problems.append(f"segment {g['index']} timing mismatch")
            previous_end = x.get("end_ns", b)
        if x.get("operator_exit") not in (None, 0) or x.get("end_reason") != "complete":
            problems.append(f"segment {g['index']} not completed")
        reports[g["index"]] = r
        if (r.get("plan_sha256"), r.get("segment"), r.get("batch_id")) != (
            sj["plan_sha256"],
            g["index"],
            g["batch_id"],
        ):
            problems.append(f"segment {g['index']}: batch is not registered as this plan segment")
        if not r["valid"]:
            problems.append(f"segment {g['index']} invalid: {r['problems'][:3]}")
        if r.get("physics_benchmark", {}).get("physics_benchmark") != "pass":
            problems.append(f"segment {g['index']}: physics replay failed")
        for it in r["items"]:
            if it["name"] in g["names"]:
                items[it["name"]] = it
    walls = [r["wall_ns"] for r in reports.values() if r.get("wall_ns")]
    if walls and (walls[-1][1] - walls[0][0]) / 1e9 > RULES["batch_timeout_s"]:
        problems.append("plan exceeds batch timeout including segment gaps")
    if reports and pl.get("plan_id"):
        start = next(iter(reports.values())).get("start_utc") or ""
        for g in pl["segments"]:
            path = pathlib.Path(registry) / (g["batch_id"] + ".json")
            if path.exists() and _json(path).get("support", False) is not support:
                problems.append("segment support differs from plan")
            if path.exists() and _json(path)["code"]["commit"] != pl["code"]["commit"]:
                problems.append("segment registered under a different commit")
            if path.exists() and _json(path)["registered_utc"] > start:
                problems.append("not all segments pre-registered before first start")
                break
    valid = not problems
    accepted = (
        valid and not pl["code"]["dirty"] and all(r["physics_benchmark"].get("accepted") for r in reports.values())
    )
    prov = {"level": "none", "system_verified": False}
    out_items = []
    for it in truth["items"]:
        res = items.get(it["name"]) or {
            **{k: it[k] for k in ("seq", "name", "category", "kind", "expected")},
            "outcome": "fail",
            "reasons": ["segment_missing"],
            "misdelivery": False,
        }
        if not valid and res["outcome"] == "success":
            res = {**res, "outcome": "fail", "reasons": [*res["reasons"], "plan_invalid"]}
        out_items.append(res)
    nn = sum(i["category"] == "normal" and i["outcome"] == "success" for i in out_items)
    na = sum(i["category"] == "abnormal" and i["outcome"] == "success" for i in out_items)
    mis = sum(bool(i.get("misdelivery")) for i in out_items)
    dang = sum(r["counts"]["dangerous_collision_steps"] for r in reports.values())
    span = (max(b for _, b in walls) - min(a for a, _ in walls)) / 1e9 if walls else None
    inside = sum((b - a) for a, b in walls) / 1e9 if walls else None
    g = RULES["gate"]
    n = truth["n_normal"] + truth["n_abnormal"]
    return {
        "format": FORMAT + "/plan",
        "version": VERSION,
        "kind": "plan",
        "batch_id": pl.get("plan_id"),
        "plan_sha256": sj.get("plan_sha256"),
        "split": truth["split"],
        "seed_sha256": truth["seed_sha256"],
        "track": pl.get("source"),
        "scored_track": pl.get("source") in SCORED,
        "gate_eligible": pl.get("source") in GATE_TRACKS,
        "provenance_check": prov,
        "provenance": provenance_text(pl, prov),
        "physics_benchmark": {"accepted": accepted},
        "mode": "segmented",  # never a continuous 30-parcel run
        "partial": False,
        "valid": valid,
        "problems": problems,
        "denominators": {"normal": truth["n_normal"], "abnormal": truth["n_abnormal"], "total": n},
        "counts": {
            "normal_success": nn,
            "abnormal_quarantined": na,
            "misdelivery": mis,
            "dangerous_collision_steps": dang,
        },  # fmt: skip
        "gate": {
            "normal": f"{nn}/{truth['n_normal']}",
            "abnormal": f"{na}/{truth['n_abnormal']}",
            "misdelivery": f"{mis}/{n}",
            "pass": bool(
                accepted
                and pl.get("source") in GATE_TRACKS
                and truth["n_normal"] >= 20
                and truth["n_abnormal"] >= 10
                and nn >= g["normal_min"]
                and na >= g["abnormal_min"]
                and mis <= g["misdelivery_max"]
                and dang <= g["dangerous_max"]
            ),
        },  # fmt: skip
        "wall": {
            "span_s_incl_gaps": span,
            "inside_segments_s": inside,
            "gaps_s": None if span is None else span - inside,
            "segments": len(walls),
        },  # fmt: skip
        "segments": {
            str(k): {
                "batch_id": r["batch_id"],
                "valid": r["valid"],
                "gate": {**r["gate"], "pass": False},  # An individual segment never passes the batch gate.
                "physics_benchmark": r["physics_benchmark"],
                "collisions": r["collisions"],
                "clock": r["clock"],
                "counts": r["counts"],
                "contact_depths": r.get("contact_depths", []),
                "provenance_check": r.get("provenance_check") if diagnostic_only(r) else prov,
                "problems": r["problems"][:5],
            }
            for k, r in reports.items()
        },  # fmt: skip
        "items": out_items,
        "rules": RULES,
        "limits": LIMITS,
    }


def diagnostic_only(report):
    """Treat old reports, including embedded segment results, as untrusted input."""
    check = report.get("provenance_check")
    if check is None:
        check = {}
    gate = report.get("gate", {})
    if not isinstance(gate, dict):
        return False
    if report.get("scored_track", True) is not True and (
        report.get("valid") is not False or gate.get("pass") is not False
    ):
        return False
    segments = report.get("segments", {})
    return (
        isinstance(check, dict)
        and report.get("level", "none") == "none"
        and report.get("provenance_level", "none") == "none"
        and report.get("system_verified", False) is False
        and report.get("source", report.get("track")) == report.get("track")
        and check.get("source", report.get("track")) in (report.get("track"), "unverified")
        and check.get("level", "none")
        in (("none", "window_consistent") if report.get("track") == "skydive" else ("none",))
        and check.get("system_verified", False) is False
        and isinstance(segments, dict)
        and all(
            isinstance(seg, dict)
            and seg.get("track", report.get("track")) == report.get("track")
            and diagnostic_only(seg)
            for seg in segments.values()
        )
    )


def summarize(paths, registry, seed_ledger=None) -> dict:
    """One track and split per summary, over the COMPLETE ledger: every batch and plan registered for that track and
    split must be present exactly once (invalid, aborted and bad ones included), so nobody can pick the best runs.
    Plan segments only count through their plan report; partial, oracle_truth and fixture runs never count.
    An unseen split needs its seed commitment in the dataset seed ledger."""
    reps = [_json(p) for p in paths]
    tracks = {r["track"] for r in reps}
    if len(tracks) != 1:
        raise ValueError(f"mixed sources in one summary: {sorted(tracks)}")
    track = tracks.pop()
    if track == "skydive":
        raise ValueError(DISABLED)
    if track not in SCORED:
        raise ValueError(f"track {track!r} is a debugging or fixture run and never enters a score summary")
    if any(type(r.get("valid")) is not bool or not diagnostic_only(r) for r in reps):
        raise ValueError("retired or incompatible provenance in report, regrade from original batch")
    splits = {r["split"] for r in reps}
    if len(splits) != 1:
        raise ValueError(f"mixed splits in one summary: {sorted(splits)}")
    split = splits.pop()
    if any(r.get("partial") is not False or r.get("segment") is not None for r in reps):
        raise ValueError("partial runs and single plan segments never enter a summary (use the plan report)")
    want = [
        x["id"]
        for x in read_ledger(registry)
        if x.get("source") == track and x.get("split") == split and not x.get("plan_sha256")
    ]
    if split == "unseen" and pathlib.Path(registry).resolve() == ROOT / "runner/out/registry":
        slots = ROOT / "evaluation/out/sealed-ledger" / track
        for slot in slots.glob("*"):
            if not (slot / "registered.json").is_file() or _json(slot / "registered.json")["batch_id"] not in want:
                raise ValueError("unaccounted sealed attempt, including a crash before registration")
    got = [r["batch_id"] for r in reps]
    if sorted(got) != sorted(want) or len(set(got)) != len(got):
        missing, extra = sorted(set(want) - set(got)), sorted(set(got) - set(want))
        raise ValueError(f"summary must cover the whole ledger once: missing {missing}, unregistered {extra}")
    variants = set()
    for r in reps:
        entry = _json(pathlib.Path(registry) / (r["batch_id"] + ".json"))
        variants.add((entry.get("support", False), entry.get("line")))
        if len(variants) > 1:
            raise ValueError("mixed support or line variants")
        field = "plan_sha256" if "plan_id" in entry else "register_sha256"
        digest = sha256_bytes((pathlib.Path(registry) / (r["batch_id"] + ".json")).read_bytes())
        if r.get(field) != digest or r.get("seed_sha256") != entry["seed_sha256"]:
            raise ValueError("report does not match its registration")
        expected_n = len(entry["order"]) if "order" in entry else entry["n_normal"] + entry["n_abnormal"]
        if r["denominators"]["total"] != expected_n:
            raise ValueError("report denominator differs from registration")
        if split == "unseen":
            seed_record(entry, entry["truth_sha256"], seed_ledger)
            if r["valid"] and not r.get("physics_benchmark", {}).get("accepted"):
                raise ValueError("unseen score lacks physical acceptance")
    out = {"track": track, "split": split, "batches": len(reps), "valid_batches": sum(r["valid"] for r in reps)}
    out["gate_eligible"] = track in GATE_TRACKS
    out["provenance"] = provenance_text({"source": track})
    out["modes"] = sorted({r.get("mode", "continuous") for r in reps})
    for k in ("normal_success", "abnormal_quarantined"):
        out[k] = sum(r["counts"][k] for r in reps if r["valid"] is True)
    for k in ("misdelivery", "dangerous_collision_steps"):
        out[k] = sum(r["counts"][k] for r in reps)
    out["denominator"] = sum(r["denominators"]["total"] for r in reps)
    return out


def valid_score(r):
    return r["valid"] is True and r["track"] in SCORED and diagnostic_only(r) and r.get("scored_track", True) is True


def report_status(r):
    """Render a fresh source decision even for reports predating the source policy."""
    track = r["track"]
    valid = valid_score(r)
    eligible = track in GATE_TRACKS and r.get("gate_eligible", True) is True
    return {
        "provenance": provenance_text({"source": track}),
        "gate_eligible": eligible,
        "pass": valid and eligible and r["gate"]["pass"] is True,
    }


def markdown(r) -> str:
    c = r["counts"]
    valid = valid_score(r)
    status = report_status(r)
    source = status["provenance"]
    passed = status["pass"]
    clock = r.get("clock", {})

    lines = [
        f"# 评分报告 {r['batch_id']}",
        "",
        f"- 来源：{r['track']}。{source}",
        f"- 有效：{'是' if valid else '否'}；样本集 {r['split']}；{'部分批次，不计关卡' if r['partial'] else '整批'}",
        f"- 时钟：{clock.get('mode', r.get('mode', '未知'))}，暂停事件 {clock.get('paused_events', '未知')}，"
        f"滞后守卫触发 {clock.get('realtime_guard_tripped', '未知')}",
        f"- 正常件 {r['gate']['normal']}，异常隔离 {r['gate']['abnormal']}，误投 {r['gate']['misdelivery']}，"
        f"危险碰撞步数 {c['dangerous_collision_steps']}，关卡 {'通过' if passed else '未通过'}",
        f"- 扫码帧 {c.get('frames', '未列出')} 张，核实 {c.get('frames_verified', '未列出')} 张",
        "",
        "| 序 | 包裹 | 类别 | 应到 | 物理归属 | 结果 | 原因 |",
        "|---|---|---|---|---|---|---|",
    ]
    for i in r["items"]:
        lines.append(
            f"| {i['seq']} | {i['name']} | {i['kind']} | {i['expected']} | {i.get('final_outlet') or '-'} "
            f"| {i['outcome']} | {', '.join(i['reasons'])} |"
        )
    lines.extend(
        [
            "",
            "## 物理验收",
            f"通过：{bool(r['physics_benchmark'].get('accepted'))}",
            "",
            "| 包裹 | 接触几何 | 最大穿透 mm | 峰值时刻 s | 超限时长 s | 峰值力 N | 时刻 s |",
            "|---|---|---|---|---|---|---|",
        ]
    )
    for x in r.get("contact_depths", []):
        lines.append(
            f"| {x['parcel']} | {x['geom']} | {x['peak_mm']} | {x['peak_s']:.3f} | "
            f"{x['excess_s']:.3f} | {x['impact_n']} | {x['impact_s']:.3f} |"
        )
    lines += [
        "",
        "## 问题",
        *[f"- {p}" for p in r["problems"] or ["无"]],
        "",
        "## 隔离局限",
        *[f"- {x}" for x in r["limits"]],
        "",
    ]
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    rg = sub.add_parser("register")
    rg.add_argument("--truth", required=True)
    rg.add_argument("--source", required=True, choices=SOURCES)
    rg.add_argument("--clock", default="continuous")
    rg.add_argument("--registry", required=True)
    rg.add_argument("--seed-ledger")
    rg.add_argument("--plan")
    rg.add_argument("--segment", type=int)
    rg.add_argument("--reference-digest")
    rg.add_argument("--line", choices=[LINE])
    rg.add_argument("--prompt-sha256")
    rg.add_argument("--support", action="store_true")
    rf = sub.add_parser("reference")
    rf.add_argument("--line", choices=[LINE])
    rf.add_argument("--support", action="store_true")
    rf.add_argument("--station", required=True)
    rf.add_argument("--names", nargs="*")
    rf.add_argument("--out", required=True)
    gr = sub.add_parser("grade")
    gr.add_argument("batch")
    gr.add_argument("--truth", required=True)
    gr.add_argument("--registry", required=True)
    gr.add_argument("--out")
    gr.add_argument("--partial", action="store_true")
    gr.add_argument("--reference")
    gr.add_argument("--evidence", help="post-run provenance evidence (skydive), never part of the registration")
    pl = sub.add_parser("plan")
    pl.add_argument("--truth", required=True)
    pl.add_argument("--support", action="store_true")
    pl.add_argument("--station", required=True)
    pl.add_argument("--source", required=True, choices=TRACKS)
    pl.add_argument("--clock", default="continuous")
    pl.add_argument("--registry", required=True)
    pl.add_argument("--segment-size", type=int, default=3)
    pl.add_argument("--seed-ledger")
    pl.add_argument("--prompt-sha256")
    fs = sub.add_parser("faults")
    fs.add_argument("--truth", required=True)
    fs.add_argument("--names", nargs="+", required=True)
    fs.add_argument("--out", required=True)
    gp = sub.add_parser("grade-plan")
    gp.add_argument("segments")
    gp.add_argument("--truth", required=True)
    gp.add_argument("--registry", required=True)
    gp.add_argument("--out")
    sm = sub.add_parser("summarize")
    sm.add_argument("reports", nargs="+")
    sm.add_argument("--registry", required=True)
    sm.add_argument("--seed-ledger")
    ae = sub.add_parser("evidence")
    ae.add_argument("batch")
    ae.add_argument("--evidence", required=True)
    ae.add_argument("--prompt-sha256", required=True)
    ae.add_argument("--reply-sha256")
    a = ap.parse_args(argv)
    if a.cmd == "evidence":
        b = pathlib.Path(a.batch)
        ops, errors = read_ops(b / "ops.jsonl")
        manifest = b / "telemetry/manifest.json"
        if (
            errors
            or not ops
            or not manifest.is_file()
            or ops[-1].get("manifest_sha256") != sha256_bytes(manifest.read_bytes())
        ):
            ap.error("incomplete or unbound station log")
        r = window_evidence(a.evidence, ops, a.prompt_sha256, _json(manifest).get("start_utc"), a.reply_sha256)
        print(json.dumps(r, ensure_ascii=False))
        return int(r["level"] != "window_consistent")
    if a.cmd == "register":
        h, p = register(
            a.truth,
            a.source,
            a.clock,
            a.registry,
            reference_digest=a.reference_digest,
            plan=a.plan,
            segment=a.segment,
            seed_ledger=a.seed_ledger,
            support=a.support,
            line=a.line,
            prompt_sha256=a.prompt_sha256,
        )
        print(json.dumps({"register_sha256": h, "path": str(p), "seed_sha256": _json(p)["seed_sha256"],
                          "batch_id": _json(p)["batch_id"]}))  # fmt: skip
        return 0
    if a.cmd == "plan":
        h, p = plan(
            a.truth,
            a.station,
            a.source,
            a.clock,
            a.registry,
            a.segment_size,
            a.prompt_sha256,
            a.seed_ledger,
            support=a.support,
        )
        print(json.dumps({"plan_sha256": h, "path": str(p)}))
        return 0
    if a.cmd == "faults":
        pathlib.Path(a.out).write_text(json.dumps(fault_spec(_json(a.truth), a.names), indent=1) + "\n")
        return 0
    if a.cmd == "grade-plan":
        r = grade_plan(a.segments, a.truth, a.registry)
        out = pathlib.Path(a.out or ROOT / "evaluation" / "out" / "grades" / str(r["batch_id"]))
        out.mkdir(parents=True, exist_ok=True)
        (out / "report.json").write_text(json.dumps(r, indent=1, ensure_ascii=False, default=float) + "\n")
        print(
            json.dumps(
                {"report": str(out / "report.json"), "valid": r["valid"], **r["gate"], **report_status(r)},
                ensure_ascii=False,
            )
        )
        return 0 if r["valid"] else 1
    if a.cmd == "reference":
        print(
            json.dumps(
                {
                    "reference_digest": build_reference(a.station, a.names, a.out, support=a.support, line=a.line),
                    "path": a.out,
                }
            )
        )
        return 0
    if a.cmd == "summarize":
        print(json.dumps(summarize(a.reports, a.registry, a.seed_ledger), indent=1))
        return 0
    r = grade(a.batch, a.truth, a.registry, a.partial, a.reference, a.evidence)
    out = pathlib.Path(a.out or ROOT / "evaluation" / "out" / "grades" / (r["batch_id"] or pathlib.Path(a.batch).name))
    out.mkdir(parents=True, exist_ok=True)
    (out / "report.json").write_text(json.dumps(r, indent=1, ensure_ascii=False, default=float) + "\n")
    (out / "report.md").write_text(markdown(r))
    print(
        json.dumps(
            {"report": str(out / "report.json"), "valid": r["valid"], **r["gate"], **report_status(r)},
            ensure_ascii=False,
        )
    )
    return 0 if r["valid"] else 1


if __name__ == "__main__":
    sys.exit(main())
