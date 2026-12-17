"""Independent grader: a separate process run after the batch. It reads the batch directory read-only and decides
every outcome from recorded physics and pixels. Commands, receipts, item_done clicks and station self-reports are
diagnostics only; nothing is ever scored "because the operator asked for it".

Usage (repo root):
  sim/.venv/bin/python -I evaluation/grade.py register --truth T --source script|skydive|human|oracle_truth|fixture \
      --clock continuous --registry DIR [--provenance FILE]      -> prints register_sha256 for Station/run_batch
  sim/.venv/bin/python -I evaluation/grade.py grade BATCH --truth T --registry DIR [--out DIR] [--partial]
  sim/.venv/bin/python -I evaluation/grade.py summarize REPORT.json...   one track per summary; oracle/fixture refused

Batch layout (cockpit/batch.py v1, see README): telemetry/ (Recorder package), ops.jsonl, frames/, batch.json.
"""

import argparse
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
sys.path[:0] = [str(ROOT), str(ROOT / "telemetry")]
import reader  # noqa: E402
import replay  # noqa: E402

from perception import decoder  # noqa: E402

FORMAT = "skyarm-eval-report"
VERSION = 1
G = 9.81
# Frozen with the code; changed only before a freeze and never to make a batch pass (0001 section 7, acceptance F).
RULES = {
    "stable_s": 0.5,  # stable support after the last robot contact
    "bear_frac": 0.5,  # a zone "bears" the parcel when its summed normal force >= this x m g
    "touch_frac": 0.05,  # below this a contact is noise, above it the zone is touched
    "entry_s": 0.1,  # bearing support by an outlet for this long is an entry into it, held or not
    "release_gap_m": 0.010,  # parcel fall between release and first support contact
    "drop_free_s": 0.1,  # contact-free flight right after robot contact (about 49 mm of fall) is a drop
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
SCORED = ("script", "skydive", "human")  # oracle_truth and fixture runs never enter a score summary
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
def register(truth_path, source, clock, registry, provenance=None, batch_id=None) -> tuple[str, pathlib.Path]:
    if source not in SOURCES:
        raise ValueError(f"source must be one of {SOURCES}")
    if clock not in ("continuous", "paused"):
        raise ValueError("clock must be continuous or paused")
    truth_b = pathlib.Path(truth_path).read_bytes()
    t = json.loads(truth_b)
    git = ["git", "-C", str(ROOT)]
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
        "code": {
            "commit": subprocess.run([*git, "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip(),
            "dirty": bool(subprocess.run([*git, "status", "--porcelain"], capture_output=True, text=True).stdout),
        },
        "provenance_sha256": sha256_bytes(pathlib.Path(provenance).read_bytes()) if provenance else None,
    }
    reg = pathlib.Path(registry)
    reg.mkdir(parents=True, exist_ok=True)
    path = reg / f"{rec['batch_id']}.json"
    if path.exists():
        raise FileExistsError(path)
    body = (json.dumps(rec, indent=1, sort_keys=True) + "\n").encode()
    path.write_bytes(body)
    h = sha256_bytes(body)
    ledger = reg / "ledger.jsonl"
    prev = sha256_bytes(ledger.read_bytes().splitlines()[-1]) if ledger.exists() and ledger.read_bytes() else "0" * 64
    with open(ledger, "ab") as f:
        f.write(json.dumps({"batch_id": rec["batch_id"], "register_sha256": h, "prev": prev}).encode() + b"\n")
    return h, path


# ---- batch loading and integrity ----------------------------------------------------------------------------------
def read_ops(path) -> tuple[list[dict], list[str]]:
    """ops.jsonl: one JSON object per line, `prev` = SHA-256 of the previous line including its newline."""
    p, out, prev = [], [], "0" * 64
    if not path.exists():
        return [], ["ops.jsonl missing"]
    for i, raw in enumerate(path.read_bytes().splitlines(keepends=True)):
        o = json.loads(raw)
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
    v = reader.verify(tel)
    p += [f"telemetry: {x}" for x in v["problems"]]
    ops, op = read_ops(batch / "ops.jsonl")
    p += op
    kinds = [o.get("kind") for o in ops]
    session = next((o for o in ops if o.get("kind") == "session"), None)
    end = next((o for o in ops if o.get("kind") == "end"), None)
    if end is None or kinds[-1:] != ["end"]:
        p.append("no termination: ops.jsonl does not end with an end line (crash, abort or truncation)")
    elif (tel / "manifest.json").exists() and end.get("manifest_sha256") != sha256_bytes(
        (tel / "manifest.json").read_bytes()
    ):
        p.append("end line: telemetry manifest hash differs (package replaced after the batch ended)")
    reg_sha = session.get("register_sha256") if session else None
    reg_path = next((f for f in pathlib.Path(registry).glob("*.json") if sha256_bytes(f.read_bytes()) == reg_sha), None)
    reg = _json(reg_path) if reg_path else None
    if reg is None:
        p.append("batch not pre-registered: no registry entry with the session's register_sha256")
    ledger = pathlib.Path(registry) / "ledger.jsonl"
    if reg is not None and not (
        ledger.exists()
        and any(json.loads(x).get("register_sha256") == reg_sha for x in ledger.read_text().splitlines())
    ):
        p.append("registration missing from the ledger")
    man = _json(tel / "manifest.json") if (tel / "manifest.json").exists() else {}
    events = []
    if (tel / "events.jsonl").exists():
        events = [json.loads(x) for x in (tel / "events.jsonl").read_bytes().splitlines()]
    start = next((e for e in events if e["kind"] == "mode" and e["data"].get("batch") == "start"), None)
    if start is None or start["data"].get("register_sha256") != reg_sha:
        p.append("telemetry batch-start event missing or bound to another registration")
    if not any(e["kind"] == "mode" and e["data"].get("batch") == "end" for e in events):
        p.append("telemetry has no batch-end event")
    truth_sha = sha256_bytes(pathlib.Path(truth["_path"]).read_bytes())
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
            elif b != "world" and mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, b) >= 0:
                z = "parcel"  # free bodies other than robot parts
            else:
                z = "fixture"
            self.gzone[g] = self.zones[z]
        self.is_robot = self.gside > 0
        # all contacts flattened, with their row index
        segs = pkg.segments
        self.c_row = np.concatenate(
            [
                np.repeat(np.arange(len(s["step"])) + off, s["contact_n_pre"])
                for s, off in zip(segs, self._offs(), strict=True)
            ]
        )
        self.c_geom = np.concatenate([s["contact_geom"] for s in segs]).reshape(-1, 2)
        self.c_fn = np.maximum(np.concatenate([s["contact_force"] for s in segs]).reshape(-1, 6)[:, 0], 0.0)
        self.end_stop = gname.index("end_stop") if "end_stop" in gname else -1

    def _offs(self):
        o, out = 0, []
        for s in self.pkg.segments:
            out.append(o)
            o += len(s["step"])
        return out

    def t(self, i):
        return float(self.steps[i] * self.dt)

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
    for a, b in _runs(total == 0):
        if a > 0 and robot[a - 1] and (b - a) * dt >= R["drop_free_s"]:
            fall = float(f["pos"][a - 1, 2] - f["pos"][min(b, horizon), 2])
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
        rgb = np.asarray(Image.open(png).convert("RGB"))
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
    s = [np.cross(q[(i + 1) % 4] - q[i], pt - q[i]) for i in range(4)]
    return all(x >= 0 for x in s) or all(x <= 0 for x in s)


# ---- grading ------------------------------------------------------------------------------------------------------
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
        "partial": False,
        "valid": False,
        "problems": problems,
        "clock": {},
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
        "items": items,
        "frames": [],
        "collisions": {},
        "cycles": {},
        "rules": RULES,
        "limits": LIMITS,
        "grader": {"sha256": sha256_bytes(pathlib.Path(__file__).read_bytes())},
    }


def grade(batch, truth_path, registry, partial=False) -> dict:
    t0 = time.perf_counter()
    truth = _json(truth_path)
    truth["_path"] = str(truth_path)
    info, problems = integrity(batch, truth, registry, partial)
    reg = info["register"] or {}
    try:
        pkg = reader.Package(pathlib.Path(batch) / "telemetry", allow_incomplete=True)
        m, mp = replay.load_model(pkg)
        if not len(pkg.rows["step"]):
            raise ValueError("no recorded steps")
    except (OSError, ValueError, KeyError) as e:
        return unreadable(batch, truth, reg, [*problems, f"package unreadable: {e!r}"])
    problems += [f"model: {x}" for x in mp]
    cp, present = model_consistency(m, pkg, truth, partial)
    problems += cp
    ph = Physics(pkg, m)
    facts = {n: ph.parcel(n) for n in present}
    ph.resolve(facts)
    frames = Frames(batch, pkg, m, truth)
    decodes = sorted((o for o in info["ops"] if o.get("kind") == "decode"), key=lambda o: o.get("step") or 0)
    checked = [frames.check(o) for o in decodes]
    reads = {}
    for fr in checked:
        for c in fr["codes"]:
            if fr["verified"] and c["parcel"]:
                reads.setdefault(c["parcel"], []).append(
                    {"frame_id": fr["frame_id"], "step": fr["step"], "text": c["text"]}
                )
    # item cycles (diagnostic): which parcel sat at the stop when the cockpit opened item n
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
    last_row = ph.S - 1
    items, seconds = [], ph.t(last_row) - ph.t(0)
    for it in truth["items"]:
        res = {k: it[k] for k in ("seq", "name", "category", "kind", "expected")}
        if it["name"] not in facts:
            res.update(outcome="fail", reasons=["not_in_batch"], misdelivery=False)
            items.append(res)
            continue
        f = facts[it["name"]]
        pre = judge(ph, f, it, last_row)
        horizon = last_row
        if pre["available_t"] is not None:
            dl = pre["available_t"] + RULES["item_timeout_s"]
            horizon = min(last_row, int(np.searchsorted(ph.steps * ph.dt, dl, side="right")) - 1)
        horizon = min(horizon, int(np.searchsorted(ph.steps * ph.dt, ph.t(0) + RULES["batch_timeout_s"], "right")) - 1)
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
        if res["timed_out"]:
            reasons.append("timeout")
        res["reasons"] = reasons
        res["outcome"] = "success" if not reasons else "fail"
        items.append(res)
    for k in ("events",):
        info.pop(k)
    source = reg.get("source", "unregistered")
    valid = not problems
    if not valid:
        for res in items:
            if res["outcome"] == "success":
                res["outcome"], res["reasons"] = "fail", [*res["reasons"], "batch_invalid"]
    collisions = ph.collisions({f["body"] for f in facts.values()})
    dangerous = sum(v["steps"] for v in collisions.values() if v["dangerous"])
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
    if source in SCORED and reg.get("clock") == "continuous" and not (continuous and clock["realtime_ok"]):
        problems.append(f"registered continuous, but the raw clock is not real time: {clock}")
        valid = False
        for res in items:
            if res["outcome"] == "success":
                res["outcome"], res["reasons"] = "fail", [*res["reasons"], "batch_invalid"]
    g = RULES["gate"]
    report = {
        "format": FORMAT,
        "version": VERSION,
        "batch": str(batch),
        "batch_id": reg.get("batch_id"),
        "split": truth["split"],
        "track": source,
        "scored_track": source in SCORED,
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
                valid
                and not partial
                and source in SCORED
                and truth["n_normal"] >= 20
                and truth["n_abnormal"] >= 10
                and nn >= g["normal_min"]
                and na >= g["abnormal_min"]
                and mis <= g["misdelivery_max"]
                and dangerous <= g["dangerous_max"]
            ),
        },
        "provenance": provenance_text(reg),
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


def provenance_text(reg) -> str:
    s = reg.get("source")
    if s == "skydive" and reg.get("provenance_sha256"):
        return "在 Skydive 会话期间完成，应用内记录与会话记录一致，未做系统级来源验证。"
    if s == "skydive":
        return "登记为 Skydive，但没有会话记录证据：来源未证实，不得称为 Skydive 成绩。"
    if s == "oracle_truth":
        return "真值驱动的物理调试批次（oracle_truth）：只用于检验评分器，不是任何策略或操作者的成绩。"
    if s == "fixture":
        return "评分夹具（fixture）：摆放式物理场景，不是操作结果，也不是物理实测成绩。"
    return {"script": "脚本基线，单列，不与 Skydive 合并。", "human": "人工操作，单列。"}.get(s, "未登记：本批无效。")


def summarize(paths) -> dict:
    """One track per summary. Refuses mixed sources and any oracle_truth/fixture batch (0001 B8)."""
    reps = [_json(p) for p in paths]
    tracks = {r["track"] for r in reps}
    if len(tracks) != 1:
        raise ValueError(f"mixed sources in one summary: {sorted(tracks)}")
    track = tracks.pop()
    if track not in SCORED:
        raise ValueError(f"track {track!r} is a debugging or fixture run and never enters a score summary")
    splits = {r["split"] for r in reps}
    if len(splits) != 1:
        raise ValueError(f"mixed splits in one summary: {sorted(splits)}")
    out = {"track": track, "split": splits.pop(), "batches": len(reps), "valid_batches": sum(r["valid"] for r in reps)}
    for k in ("normal_success", "abnormal_quarantined", "misdelivery", "dangerous_collision_steps"):
        out[k] = sum(r["counts"][k] for r in reps)
    out["denominator"] = sum(r["denominators"]["total"] for r in reps)
    return out


def markdown(r) -> str:
    c = r["counts"]
    lines = [
        f"# 评分报告 {r['batch_id']}",
        "",
        f"- 来源：{r['track']}。{r['provenance']}",
        f"- 有效：{'是' if r['valid'] else '否'}；样本集 {r['split']}；"
        f"{'部分批次，不计关卡' if r['partial'] else '整批'}",
        f"- 时钟：{r['clock']['mode']}，暂停事件 {r['clock']['paused_events']}，滞后守卫触发 "
        f"{r['clock']['realtime_guard_tripped']}",
        f"- 正常件 {r['gate']['normal']}，异常隔离 {r['gate']['abnormal']}，误投 {r['gate']['misdelivery']}，"
        f"危险碰撞步数 {c['dangerous_collision_steps']}，关卡 {'通过' if r['gate']['pass'] else '未通过'}",
        f"- 扫码帧 {c['frames']} 张，核实 {c['frames_verified']} 张",
        "",
        "| 序 | 包裹 | 类别 | 应到 | 物理归属 | 结果 | 原因 |",
        "|---|---|---|---|---|---|---|",
    ]
    for i in r["items"]:
        lines.append(
            f"| {i['seq']} | {i['name']} | {i['kind']} | {i['expected']} | {i.get('final_outlet') or '-'} "
            f"| {i['outcome']} | {', '.join(i['reasons'])} |"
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
    rg.add_argument("--provenance")
    gr = sub.add_parser("grade")
    gr.add_argument("batch")
    gr.add_argument("--truth", required=True)
    gr.add_argument("--registry", required=True)
    gr.add_argument("--out")
    gr.add_argument("--partial", action="store_true")
    sm = sub.add_parser("summarize")
    sm.add_argument("reports", nargs="+")
    a = ap.parse_args(argv)
    if a.cmd == "register":
        h, p = register(a.truth, a.source, a.clock, a.registry, a.provenance)
        print(json.dumps({"register_sha256": h, "path": str(p)}))
        return 0
    if a.cmd == "summarize":
        print(json.dumps(summarize(a.reports), indent=1))
        return 0
    r = grade(a.batch, a.truth, a.registry, a.partial)
    out = pathlib.Path(a.out or ROOT / "evaluation" / "out" / "grades" / (r["batch_id"] or pathlib.Path(a.batch).name))
    out.mkdir(parents=True, exist_ok=True)
    (out / "report.json").write_text(json.dumps(r, indent=1, ensure_ascii=False, default=float) + "\n")
    (out / "report.md").write_text(markdown(r))
    print(json.dumps({"report": str(out / "report.json"), "valid": r["valid"], **r["gate"]}, ensure_ascii=False))
    return 0 if r["valid"] else 1


if __name__ == "__main__":
    sys.exit(main())
