"""Strict frozen-physics benchmark check for a recorded package. General verify/replay stay as they are.

A package only proves "this trajectory follows from this model.mjb". A plant that edits the model or the state before
the recorder attaches (friction x5, gravcomp, gravity, a pre-applied force) writes the edited model into the package
and passes general replay. This check takes the model from OUTSIDE the package: either a clean rebuild handed in by
the caller (evaluation/ builds Sim(parcels) from frozen source), or a pre-registered reference directory whose digest
the caller supplies. It never trusts hashes the recorder wrote.

Strict pass needs all of:
  1. reader.verify ok and the package closed, starting at step 0, t = 0;
  2. every MjModel array, size and option of the package model.mjb equals the reference, except elements on the
     caller's randomization list, which must lie inside its bounds;
  3. the package model.xml, compiled with the package assets, equals the reference XML compiled the same way;
  4. the first checkpoint (full integration state: qpos, qvel, act, ctrl, applied forces, eq_active, mocap) equals the
     reference initial state, except listed init.qpos / init.qvel elements;
  5. one continuous replay from that state with the REFERENCE model (listed randomized values copied in) and the
     recorded ctrl_pre / surfacevel_pre reproduces all body poses, sensors, contacts and checkpoints exactly.

Usage: python physbench.py PACKAGE --reference REFDIR --reference-digest SHA256 [--allow allow.json]
       python physbench.py digest REFDIR     prints the digest of a reference directory (for pre-registration)
"""

import argparse
import copy
import hashlib
import json
import pathlib
import platform
import re
import sys

import mujoco
import numpy as np

import reader
from recorder import contact_forces

STATE_SPEC = mujoco.mjtState.mjSTATE_INTEGRATION
FORMAT = "skyarm-physbench"
VERSION = 1
# headline categories, first match wins; everything else is "other"
CATEGORIES = (
    ("gravity", re.compile(r"^opt\.gravity$")),
    ("gravcomp", re.compile(r"gravcomp")),
    ("friction", re.compile(r"friction|fricmix")),
    ("mass_inertia", re.compile(r"^body_(mass|subtreemass|inertia|ipos|iquat)$|^dof_(armature|M0|invweight)")),
    (
        "collision_constraint_switches",
        re.compile(r"contype|conaffinity|^opt\.(disable|enable)|^eq_|^pair_|^exclude_|condim|margin|gap|sol(ref|imp)"),
    ),
    ("solver_options", re.compile(r"^opt\.")),
    ("initial_state", re.compile(r"^init\.")),
)
NAMED = {  # field prefix -> object type for allow-list names
    "body_": mujoco.mjtObj.mjOBJ_BODY,
    "geom_": mujoco.mjtObj.mjOBJ_GEOM,
    "jnt_": mujoco.mjtObj.mjOBJ_JOINT,
    "actuator_": mujoco.mjtObj.mjOBJ_ACTUATOR,
    "site_": mujoco.mjtObj.mjOBJ_SITE,
}


def runtime_platform() -> dict:
    """What bitwise replay depends on. Records from another OS, CPU or MuJoCo build are calibration data only."""
    return {"mujoco": mujoco.__version__, "system": platform.system(), "machine": platform.machine().lower()}


def category(field: str) -> str:
    return next((c for c, rx in CATEGORIES if rx.search(field)), "other")


# visual settings, asset file paths, and the compile signature, which MJB does not store (loads as 0)
NOT_PHYSICS = {"opt", "vis", "stat", "paths", "npaths", "signature"}


def model_fields(m) -> dict:
    """Every array, size and option of an MjModel, keyed by attribute name ('opt.x' for options)."""
    f = {}
    for k in dir(m):
        if k.startswith("_") or k in NOT_PHYSICS:
            continue
        v = getattr(m, k)
        if isinstance(v, np.ndarray):
            f[k] = v.copy()
        elif isinstance(v, (int, float)) and not isinstance(v, bool):
            f[k] = np.asarray(v)
    for k in dir(m.opt):
        v = getattr(m.opt, k)
        if not k.startswith("_") and not callable(v):
            f["opt." + k] = np.array(v)
    return f


def state_parts(m) -> dict:
    """name -> slice of the mjSTATE_INTEGRATION vector, in MuJoCo's bit order."""
    bits = sorted(
        (int(b), n[len("mjSTATE_") :].lower())
        for n, b in mujoco.mjtState.__members__.items()
        if bin(int(b)).count("1") == 1 and int(b) & int(STATE_SPEC)
    )
    out, at = {}, 0
    for b, name in bits:
        n = mujoco.mj_stateSize(m, b)
        out[name] = slice(at, at + n)
        at += n
    assert at == mujoco.mj_stateSize(m, STATE_SPEC), "state layout changed"
    return out


def state_fields(m, state) -> dict:
    return {"init." + k: np.asarray(state[s]) for k, s in state_parts(m).items()}


def digest(fields: dict) -> str:
    h = hashlib.sha256()
    for k in sorted(fields):
        v = np.ascontiguousarray(fields[k])
        h.update(f"{k}|{v.dtype.str}|{v.shape}\n".encode())
        h.update(v.tobytes())
    return h.hexdigest()


# ---- randomization list --------------------------------------------------------------------------------------------
def resolve_allow(allow, m) -> dict:
    """[{field, name|index|joint, col?, min, max}] -> {(field, flat index): (min, max)}.

    field is a model array ('geom_friction', 'body_mass'; row by name or index, plus col) or 'init.qpos' /
    'init.qvel' (joint name or qpos/dof index, plus col).
    Bounds are inclusive. Every listed element may differ from the reference; nothing else may.
    """
    out = {}
    for e in allow:
        field, col = e["field"], int(e.get("col", 0))
        if field in ("init.qpos", "init.qvel"):
            if "joint" in e:
                j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, e["joint"])
                if j < 0:
                    raise ValueError(f"allow: unknown joint {e['joint']!r}")
                adr = m.jnt_qposadr[j] if field == "init.qpos" else m.jnt_dofadr[j]
            else:
                adr = int(e["index"])
            idx = int(adr) + col
            if not 0 <= idx < (m.nq if field == "init.qpos" else m.nv):
                raise ValueError(f"allow: {field} index {idx} out of range")
        else:
            arr = getattr(m, field, None)
            if not isinstance(arr, np.ndarray):
                raise ValueError(f"allow: {field!r} is not a model array")
            if "name" in e:
                kind = next((t for p, t in NAMED.items() if field.startswith(p)), None)
                row = mujoco.mj_name2id(m, kind, e["name"]) if kind is not None else -1
                if row < 0:
                    raise ValueError(f"allow: cannot resolve {e['name']!r} for {field}")
            else:
                row = int(e["index"])
            width = arr.shape[1] if arr.ndim == 2 else 1
            if not 0 <= col < width:
                raise ValueError(f"allow: col {col} outside {field} width {width}")
            idx = row * width + col
        lo, hi = float(e["min"]), float(e["max"])
        if not lo <= hi:
            raise ValueError(f"allow: empty range for {field}")
        out[(field, idx)] = (lo, hi)
    return out


def compare(ref: dict, got: dict, allowed: dict, label: str) -> tuple[list, list]:
    """Exact comparison of two field dicts. Returns (problems, categories hit)."""
    p, cats = [], set()
    for k in sorted(set(ref) | set(got)):
        if k not in ref or k not in got:
            p.append(f"{label}: field {k} present on one side only")
            cats.add(category(k))
            continue
        a, b = np.asarray(ref[k]), np.asarray(got[k])
        if a.shape != b.shape or a.dtype != b.dtype:
            p.append(f"{label}: {k} shape/dtype {b.shape}/{b.dtype} != reference {a.shape}/{a.dtype}")
            cats.add(category(k))
            continue
        fa, fb = a.reshape(-1), b.reshape(-1)
        diff = np.flatnonzero(~((fa == fb) | (np.isnan(fa) & np.isnan(fb))) if fa.dtype.kind == "f" else fa != fb)
        bad = []
        for i in diff.tolist():
            lim = allowed.get((k, i))
            if lim is None or not (lim[0] <= float(fb[i]) <= lim[1]):
                bad.append(i)
        if bad:
            i = bad[0]
            why = "outside its randomization bounds" if (k, i) in allowed else "not on the randomization list"
            p.append(f"{label}: {k}[{i}] = {fb[i]!r}, reference {fa[i]!r} ({len(bad)} element(s); {why})")
            cats.add(category(k))
    return p, sorted(cats)


# ---- reference ----------------------------------------------------------------------------------------------------
class Reference:
    """Trusted model + initial integration state + XML text + belt geom names, built outside the package."""

    def __init__(self, model, state0, xml: str, belts=()):
        self.model, self.state0, self.xml = model, np.asarray(state0, np.float64), xml
        self.belts = [str(x) for x in belts]
        self.belt_ids = np.array([model.geom(x).id for x in self.belts], np.int32)
        self.fields = model_fields(model)
        self.digest = digest(
            {
                **self.fields,
                **state_fields(model, self.state0),
                "xml": np.frombuffer(xml.encode(), np.uint8),
                "belts": np.frombuffer("\n".join(self.belts).encode(), np.uint8),
            }
        )

    @classmethod
    def from_live(cls, m, d, xml: str, belts=()):
        """Clean rebuild, e.g. Sim(parcels) from frozen source, before its first step; belts from Sim.meta()."""
        s = np.empty(mujoco.mj_stateSize(m, STATE_SPEC))
        mujoco.mj_getState(m, d, s, STATE_SPEC)
        return cls(m, s, xml, belts)

    def save(self, out) -> str:
        """Write a pre-registrable reference directory; returns the digest to register out of band."""
        out = pathlib.Path(out)
        out.mkdir(parents=True, exist_ok=False)
        mujoco.mj_saveModel(self.model, str(out / "model.mjb"))
        np.save(out / "state0.npy", self.state0)
        (out / "model.xml").write_bytes(self.xml.encode())
        (out / "belts.json").write_text(json.dumps(self.belts))
        again = Reference.load(out)
        if again.digest != self.digest:
            raise RuntimeError("reference does not survive an MJB round trip")
        return self.digest

    @classmethod
    def load(cls, path, expected_digest=None):
        path = pathlib.Path(path)
        m = mujoco.MjModel.from_binary_path(str(path / "model.mjb"))
        belts = json.loads((path / "belts.json").read_text())
        ref = cls(m, np.load(path / "state0.npy", allow_pickle=False), (path / "model.xml").read_text(), belts)
        if expected_digest is not None and ref.digest != expected_digest:
            raise ValueError(f"reference {path} digest {ref.digest[:12]} != pre-registered {expected_digest[:12]}")
        return ref


def _compile_xml(xml: str, assets: dict):
    return mujoco.MjModel.from_xml_string(xml, assets)


# ---- strict check -------------------------------------------------------------------------------------------------
def strict_verify(package, reference: Reference, allow=(), frozen_commit=None) -> dict:
    """physics_benchmark is pass/fail on physics alone; frozen_certified additionally needs clean git provenance."""
    return strict_verify_stream(package, reference, allow, frozen_commit)


def strict_verify_stream(package, reference: Reference, allow=(), frozen_commit=None, *, on_segment=None) -> dict:
    """Pass each verified segment to a read-only consumer. Discard all reductions unless the final result passes."""
    summary = {}
    try:
        r = _strict(package, reference, allow, on_segment, summary)
    except (OSError, ValueError, KeyError, IndexError, TypeError) as e:
        r = _result([f"package unreadable: {e}"], {"package"}, reference, None, 0)
    r["summary"] = summary
    try:
        git = json.loads((pathlib.Path(package) / "manifest.json").read_text()).get("git") or {}
    except (OSError, ValueError):
        git = {}
    prov = []
    if not re.fullmatch(r"[0-9a-f]{40}", str(git.get("commit"))):
        prov.append("no git commit recorded")
    if git.get("dirty") is not False:
        prov.append(f"work tree dirty when recorded: {(git.get('dirty_paths') or ['unknown'])[:5]}")
    if frozen_commit is None:
        prov.append("no expected frozen commit given by the grader")
    elif git.get("commit") != frozen_commit:
        prov.append(f"recorded commit {git.get('commit')} != frozen commit {frozen_commit}")
    r["provenance_problems"] = prov
    r["frozen_certified"] = r["ok"] and not prov
    return r


def _strict(package, reference: Reference, allow, on_segment, summary) -> dict:
    path = pathlib.Path(package)
    p, cats = [], set()

    def add(probs, c):
        p.extend(probs)
        cats.update(c)

    man = json.loads((path / "manifest.json").read_text())
    static = reader.load_npz(path / "static.npz")
    here, rec = runtime_platform(), man.get("platform") or _legacy_platform(man)
    if rec != here:
        add([f"recorded on {rec}, verifying on {here}: bitwise replay is only claimed on the same MuJoCo build, OS and "
             "CPU; re-record natively on the target machine"], ["platform"])  # fmt: skip
    # the package model is loaded and hashed here; manifest hashes are not consulted
    pm = mujoco.MjModel.from_binary_path(str(path / "model.mjb"))
    rm = reference.model
    try:
        allowed = resolve_allow(allow, rm)
    except ValueError as e:
        return _result(p + [str(e)], cats | {"allow_list"}, reference, None, 0)
    pf = model_fields(pm)
    add(*compare(reference.fields, pf, allowed, "model.mjb vs reference"))

    # MJB vs XML: both sides compiled from XML with the package's own asset bytes
    assets = {a.name: a.read_bytes() for a in (path / "assets").glob("*")} if (path / "assets").exists() else {}
    try:
        xml_pkg = model_fields(_compile_xml((path / "model.xml").read_text(), assets))
        xml_ref = model_fields(_compile_xml(reference.xml, assets))
        xp, xc = compare(xml_ref, xml_pkg, allowed, "model.xml vs reference XML")
        add(xp, ["mjb_vs_xml"] if xp else [])
        cats.update(xc)
    except (OSError, ValueError) as e:
        add([f"model.xml does not compile from package assets: {e}"], ["mjb_vs_xml"])

    if man["belts"] != reference.belts or not np.array_equal(static["belt_geom"], reference.belt_ids):
        add([f"package belts {man['belts']} != reference belts {reference.belts}"], ["belts"])
    if man["dt"] != rm.opt.timestep or man["checkpoint_every"] <= 0:
        add(["invalid timestep or checkpoint period"], ["timing"])
    for key in ("nu", "nbody", "ncam", "nsensordata", "nq"):
        if man["model"][key] != getattr(rm, key):
            add([f"manifest {key} differs from reference"], ["package"])
    for key in ("sensor_adr", "sensor_dim", "geom_bodyid"):
        if not np.array_equal(static[key], getattr(rm, key)):
            add([f"static {key} differs from reference"], ["package"])
    for kind in ("sensor", "geom", "body"):
        names = [getattr(rm, kind)(i).name for i in range(getattr(rm, "n" + kind))]
        if static[kind + "_name"].tolist() != names:
            add([f"static {kind} names differ from reference"], ["package"])

    m = copy.deepcopy(rm)
    for (field, idx), _ in allowed.items():
        if not field.startswith("init."):
            getattr(m, field).reshape(-1)[idx] = getattr(pm, field).reshape(-1)[idx]
    d = mujoco.MjData(m)
    m.flg_surfacevel = 1
    steps = 0
    state = np.empty_like(reference.state0)

    initialized = False

    def consume(seg):
        nonlocal steps, initialized
        if p:
            return
        start = 0
        if not initialized and int(seg["step"][0]) == 0:
            if np.any(seg["belt_travel"][0] != 0):
                add(["nonzero initial belt travel"], ["belts"])
                return
            if seg["t_sim"][0] != 0:
                add(["recording must start at t=0"], ["timing"])
                return
            initial = seg["ckpt_state"][0]
            if initial.shape != state.shape:
                add(["checkpoint size differs from reference"], ["initial_state"])
                return
            add(*compare(state_fields(rm, reference.state0), state_fields(rm, initial), allowed, "initial state"))
            if p:
                return
            mujoco.mj_setState(m, d, initial, STATE_SPEC)  # policy: allow B2 audit -- offline replay copy
            start = 1
        elif seg["step"][0] != steps + 1 or not initialized:
            add(["recording must start at step 0 and remain contiguous"], ["timing"])
            return
        initialized = True
        if np.any(seg["surfacevel_pre"][start:, :, 1:] != 0):
            add(["belt surfacevel has components other than the along-belt speed"], ["belts"])
            return
        err, steps = _check_segment(m, d, reference.belt_ids, seg, state, steps)
        if err:
            add([err], ["replay"])
        elif on_segment is not None:
            on_segment(seg)

    v = reader.verify(path, on_segment=consume)
    summary.update(v.get("summary", {}))
    if not v["ok"]:
        add([f"package: {x}" for x in v["problems"]], ["package"])
    if not p and (not initialized or steps != summary["steps"] - 1):
        add(["incomplete continuous replay"], ["replay"])
    return _result(p, cats, reference, digest(pf), steps)


def _contact_mismatch(segment, offset, count, values):
    for name, value in zip(reader.CONTACT_KEYS, values, strict=True):
        actual = segment[name][offset : offset + count]
        if not np.array_equal(value.astype(actual.dtype, copy=False), actual):
            return name
    return None


def _check_segment(m, d, belts, r, state, steps):
    """Advance the same integration state across every boundary. Checkpoints are comparison targets only."""
    ck = dict(zip(r["ckpt_step"], r["ckpt_state"], strict=True))
    offset = 0
    for i, step in enumerate(r["step"]):
        k = int(step)
        if k:
            if k != steps + 1:
                return f"step gap at {k}", steps
            d.ctrl[:] = r["ctrl_pre"][i]
            m.geom_surfacevel[belts] = r["surfacevel_pre"][i]
            mujoco.mj_step(m, d)
            steps = k
            if not np.array_equal(d.sensordata.astype(np.float32), r["sensor_pre"][i]):
                return f"sensor differs at step {k}", steps
            n = d.ncon
            if n != r["contact_n_pre"][i]:
                return f"contact count differs at step {k}", steps
            if n:
                c = d.contact
                values = (c.geom, c.pos, c.frame[:, :3], c.dist, c.friction, contact_forces(m, d, c))
                mismatch = _contact_mismatch(r, offset, n, values)
                if mismatch:
                    return f"{mismatch} differs at step {k}", steps
                offset += n
        mujoco.mj_kinematics(m, d)
        if not np.array_equal(d.xpos.astype(np.float32), r["body_pos"][i]) or not np.array_equal(
            d.xquat.astype(np.float32), r["body_quat"][i]
        ):
            return f"replay with the reference model diverges at step {k}", steps
        if k in ck:
            mujoco.mj_getState(m, d, state, STATE_SPEC)
            if not np.array_equal(state, ck[k]):
                return f"checkpoint state at step {k} not reproduced by the reference model", steps
    return None, steps


def _legacy_platform(man) -> dict:
    """Packages from before the 'platform' manifest key: 'Darwin 25.0 arm64' style string."""
    parts = man.get("machine", {}).get("platform", "").split()
    return {
        "mujoco": man.get("packages", {}).get("mujoco"),
        "system": parts[0] if parts else None,
        "machine": parts[-1].lower() if parts else None,
    }


def _result(p, cats, reference, pkg_digest, steps) -> dict:
    return {
        "format": FORMAT,
        "version": VERSION,
        "physics_benchmark": "pass" if not p else "fail",
        "ok": not p,
        "categories_failed": sorted(cats),
        "problems": p,
        "reference_digest": reference.digest,
        "package_model_digest": pkg_digest,
        "steps_replayed": steps,
        "verifier_platform": runtime_platform(),
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("package", help="package dir, or 'digest' followed by a reference dir")
    ap.add_argument("refdir", nargs="?")
    ap.add_argument("--reference")
    ap.add_argument("--reference-digest")
    ap.add_argument("--allow", help="JSON file with the randomization list")
    ap.add_argument("--frozen-commit", help="commit the frozen run must come from; needed for frozen_certified")
    a = ap.parse_args(argv)
    if a.package == "digest":
        print(Reference.load(a.refdir).digest)
        return 0
    if not (a.reference and a.reference_digest):
        ap.error("--reference and --reference-digest are required: the trusted model never comes from the package")
    ref = Reference.load(a.reference, a.reference_digest)
    allow = json.loads(pathlib.Path(a.allow).read_text()) if a.allow else []
    r = strict_verify(a.package, ref, allow, a.frozen_commit)
    print(json.dumps(r, indent=1, ensure_ascii=False))
    return 0 if r["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
