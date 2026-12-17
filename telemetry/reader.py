"""Offline reader and consistency validator for telemetry packages. Needs numpy only: no MuJoCo, no live sim, no pickle.

Usage: python reader.py PACKAGE_DIR [--model-sha SHA256] [--allow-incomplete]
Prints a JSON report; exit status 1 when any problem is found.
"""

import argparse
import hashlib
import io
import json
import pathlib
import sys
import zipfile

import numpy as np

FORMAT = "skyarm-telemetry"
ZERO_HASH = "0" * 64
EVENT_KINDS = {
    "command",
    "receipt",
    "decode",
    "belt",
    "grip",
    "vacuum",
    "drop",
    "safe_stop",
    "recheck",
    "item_done",
    "timeout",
    "mode",
}
ROW_KEYS = {
    "step": np.int64,
    "t_sim": np.float64,
    "t_wall_ns": np.int64,
    "body_pos": np.float32,
    "body_quat": np.float32,
    "cam_pos": np.float32,
    "cam_quat": np.float32,
    "belt_travel": np.float64,
    "surfacevel_pre": np.float64,
    "ctrl_pre": np.float64,
    "sensor_pre": np.float32,
    "contact_n_pre": np.int32,
}
CONTACT_KEYS = ("contact_geom", "contact_pos", "contact_normal", "contact_dist", "contact_friction", "contact_force")
FREE, CAM_FIXED = 0, 0  # mjJNT_FREE, mjCAMLIGHT_FIXED


def sha256_file(p) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_npz(p) -> dict:
    with np.load(p, allow_pickle=False) as z:  # object arrays raise here
        return {k: z[k] for k in z.files}


# ---- quaternion helpers (w, x, y, z) ------------------------------------------------------------------------------
def quat_mul(a, b):
    aw, ax, ay, az = np.moveaxis(a, -1, 0)
    bw, bx, by, bz = np.moveaxis(b, -1, 0)
    return np.stack(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ],
        -1,
    )


def quat_rot(q, v):
    """Rotate vectors v by unit quaternions q."""
    w, u = q[..., :1], q[..., 1:]
    t = 2 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def slerp(q0, q1, a):
    dot = np.sum(q0 * q1, -1, keepdims=True)
    q1 = np.where(dot < 0, -q1, q1)
    dot = np.abs(dot)
    th = np.arccos(np.clip(dot, -1, 1))
    s = np.sin(th)
    lin = s < 1e-8
    w0 = np.where(lin, 1 - a, np.sin((1 - a) * th) / np.where(lin, 1, s))
    w1 = np.where(lin, a, np.sin(a * th) / np.where(lin, 1, s))
    q = w0 * q0 + w1 * q1
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


# ---- package -------------------------------------------------------------------------------------------------------
class Package:
    """Read-only view of one batch directory. Rows from all indexed segments are concatenated in step order."""

    def __init__(self, path, allow_incomplete=False):
        self.path = pathlib.Path(path)
        self.manifest = json.loads((self.path / "manifest.json").read_text())
        if self.manifest.get("format") != FORMAT:
            raise ValueError(f"not a {FORMAT} package")
        if not self.manifest.get("complete") and not allow_incomplete:
            raise ValueError("package not closed (truncated or still recording); pass allow_incomplete=True")
        self.static = load_npz(self.path / "static.npz")
        self.dt = float(self.manifest["dt"])
        idx = self.path / "index.jsonl"
        self.index = [json.loads(x) for x in idx.read_bytes().splitlines()] if idx.exists() else []
        self.segments = [load_npz(self.path / r["file"]) for r in self.index]
        self.rows = (
            {k: np.concatenate([s[k] for s in self.segments]) for k in ROW_KEYS}
            if self.segments
            else {k: np.empty(0) for k in ROW_KEYS}
        )
        ev = self.path / "events.jsonl"
        self.events = [json.loads(x) for x in ev.read_bytes().splitlines()] if ev.exists() else []

    def contacts(self, step: int) -> dict:
        """Contacts evaluated at t=(step-1)*dt that drove the step into `step` (see README, _pre fields)."""
        for s in self.segments:
            if s["step"][0] <= step <= s["step"][-1]:
                i = int(step - s["step"][0])
                off = np.concatenate([[0], np.cumsum(s["contact_n_pre"])])
                return {k: s[k][off[i] : off[i + 1]] for k in CONTACT_KEYS}
        raise KeyError(step)

    def geom_world(self, rows=slice(None)):
        """World geom poses derived from body poses and the static local geom frames."""
        st = self.static
        bp, bq = self.rows["body_pos"][rows], self.rows["body_quat"][rows]
        gb = st["geom_bodyid"]
        q = quat_mul(bq[..., gb, :], st["geom_quat"].astype(np.float32))
        return bp[..., gb, :] + quat_rot(bq[..., gb, :], st["geom_pos"].astype(np.float32)), q

    def sample(self, t: float) -> dict:
        """Pose at time t for offline rendering: lerp positions, slerp quaternions between the two adjacent steps."""
        steps = self.rows["step"]
        x = t / self.dt
        k0 = int(np.floor(x))
        i = int(np.searchsorted(steps, k0))
        if i >= len(steps) or steps[i] != k0:
            raise KeyError(f"t={t} outside recorded steps")
        if x == k0:
            j, a = i, 0.0
        else:
            j, a = i + 1, x - k0
            if j >= len(steps) or steps[j] != k0 + 1:
                raise KeyError(f"t={t} outside recorded steps")
        r = self.rows
        lerp = lambda key: (1 - a) * r[key][i].astype(np.float64) + a * r[key][j]  # noqa: E731
        return {
            "t": t,
            "body_pos": lerp("body_pos"),
            "body_quat": slerp(r["body_quat"][i].astype(np.float64), r["body_quat"][j].astype(np.float64), a),
            "cam_pos": lerp("cam_pos"),
            "cam_quat": slerp(r["cam_quat"][i].astype(np.float64), r["cam_quat"][j].astype(np.float64), a),
            "belt_travel": lerp("belt_travel"),
        }


# ---- checks -------------------------------------------------------------------------------------------------------
def realtime_guard(rows, sustained=0.25, instant=0.5):
    """0001 section 8: invalid if the sim lags the wall clock > 0.25 s for 0.25 s, or > 0.5 s at any instant."""
    lag = (rows["t_wall_ns"] - rows["t_wall_ns"][0]) / 1e9 - (rows["t_sim"] - rows["t_sim"][0])
    over = lag > sustained
    edges = np.flatnonzero(np.diff(np.concatenate([[0], over.astype(np.int8), [0]])))
    long_run = any(
        rows["t_sim"][b - 1] - rows["t_sim"][a] >= sustained for a, b in zip(edges[::2], edges[1::2], strict=True)
    )
    return float(lag.max()), bool(lag.max() > instant or long_run)


def check_all(static, manifest, rows, ck_step, ck_state) -> list:
    """Semantic checks that hold no matter who rewrote the hashes (B6, A6 and the no-lag rule)."""
    p = check_rows(static, manifest, rows)
    return p + check_checkpoints(static, manifest, rows, ck_step, ck_state) if not p else p


def check_rows(static, manifest, rows, *, carry=None) -> list:
    p = []
    dt = float(manifest["dt"])
    model = manifest["model"]
    n = len(rows["step"])
    if n == 0:
        return ["no step rows"]
    for k, dtype in ROW_KEYS.items():
        if rows[k].dtype != dtype:
            p.append(f"{k}: dtype {rows[k].dtype} != {np.dtype(dtype)}")
    shapes = {
        "body_pos": (model["nbody"], 3),
        "body_quat": (model["nbody"], 4),
        "cam_pos": (model["ncam"], 3),
        "cam_quat": (model["ncam"], 4),
        "belt_travel": (len(manifest["belts"]),),
        "surfacevel_pre": (len(manifest["belts"]), 6),
        "ctrl_pre": (model["nu"],),
        "sensor_pre": (model["nsensordata"],),
    }
    for k, sh in shapes.items():
        if rows[k].shape[1:] != sh:
            p.append(f"{k}: shape {rows[k].shape[1:]} != {sh}")
    if p:
        return p
    step = rows["step"]
    gaps = np.flatnonzero(np.diff(step) != 1)
    if gaps.size:
        p.append(f"step gap or repeat after step {step[gaps[0]]} ({gaps.size} places)")
    err = np.abs(rows["t_sim"] - step * dt)
    if err.max() > 1e-6:
        p.append(f"t_sim != step*dt, worst {err.max():.3g} s at step {step[err.argmax()]}")
    if np.any(np.diff(rows["t_wall_ns"]) < 0):
        p.append("t_wall_ns not monotonic")
    if carry is None:
        p += _clock_problems(rows, manifest)
        carry = {}
    # Carry the unrounded accumulator, never restart from a potentially forged segment boundary.
    start = 0 if carry else 1
    for key in ("ctrl_pre", "surfacevel_pre", "sensor_pre"):
        if not np.isfinite(rows[key][start:]).all():
            p.append(f"{key} non-finite after the first row")
    if not carry:
        if any(not np.isnan(rows[key][0]).all() for key in ("ctrl_pre", "sensor_pre", "surfacevel_pre")):
            p.append("initial pre-step fields must be NaN")
        carry.update(origin=rows["belt_travel"][0].copy(), total=np.zeros(len(manifest["belts"])))
    increments = rows["surfacevel_pre"][start:, :, 0] * dt
    total = np.cumsum(np.vstack((carry["total"], increments)), axis=0)
    carry["total"] = total[-1].copy()
    e = np.abs(carry["origin"] + total[1:] - rows["belt_travel"][start:])
    if e.size and e.max() > 1e-9:
        p.append(f"belt_travel != cumulative surfacevel*dt, worst {e.max():.3g} m")
    for key in ("body_pos", "body_quat", "cam_pos", "cam_quat", "belt_travel", "t_sim"):
        if not np.isfinite(rows[key]).all():
            p.append(f"{key} non-finite")
    for k in ("body_quat", "cam_quat"):
        e = np.abs(np.linalg.norm(rows[k], axis=-1) - 1)
        if e.size and e.max() > 1e-5:
            p.append(f"{k} not unit, worst |q|-1 = {e.max():.3g}")
    # cameras on a body must sit at body pose * local camera frame of the same row
    bid = static["cam_bodyid"]
    for c in np.flatnonzero(static["cam_mode"] == CAM_FIXED):
        b = bid[c]
        bp, bq = rows["body_pos"][:, b].astype(np.float64), rows["body_quat"][:, b].astype(np.float64)
        pos = bp + quat_rot(bq, static["cam_pos"][c])
        e = np.abs(pos - rows["cam_pos"][:, c]).max()
        if e > 1e-5:
            p.append(f"camera {static['cam_name'][c]} pose differs from its body's same-row pose by {e:.3g} m: lag")
    return p


def check_events(events, manifest, last_step) -> list:
    p = []
    dt = float(manifest["dt"])
    prev = ZERO_HASH
    for i, (raw, ev) in enumerate(events):
        if ev.get("prev") != prev:
            p.append(f"event seq {i}: hash chain broken")
            break
        prev = hashlib.sha256(raw).hexdigest()
        if ev.get("seq") != i:
            p.append(f"event line {i}: seq {ev.get('seq')}")
        if ev.get("kind") not in EVENT_KINDS:
            p.append(f"event {i}: unknown kind {ev.get('kind')!r}")
        if ev.get("belt") not in ("run", "stopping", "stopped"):
            p.append(f"event {i}: bad belt {ev.get('belt')!r}")
        if abs(ev["t_sim"] - ev["step"] * dt) > 1e-9:
            p.append(f"event {i}: t_sim != step*dt")
        if last_step is not None and ev["step"] > last_step:
            p.append(f"event {i}: step {ev['step']} after last recorded step {last_step}")
        if manifest["clock"] == "continuous" and ev.get("paused"):
            p.append(f"event {i}: paused in a continuous batch")
    if manifest.get("complete"):
        ex = manifest["events"]
        if len(events) != ex["count"] or prev != ex["head"]:
            p.append(f"events: {len(events)} lines / head {prev[:12]} != manifest {ex['count']} / {ex['head'][:12]}")
    return p


def _clock_problems(rows, manifest):
    lag_max, tripped = realtime_guard(rows)
    if manifest["clock"] == "continuous" and tripped:
        return [f"wall-clock guard tripped (sim behind wall by up to {lag_max:.3f} s) in a continuous batch"]
    return []


def segment_problems(s, r, st, man, carry):
    n = len(s["step"])
    if not n or n != r["rows"] or s["step"][0] != r["first"] or s["step"][-1] != r["last"]:
        return ["rows disagree with index"]
    if any(len(s[k]) != n for k in ROW_KEYS) or any(
        s[k].ndim != 1 for k in ("step", "t_sim", "t_wall_ns", "contact_n_pre")
    ):
        return ["row lengths or scalar shapes disagree"]
    problems = check_rows(st, man, s, carry=carry)
    counts = s["contact_n_pre"]
    if np.any(counts < 0) or (r["seg"] == 0 and counts[0]):
        problems.append("invalid contact counts")
    count = int(counts.sum())
    for key, tail in zip(CONTACT_KEYS, ((2,), (3,), (3,), (), (5,), (6,)), strict=True):
        data = s[key]
        if data.shape != (count, *tail) or data.dtype != (np.int32 if key == "contact_geom" else np.float32):
            problems.append(f"invalid contact array {key} for sum(contact_n_pre)={count}")
        elif not np.isfinite(data).all():
            problems.append(f"non-finite {key}")
    ck = s["ckpt_step"]
    if ck.dtype != np.int64 or s["ckpt_state"].dtype != np.float64 or len(ck) != len(s["ckpt_state"]):
        return problems + ["invalid checkpoint layout"]
    expected = s["step"][s["step"] % man["checkpoint_every"] == 0]
    if not r["seg"] and (not len(expected) or expected[0] != r["first"]):
        expected = np.r_[s["step"][:1], expected]
    # Old writers could flush the final full segment before close added its optional tail checkpoint.
    if man.get("complete") and r["last"] == man["steps"]["last"] and len(ck) and ck[-1] == r["last"]:
        if not len(expected) or expected[-1] != r["last"]:
            expected = np.r_[expected, s["step"][-1:]]
    if not np.array_equal(ck, expected):
        problems.append("missing or displaced checkpoint")
    if count and (s["contact_geom"].min() < 0 or s["contact_geom"].max() >= len(st["geom_bodyid"])):
        problems.append("contact geom out of range")
    if len(ck):
        problems += check_checkpoints(st, man, s, ck, s["ckpt_state"], first=not r["seg"])
    return problems


def verify(path, model_sha=None, allow_incomplete=False, *, on_segment=None) -> dict:
    """Validate indexed bytes one segment at a time. Callback reductions are provisional until ok."""
    try:
        return _verify(path, model_sha, allow_incomplete, on_segment)
    except (OSError, ValueError, KeyError, IndexError, TypeError, zipfile.BadZipFile, EOFError) as e:
        return {"ok": False, "problems": [f"unreadable package: {e!r}"]}


def _verify(path, model_sha, allow_incomplete, on_segment):
    path = pathlib.Path(path)
    p = []
    try:
        man = json.loads((path / "manifest.json").read_text())
    except (OSError, ValueError) as e:
        return {"ok": False, "problems": [f"manifest unreadable: {e}"]}
    if man.get("format") != FORMAT:
        return {"ok": False, "problems": ["not a telemetry package"]}
    if (
        man.get("clock") not in ("continuous", "paused")
        or not np.isfinite(man["dt"])
        or man["dt"] <= 0
        or man["checkpoint_every"] <= 0
    ):
        p.append("invalid clock or checkpoint period")
    if not man.get("complete") and not allow_incomplete:
        p.append("package not closed: truncated or still recording")
    if (
        man.get("complete")
        and not {"state.npz", "index.jsonl", "events.jsonl", "static.npz", "model.mjb"} <= man["files"].keys()
    ):
        p.append("incomplete batch hash inventory")
    if man.get("complete") and any(path.glob("*.tmp")):
        p.append("uncommitted temporary files in package")
    if model_sha and man["model"]["mjb_sha256"] != model_sha:
        p.append("model hash differs from the expected model")
    for f, key in (("model.mjb", "mjb_sha256"), ("static.npz", "static_sha256")):
        if not (path / f).exists() or sha256_file(path / f) != man["model"][key]:
            p.append(f"{f}: missing or sha256 mismatch")
    if man["model"].get("xml_sha256") and (
        not (path / "model.xml").exists() or sha256_file(path / "model.xml") != man["model"]["xml_sha256"]
    ):
        p.append("model.xml: sha256 mismatch")
    listed = {a["name"]: a["sha256"] for a in man["model"].get("assets", [])}
    for name, h in listed.items():
        f = path / "assets" / name
        if not f.exists():
            p.append(f"assets/{name}: missing")
        elif sha256_file(f) != h:
            p.append(f"assets/{name}: sha256 mismatch")
    extra = (
        sorted(x.name for x in (path / "assets").glob("*") if x.name not in listed)
        if (path / "assets").exists()
        else []
    )
    if extra:
        p.append(f"unlisted files in assets/: {extra[:3]}")
    for f, h in man.get("files", {}).items():
        if not (path / f).exists() or sha256_file(path / f) != h:
            p.append(f"{f}: missing or sha256 mismatch")

    # segment index: hash chain, file hashes, contiguous steps, nothing unindexed
    idx_raw = (path / "index.jsonl").read_bytes().splitlines() if (path / "index.jsonl").exists() else []
    prev, last, segs = ZERO_HASH, None, []
    for raw in idx_raw:
        r = json.loads(raw)
        if r["prev"] != prev:
            p.append(f"index: chain broken at segment {r['seg']}")
            break
        prev = hashlib.sha256(raw + b"\n").hexdigest()
        if r["file"] != f"steps/{len(segs):05d}.npz":
            p.append("index: unexpected segment filename")
            break
        if r["seg"] != len(segs):
            p.append(f"index: segment {r['seg']} out of order")
        f = path / r["file"]
        if not f.exists():
            p.append(f"{r['file']}: missing")
            break
        if last is not None and r["first"] != last + 1:
            p.append(f"{r['file']}: starts at step {r['first']}, expected {last + 1}")
        last = r["last"]
        segs.append(r)
    if man.get("complete"):
        if prev != man.get("index_head") or len(segs) != man["steps"]["segments"]:
            p.append(f"index: {len(segs)} segments / head {prev[:12]} != manifest (truncated or rewritten)")
        if segs and segs[0]["first"] != man["steps"]["first"]:
            p.append("first step differs from manifest")
        if last != man["steps"]["last"]:
            p.append(f"last step {last} != manifest {man['steps']['last']}")
    listed = {r["file"] for r in segs}
    extra = sorted(
        x.relative_to(path).as_posix()
        for x in (path / "steps").glob("*")
        if x.relative_to(path).as_posix() not in listed
    )
    if extra:
        p.append(f"unindexed files in steps/: {extra[:3]}")

    rows = {}
    try:
        st = load_npz(path / "static.npz")
        sn = load_npz(path / "state.npz") if (path / "state.npz").exists() else None
        carry, offset = {}, 0
        clocks = {k: [] for k in ("step", "t_sim", "t_wall_ns")}
        for r in segs:
            raw = (path / r["file"]).read_bytes()
            if hashlib.sha256(raw).hexdigest() != r["sha256"]:
                p.append(f"{r['file']}: sha256 mismatch (tampered or corrupt)")
                break
            s = load_npz(io.BytesIO(raw))
            del raw
            errors = segment_problems(s, r, st, man, carry)
            p.extend(f"{r['file']}: {err}" for err in errors)
            if errors:
                break
            for key in clocks:
                clocks[key].append(s[key])
            end = offset + len(s["ckpt_step"])
            if sn is not None and any(not np.array_equal(sn[k][offset:end], s["ckpt_" + k]) for k in ("state", "step")):
                p.append("state.npz checkpoints differ from segment checkpoints")
            if not p and on_segment is not None:
                on_segment(s)
            offset = end
            del s
        if man.get("complete") and (sn is None or len(sn["step"]) != offset or len(sn["state"]) != offset):
            p.append("state.npz checkpoint count mismatch")
        if clocks["step"]:
            rows = {k: np.concatenate(v) for k, v in clocks.items()}
            clocks.clear()
            if np.any(np.diff(rows["t_wall_ns"]) < 0):
                p.append("t_wall_ns not monotonic across segments")
            p += _clock_problems(rows, man)
        elif not segs:
            p.append("no step rows")
    except (OSError, ValueError, KeyError, IndexError, TypeError) as e:
        p.append(f"unreadable data: {e!r}")
    ev_path = path / "events.jsonl"
    raws = ev_path.read_bytes().splitlines() if ev_path.exists() else []
    try:
        events = [(r + b"\n", json.loads(r)) for r in raws]
        p += check_events(events, man, int(rows["step"][-1]) if rows and man.get("complete") else None)
    except ValueError as e:
        p.append(f"events.jsonl unreadable: {e}")
    if rows:
        lag_max, tripped = realtime_guard(rows)
    summary = {
        "realtime_lag_max_s": round(lag_max, 4) if rows else None,
        "realtime_guard_tripped": tripped if rows else None,
        "steps": int(len(rows["step"])) if rows else 0,
        "first_step": int(rows["step"][0]) if rows else None,
        "last_step": int(rows["step"][-1]) if rows else None,
        "segments": len(segs),
        "events": len(raws),
        "seconds": round(int(rows["step"][-1] - rows["step"][0]) * man["dt"], 6) if rows else 0,
    }
    return {"ok": not p, "problems": p, "summary": summary}


def check_checkpoints(static, man, rows, ck_step, ck_state, *, first=True) -> list:
    """Checkpoint state layout starts with time then qpos (mjSTATE_INTEGRATION); both must match the same row."""
    p = []
    if ck_state.shape[1:] != (man["state_size"],):
        return [f"checkpoint size {ck_state.shape[1:]} != {man['state_size']}"]
    if len(ck_step) == 0 or (first and ck_step[0] != rows["step"][0]):
        p.append("no checkpoint at the first recorded step")
    every = man["checkpoint_every"]
    if np.any(ck_step[1:-1] % every):  # first and last rows are always checkpointed
        p.append("checkpoint off its period")
    i = np.searchsorted(rows["step"], ck_step)
    ok = (i < len(rows["step"])) & (rows["step"][np.minimum(i, len(rows["step"]) - 1)] == ck_step)
    if not ok.all():
        return p + ["checkpoint for a step without a row"]
    if not np.array_equal(ck_state[:, 0], rows["t_sim"][i]):
        p.append("checkpoint time differs from the same row")
    qpos = ck_state[:, 1 : 1 + man["model"]["nq"]]
    rows = {k: rows[k][i] for k in ("body_pos", "body_quat")}
    # no one-frame lag: a free body's recorded pose must be the qpos of the same row
    free = [
        (int(b), int(a))
        for b, a, t in zip(static["jnt_bodyid"], static["jnt_qposadr"], static["jnt_type"], strict=True)
        if t == FREE
    ]
    free = [(b, a) for b, a in free if static["body_parentid"][b] == 0]
    for b, a in free:
        e = np.abs(rows["body_pos"][:, b] - qpos[:, a : a + 3]).max()
        q = qpos[:, a + 3 : a + 7]
        q = q / np.linalg.norm(q, axis=-1, keepdims=True)
        eq = np.minimum(np.abs(rows["body_quat"][:, b] - q), np.abs(rows["body_quat"][:, b] + q)).max()
        if e > 1e-5 or eq > 1e-5:
            p.append(
                f"body {static['body_name'][b]} pose != same-step checkpoint qpos (pos {e:.3g}, quat {eq:.3g}): lag"
            )
            break
    return p


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("package")
    ap.add_argument("--model-sha")
    ap.add_argument("--allow-incomplete", action="store_true")
    a = ap.parse_args()
    r = verify(a.package, a.model_sha, a.allow_incomplete)
    print(json.dumps(r, indent=1, ensure_ascii=False))
    return 0 if r["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
