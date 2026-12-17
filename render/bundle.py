"""Verify a telemetry package and turn it into a self-contained render bundle; pose sampling and projection.

Runs on any Python with numpy, including the one bundled with Blender (no MuJoCo, no access to sim/):
  BLENDER -b --factory-startup -noaudio --python-exit-code 1 --python render/bundle.py -- build PKG OUT
  BLENDER ... --python render/bundle.py -- check OUT

Conventions (telemetry/README.md): metres, Z up, quaternions w,x,y,z, cameras look along their own -z with +y up.
Row k of the package holds poses after integrating step k, so a render frame at time t interpolates steps
floor(t/dt) and floor(t/dt)+1: positions lerp, quaternions slerp, belt travel lerp.
"""

import argparse
import hashlib
import json
import shutil
import sys
from pathlib import Path

import numpy as np

FORMAT = "skyarm-telemetry"
BUNDLE = "skyarm-render-bundle"
ZERO = "0" * 64
POSE_KEYS = ("step", "body_pos", "body_quat", "cam_pos", "cam_quat", "belt_travel")
DEEP = 0.002  # m; contacts deeper than this are listed in the audit, never hidden or corrected


def sha256(path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_npz(path) -> dict:
    with np.load(path, allow_pickle=False) as z:
        return {k: z[k] for k in z.files}


# ---- quaternions (w, x, y, z) ---------------------------------------------------------------------------------------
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
    w, u = q[..., :1], q[..., 1:]
    t = 2 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def slerp(q0, q1, a):
    dot = np.sum(q0 * q1, -1, keepdims=True)
    q1 = np.where(dot < 0, -q1, q1)
    th = np.arccos(np.clip(np.abs(dot), -1, 1))
    s = np.sin(th)
    small = s < 1e-8
    w0 = np.where(small, 1 - a, np.sin((1 - a) * th) / np.where(small, 1, s))
    w1 = np.where(small, a, np.sin(a * th) / np.where(small, 1, s))
    q = w0 * q0 + w1 * q1
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


# ---- source package verification -------------------------------------------------------------------------------------
def verify(pkg) -> tuple[list, dict]:
    """Integrity and semantic checks on a closed telemetry package. Returns (problems, rows)."""
    pkg = Path(pkg)
    p = []
    man = json.loads((pkg / "manifest.json").read_bytes())
    if man.get("format") != FORMAT or not man.get("complete"):
        return ["not a closed telemetry package"], {}
    for name, h in {**man["files"], "model.mjb": man["model"]["mjb_sha256"]}.items():
        if not (pkg / name).is_file() or sha256(pkg / name) != h:
            p.append(f"{name}: missing or sha256 mismatch")
    listed = {a["name"]: a["sha256"] for a in man["model"]["assets"]}
    for name, h in listed.items():
        if not (pkg / "assets" / name).is_file() or sha256(pkg / "assets" / name) != h:
            p.append(f"assets/{name}: missing or sha256 mismatch")
    extra = sorted({x.name for x in (pkg / "assets").iterdir()} - set(listed))
    if extra:
        p.append(f"unlisted assets: {extra[:3]}")
    prev, segs = ZERO, []
    for raw in (pkg / "index.jsonl").read_bytes().splitlines():
        r = json.loads(raw)
        if r["prev"] != prev or sha256(pkg / r["file"]) != r["sha256"]:
            p.append(f"index: chain or hash broken at {r['file']}")
            break
        prev = hashlib.sha256(raw + b"\n").hexdigest()
        segs.append(r)
    if prev != man["index_head"] or len(segs) != man["steps"]["segments"]:
        p.append("index: head or segment count differs from manifest")
    if sorted(str(x.relative_to(pkg)) for x in (pkg / "steps").iterdir()) != sorted(r["file"] for r in segs):
        p.append("steps/: files differ from index")
    prev, n = ZERO, 0
    for raw in (pkg / "events.jsonl").read_bytes().splitlines():
        if json.loads(raw)["prev"] != prev:
            p.append(f"events: chain broken at line {n}")
            break
        prev, n = hashlib.sha256(raw + b"\n").hexdigest(), n + 1
    if prev != man["events"]["head"] or n != man["events"]["count"]:
        p.append("events: head or count differs from manifest")
    keys = (*POSE_KEYS, "t_sim", "surfacevel_pre", "contact_n_pre", "contact_geom", "contact_dist")
    data = [load_npz(pkg / r["file"]) for r in segs]
    rows = {k: np.concatenate([d[k] for d in data]) for k in keys} if data else {}
    if rows:
        p += check_rows(rows, float(man["dt"]), man["steps"])
    return p, rows


def check_rows(rows, dt, steps) -> list:
    p = []
    for k in (*POSE_KEYS, "t_sim", "contact_dist"):
        if not np.isfinite(rows[k]).all():
            p.append(f"{k}: non-finite")
    if not np.isfinite(rows["surfacevel_pre"][1:]).all():
        p.append("invalid surface velocity")
    s = rows["step"]
    if s[0] != steps["first"] or s[-1] != steps["last"] or np.any(np.diff(s) != 1):
        p.append("steps: gap, repeat or range differs from manifest")
    if np.abs(rows["t_sim"] - s * dt).max() > 1e-6:
        p.append("t_sim != step*dt")
    travel = rows["belt_travel"][0] + np.cumsum(rows["surfacevel_pre"][1:, :, 0] * dt, axis=0)
    if np.abs(travel - rows["belt_travel"][1:]).max() > 1e-9:
        p.append("belt_travel != cumulative surfacevel*dt")
    for k in ("body_quat", "cam_quat"):
        if np.abs(np.linalg.norm(rows[k], axis=-1) - 1).max() > 1e-5:
            p.append(f"{k} not unit")
    return p


def contact_audit(rows, geom_name, body_name, geom_body) -> tuple[np.ndarray, list]:
    """Per-step deepest contact distance and every geom pair that ever penetrated deeper than DEEP."""
    n = rows["contact_n_pre"]
    off = np.concatenate([[0], np.cumsum(n)])
    dist, pair = rows["contact_dist"], rows["contact_geom"]
    deepest = np.full(len(n), np.inf, np.float32)
    has = n > 0
    deepest[has] = np.minimum.reduceat(dist, off[:-1][has]) if dist.size else []
    label = lambda g: geom_name[g] or f"{body_name[geom_body[g]]}#{g}"  # noqa: E731
    step_of = np.repeat(rows["step"], n)
    out = {}
    for i in np.flatnonzero(dist < -DEEP):
        key = tuple(sorted((label(pair[i, 0]), label(pair[i, 1]))))
        e = out.setdefault(key, {"pair": list(key), "max_depth_mm": 0.0, "steps": set()})
        e["max_depth_mm"] = max(e["max_depth_mm"], round(-float(dist[i]) * 1000, 2))
        e["steps"].add(int(step_of[i]))
    audit = [
        {**e, "steps": len(e["steps"]), "first_step": min(e["steps"]), "last_step": max(e["steps"])}
        for e in sorted(out.values(), key=lambda e: -e["max_depth_mm"])
    ]
    return deepest, audit


# ---- bundle --------------------------------------------------------------------------------------------------------
def build(pkg, out) -> dict:
    pkg, out = Path(pkg), Path(out)
    problems, rows = verify(pkg)
    if problems:
        raise SystemExit("source package rejected:\n  " + "\n  ".join(problems))
    if out.exists() and any(out.iterdir()):
        raise SystemExit(f"{out} is not empty")
    (out / "textures").mkdir(parents=True)
    man = json.loads((pkg / "manifest.json").read_bytes())
    st = load_npz(pkg / "static.npz")
    deepest, audit = contact_audit(rows, st["geom_name"], st["body_name"], st["geom_bodyid"])
    np.savez_compressed(out / "poses.npz", **{k: rows[k] for k in POSE_KEYS}, contact_deepest=deepest)
    for f in ("static.npz", "events.jsonl", "manifest.json"):
        shutil.copyfile(pkg / f, out / ("source_" + f if f == "manifest.json" else f))
    for name in man["model"]["textures"].values():
        shutil.copyfile(pkg / "assets" / name, out / "textures" / name)
    files = sorted(str(x.relative_to(out)) for x in out.rglob("*") if x.is_file())
    info = {
        "format": BUNDLE,
        "version": 1,
        "source": {
            "path": str(pkg),
            "manifest_sha256": sha256(pkg / "manifest.json"),
            "git": man["git"],
            "start_utc": man["start_utc"],
            "verified": "hashes, index and event chains, step continuity, t_sim, belt travel, unit quaternions",
        },
        "dt": man["dt"],
        "steps": man["steps"],
        "belts": man["belts"],
        "cameras": man["cameras"],
        "textures": man["model"]["textures"],
        "contact_audit": {"deeper_than_mm": DEEP * 1000, "pairs": audit},
        "files": {f: sha256(out / f) for f in files},
    }
    (out / "bundle.json").write_text(json.dumps(info, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    return info


def check(bundle) -> list:
    """Problems with a render bundle: missing, altered or unlisted files."""
    bundle = Path(bundle)
    try:
        info = json.loads((bundle / "bundle.json").read_bytes())
    except (OSError, ValueError) as e:
        return [f"bundle.json unreadable: {e}"]
    if info.get("format") != BUNDLE:
        return ["not a render bundle"]
    required = {"source_manifest.json", "static.npz", "poses.npz", "events.jsonl"}
    required.update("textures/" + x for x in info["textures"].values())
    if not required.issubset(info["files"]) or info.get("version") != 1:
        return ["incomplete or unsupported bundle"]
    if any(x.is_symlink() for x in bundle.rglob("*")) or any(
        Path(f).is_absolute() or ".." in Path(f).parts for f in info["files"]
    ):
        return ["external bundle reference"]
    p = [f"{f}: missing or sha256 mismatch" for f, h in info["files"].items() if sha256_or_none(bundle / f) != h]
    found = {str(x.relative_to(bundle)) for x in bundle.rglob("*") if x.is_file()} - {"bundle.json"}
    p += [f"{f}: not listed in bundle.json" for f in sorted(found - set(info["files"]))]
    return p


def sha256_or_none(path):
    return sha256(path) if path.is_file() else None


class Bundle:
    """Read-only view of a checked bundle: static geometry, events and pose sampling at any time t."""

    def __init__(self, path):
        self.path = Path(path)
        problems = check(self.path)
        if problems:
            raise ValueError("render bundle rejected: " + "; ".join(problems))
        self.info = json.loads((self.path / "bundle.json").read_bytes())
        self.static = load_npz(self.path / "static.npz")
        self.rows = load_npz(self.path / "poses.npz")
        self.events = [json.loads(x) for x in (self.path / "events.jsonl").read_bytes().splitlines()]
        self.dt = float(self.info["dt"])
        self.first = int(self.rows["step"][0])
        self.t_end = float(self.rows["step"][-1]) * self.dt

    def sample(self, t: float) -> dict:
        x = t / self.dt - self.first
        i = int(np.floor(x))
        if i < 0 or i >= len(self.rows["step"]) or (x > i and i + 1 >= len(self.rows["step"])):
            raise KeyError(f"t={t} outside recorded steps")
        a = x - i
        j = min(i + 1, len(self.rows["step"]) - 1)
        r = self.rows

        def lerp(k):
            return (1 - a) * r[k][i].astype(np.float64) + a * r[k][j].astype(np.float64)

        def qs(k):
            return slerp(r[k][i].astype(np.float64), r[k][j].astype(np.float64), a)

        return {
            "t": t,
            "body_pos": lerp("body_pos"),
            "body_quat": qs("body_quat"),
            "cam_pos": lerp("cam_pos"),
            "cam_quat": qs("cam_quat"),
            "belt_travel": lerp("belt_travel"),
        }

    def geom_world(self, s, geoms=None):
        st = self.static
        g = np.arange(len(st["geom_type"])) if geoms is None else np.asarray(geoms)
        b = st["geom_bodyid"][g]
        bq = s["body_quat"][b]
        return s["body_pos"][b] + quat_rot(bq, st["geom_pos"][g]), quat_mul(bq, st["geom_quat"][g])

    def body(self, name):
        return int(np.flatnonzero(self.static["body_name"] == name)[0])

    def geom(self, name):
        return int(np.flatnonzero(self.static["geom_name"] == name)[0])


def project(K, cam_pos, cam_quat, pts):
    """Pixel (u right, v down) of world points for a camera looking along its local -z with +y up; NaN if behind."""
    local = quat_rot(np.array([cam_quat[0], *(-np.asarray(cam_quat[1:]))]), np.asarray(pts) - cam_pos)
    z = np.where(local[..., 2] < 0, -local[..., 2], np.nan)
    K = np.asarray(K)
    return np.stack([K[0, 2] + K[0, 0] * local[..., 0] / z, K[1, 2] - K[1, 1] * local[..., 1] / z], -1)


def fixture_posts(size, center_z):
    """Box half-sizes and offsets in a fixed horizontal receiver's frame, entirely below its footprint."""
    x, y, z = map(float, size)
    h = (center_z - z) / 2
    if h <= 0:
        return []
    if y < 0.035:  # independent narrow rails, never cross the withdrawal slot
        return [((min(x * 0.45, 0.02), y * 0.8, h), (0, 0, -z - h))]
    r = min(0.024, x / 4, y / 4)
    return [((r, r, h), (sx * (x - 2 * r), sy * (y - 2 * r), -z - h)) for sx in (-1, 1) for sy in (-1, 1)]


def route_caption(events, step, *, single=False, item_id=None):
    """Only evidence already recorded for the tracked item. A command never implies arrival."""
    if not single and item_id is None:
        return ""
    codes, outlets = set(), set()
    for ev in events:
        if ev["step"] > step:
            continue
        data = ev["data"]
        ids = {src[k] for src in (ev, data) for k in ("item_id", "parcel_id") if src.get(k) is not None}
        if item_id is not None and ids != {item_id}:
            continue
        if ev["kind"] == "decode" and data.get("status") == "ok":
            codes.update(x for x in data.get("texts", []) if x)
        if ev["kind"] == "command" and data.get("skill") == "place" and data.get("outlet"):
            outlets.add(data["outlet"])
    code = f"  /  {next(iter(codes))}" if len(codes) == 1 else ""
    lane = f"  ·  指令出口 {next(iter(outlets))}" if len(outlets) == 1 else ""
    return code + lane


def edit_shots(B, spec, presets):
    if spec["manifest"] != B.info["source"]["manifest_sha256"] or spec["bundle"] != sha256(B.path / "bundle.json"):
        raise ValueError("wrong trajectory for edit")
    depths = B.rows["contact_deepest"]
    if np.isnan(depths).any() or np.min(depths) < -0.001:
        raise ValueError("contact depth exceeds 1 mm or is unknown")
    out = {}
    last = -1
    for i, (preset, caption, start, frames, speed, key, override) in enumerate(spec["shots"]):
        stop = start + (frames - 1) * speed / 24
        if not (0 <= key < frames and speed > 0 and last < start <= stop <= B.t_end):
            raise ValueError("invalid key or non-monotonic edit")
        out[f"cut{i:02d}"] = {
            **presets[preset],
            **override,
            "caption": caption,
            "t0": start,
            "t1": stop,
            "speed": speed,
            "key": key,
        }
        last = stop
    if not out:
        raise ValueError("empty edit")
    return out


def frame_times(t0, t1, speed, fps):
    """Sim time of output frame n: t0 + n * speed / fps, up to and including t1 (non-integer steps are normal)."""
    if not np.isfinite([t0, t1, speed, fps]).all() or t1 < t0 or speed <= 0 or fps <= 0:
        raise ValueError("invalid shot interval or rate")
    n = int(np.floor((t1 - t0) / speed * fps + 1e-9)) + 1
    return t0 + np.arange(max(n, 1)) * speed / fps


def smooth_track(B, body, times, sigma):
    """Gaussian-smoothed world position of a body at `times` (camera aim only; the body itself is not smoothed)."""
    lo, hi = max(0.0, float(np.min(times)) - 3 * sigma), min(B.t_end, float(np.max(times)) + 3 * sigma)
    ts = np.linspace(lo, hi, max(2, int((hi - lo) * 20) + 1))
    pos = np.array([B.sample(float(t))["body_pos"][body] for t in ts])
    w = np.exp(-0.5 * ((np.asarray(times)[:, None] - ts[None, :]) / sigma) ** 2)
    return (w @ pos) / w.sum(1, keepdims=True)


def box_corners(size):
    sx, sy, sz = size
    return np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)])


def main(argv) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("build", help="verify PKG and write a render bundle to OUT")
    b.add_argument("pkg")
    b.add_argument("out")
    c = sub.add_parser("check", help="check a render bundle")
    c.add_argument("bundle")
    v = sub.add_parser("verify", help="verify a telemetry package only")
    v.add_argument("pkg")
    a = ap.parse_args(argv)
    if a.cmd == "build":
        info = build(a.pkg, a.out)
        print(json.dumps({"ok": True, "files": len(info["files"]), "contact_audit": info["contact_audit"]}, indent=1))
        return 0
    problems = check(a.bundle) if a.cmd == "check" else verify(a.pkg)[0]
    print(json.dumps({"ok": not problems, "problems": problems}, indent=1, ensure_ascii=False))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else sys.argv[1:]))
