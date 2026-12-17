"""MuJoCo reference frames and barcode decoding for render calibration (sim/.venv, no physics stepping).

  python render/mjref.py seg PKG --out DIR --cam scan_bottom --steps 7250,12000 [--scale 0.25]
  python render/mjref.py decode IMG... --expect SA51902866

`seg` loads the package's own model.mjb (hash-checked against its manifest), sets the state of a recorded
checkpoint, runs forward kinematics only, and writes the RGB frame and a per-pixel geom-id map for one recorded
camera. It first checks that the forward kinematics reproduce the body poses recorded for that step, so the
reference shows the same instant the renderer reads from the bundle. `decode` reads barcodes from rendered images.
"""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
import zxingcpp
from PIL import Image


def sha256(path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def recorded_row(pkg, step):
    for raw in (pkg / "index.jsonl").read_bytes().splitlines():
        r = json.loads(raw)
        if r["first"] <= step <= r["last"]:
            with np.load(pkg / r["file"], allow_pickle=False) as z:
                return z["body_pos"][step - r["first"]], z["body_quat"][step - r["first"]]
    raise KeyError(step)


def seg(pkg, out, cam, step, scale):
    pkg, out = Path(pkg), Path(out)
    man = json.loads((pkg / "manifest.json").read_bytes())
    if sha256(pkg / "model.mjb") != man["model"]["mjb_sha256"]:
        raise SystemExit("model.mjb does not match the manifest")
    m = mujoco.MjModel.from_binary_path(str(pkg / "model.mjb"))
    with np.load(pkg / "state.npz", allow_pickle=False) as z:
        hit = np.flatnonzero(z["step"] == step)
        if not hit.size:
            raise SystemExit(f"step {step} is not a checkpoint; use one of {z['step'][:8].tolist()}...")
        state = z["state"][hit[0]]
    d = mujoco.MjData(m)
    mujoco.mj_setState(m, d, state, man["state_spec"])  # policy: allow B2 audit -- recorded checkpoint, no stepping
    mujoco.mj_forward(m, d)
    pos, quat = recorded_row(pkg, step)
    err = float(np.abs(d.xpos.astype(np.float32) - pos).max())
    qerr = float(np.abs(np.abs(np.sum(d.xquat * quat, 1)) - 1).max())
    if err > 1e-6 or qerr > 1e-6:
        raise SystemExit(f"checkpoint {step} does not reproduce its recorded row (pos {err:.3g} m, quat {qerr:.3g})")
    w0, h0 = man["cameras"][cam]["resolution"]
    w, h = round(w0 * scale), round(h0 * scale)
    m.vis.global_.offwidth, m.vis.global_.offheight = max(w, m.vis.global_.offwidth), max(h, m.vis.global_.offheight)
    opt = mujoco.MjvOption()
    opt.sitegroup[:] = 0  # sites are markers, not geometry
    with mujoco.Renderer(m, h, w) as r:
        r.update_scene(d, camera=cam, scene_option=opt)
        rgb = r.render().copy()
        r.enable_segmentation_rendering()
        r.update_scene(d, camera=cam, scene_option=opt)
        s = r.render()
    ids = np.where(s[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM), s[..., 0], -1).astype(np.int32)
    K = np.array(man["cameras"][cam]["K"]) * [[scale], [scale], [1]]
    out.mkdir(parents=True, exist_ok=True)
    stem = out / f"{cam}_{step}"
    clip = np.array([m.vis.map.znear, m.vis.map.zfar]) * m.stat.extent  # near objects are clipped like this
    np.savez_compressed(stem.with_suffix(".npz"), seg=ids, K=K, step=step, size=np.array([w, h]), cam=cam, clip=clip)
    Image.fromarray(rgb).save(stem.with_suffix(".png"))
    return {"cam": cam, "step": step, "size": [w, h], "clip_m": clip.tolist(), "pose_check_m": err,
            "geoms_visible": int(np.unique(ids).size)}  # fmt: skip


def decode(paths, expect):
    out = []
    for p in paths:
        gray = np.asarray(Image.open(p).convert("L"))
        texts = [b.text for b in zxingcpp.read_barcodes(gray)]
        out.append({"image": str(p), "texts": texts, "ok": expect in texts if expect else bool(texts)})
    return out


def main(argv) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("seg")
    s.add_argument("pkg")
    s.add_argument("--out", required=True)
    s.add_argument("--cam", required=True)
    s.add_argument("--steps", required=True, help="comma-separated checkpoint steps")
    s.add_argument("--scale", type=float, default=0.5)
    d = sub.add_parser("decode")
    d.add_argument("images", nargs="+")
    d.add_argument("--expect")
    a = ap.parse_args(argv)
    if a.cmd == "seg":
        res = [seg(a.pkg, a.out, a.cam, int(x), a.scale) for x in a.steps.split(",")]
        print(json.dumps(res, indent=1))
        return 0
    res = decode(a.images, a.expect)
    print(json.dumps(res, indent=1, ensure_ascii=False))
    return 0 if all(r["ok"] for r in res) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
