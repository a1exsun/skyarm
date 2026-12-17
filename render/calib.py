"""Calibrate the Blender renderer against the bundle and MuJoCo reference frames, with negatives that must fail.

  BLENDER -b --factory-startup -noaudio --python-exit-code 1 --python render/calib.py -- \
      --bundle render/out/bundle/flip_300 --out render/out/calib [--mjref render/out/mjref]

Checks (thresholds in CHECKS):
  world   Blender world positions of parcel corners, label corners, extreme vertices of asymmetric arm links and
          finger pads, at non-integer step times, equal the bundle's body pose * geom pose * local point.
  project Blender's own projection (bpy_extras) of those points through recorded cameras equals the pinhole model
          of the manifest intrinsics (camera looks along -z, +y up), including a camera riding on the right wrist.
  id      per-pixel geom ids rendered by Blender equal MuJoCo's segmentation of the same checkpoint (mjref.py seg).
  label   the bottom-scan frame at the recorded decode time shows the label texture the right way round (normalised
          cross-correlation with the texture through the projection, against its mirror image); the crop is written
          for `mjref.py decode`.
Negatives: quaternions read as x,y,z,w; geom local pose dropped; nearest step instead of interpolation; camera
looking along +z; a mirrored label; a tampered bundle. Each must make its check fail, or calibration fails.
"""

import argparse
import json
import shutil
import sys
import tempfile
from fractions import Fraction
from pathlib import Path

import bpy
import numpy as np
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Quaternion, Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bundle as rb  # noqa: E402
import scene as sc  # noqa: E402

TIMES = (14.5643, 24.2117, 33.0007, 54.0011, 60.1339)  # non-integer steps: rest, grip, flip, fast carry, release
VIEWS = (("scan_bottom", 14.5643), ("right_wrist", 24.2117), ("overview", 33.0007), ("closeup", 54.0011))
CHECKS = {"world_m": 1e-5, "project_px": 0.05, "iou": 0.95, "agree": 0.995, "ncc": 0.8, "ncc_margin": 0.3}
LINKS = ("left/forearm_link", "left/wrist_3_link", "right/forearm_link", "right/wrist_3_link")


def probe_points(B):
    """(geom, local point) pairs: parcel and label corners, extreme vertices of asymmetric links, finger pads."""
    st = B.static
    pts = [(B.geom("p"), c) for c in rb.box_corners(st["geom_size"][B.geom("p")])]
    lab = B.geom("p_label0")
    sx, sy, sz = st["geom_size"][lab]
    pts += [(lab, np.array([x, y, sz])) for x in (-sx, sx) for y in (-sy, sy)]
    for link in LINKS:
        g = next(int(g) for g in np.flatnonzero(st["geom_bodyid"] == B.body(link)) if st["geom_type"][g] == sc.MESH)
        v, _ = sc.compiled_mesh(st, g)
        score = v @ np.array([1.0, 2.0, 3.0])
        pts += [(g, v[score.argmax()]), (g, v[score.argmin()])]
    for pad in ("right_pad_a", "right_pad_b"):
        g = B.geom(pad)
        pts += [(g, rb.box_corners(st["geom_size"][g])[k]) for k in (0, 7)]
    return pts


def expected_world(B, s, pts):
    g = np.array([p[0] for p in pts])
    pos, quat = B.geom_world(s, g)
    return pos + rb.quat_rot(quat, np.array([p[1] for p in pts]))


def blender_world(stage, pts):
    bpy.context.view_layer.update()
    return np.array([list(stage.geoms[g].matrix_world @ Vector(tuple(p))) for g, p in pts])


def pose_variant(stage, B, t, variant):
    s = B.sample(t)  # the truth the checks compare against; variants only change what Blender is given
    if variant == "floor_step":
        k = int(np.floor(t / B.dt)) - B.first
        stage.pose({**s, **{key: B.rows[key][k].astype(np.float64) for key in ("body_pos", "body_quat")}})
    else:
        stage.pose(s)
    if variant == "quat_xyzw":
        for b, e in enumerate(stage.bodies):
            q = s["body_quat"][b]
            e.rotation_quaternion = (q[3], q[0], q[1], q[2])  # w,x,y,z array misread as x,y,z,w
    for g, o in stage.geoms.items():
        if variant == "no_geom_local":
            o.location, o.rotation_quaternion = (0, 0, 0), (1, 0, 0, 0)
        else:
            o.location, o.rotation_quaternion = B.static["geom_pos"][g], B.static["geom_quat"][g]
    return s


def probe_time(B, t):
    if B.t_end >= max(TIMES):
        return t
    # Compress only the calibration schedule, never the recorded motion.
    return t * B.t_end / (max(TIMES) + B.dt)


def check_world(stage, B, variant=None):
    pts, worst = probe_points(B), 0.0
    for t in TIMES:
        t = probe_time(B, t)
        s = pose_variant(stage, B, t, variant)
        worst = max(worst, float(np.abs(blender_world(stage, pts) - expected_world(B, s, pts)).max()))
    pose_variant(stage, B, probe_time(B, TIMES[0]), None)
    return {"max_error_m": worst, "pass": worst <= CHECKS["world_m"]}


def check_sampling(stage, B, reverse=False):
    """Read actual shader translations at 30 fps against independent rational frame times."""
    travel = B.rows["belt_travel"]
    if set(stage.belts) != set(range(travel.shape[1])):
        return {"pass": False, "reason": "missing belt shader"}
    dt = Fraction(str(B.dt))
    times = rb.frame_times(B.first * B.dt, B.t_end, 1, 30)
    worst = clock = 0.0
    for i, t in enumerate(times):
        exact = B.first * dt + Fraction(i, 30)
        clock = max(clock, abs(float(exact) - float(t)))
        s = B.sample(float(t))
        if reverse:
            s["belt_travel"] *= -1
        stage.pose(s)
        k, a = divmod(exact / dt - B.first, 1)
        want = (1 - float(a)) * travel[k] + float(a) * travel[min(k + 1, len(travel) - 1)]
        got = np.array([-stage.belts[j].inputs[1].default_value[0] for j in range(len(want))])
        worst = max(worst, float(np.abs(got - want).max()))
    return {
        "frames": len(times),
        "belts": len(stage.belts),
        "max_error_m": worst,
        "max_time_error_s": clock,
        "pass": worst <= 0.001 and clock <= 1e-6,
    }


def check_project(stage, B, variant=None):
    pts, out = probe_points(B), {}
    for cam, t in VIEWS:
        t = probe_time(B, t)
        s = pose_variant(stage, B, t, None)
        if cam == "scan_bottom":
            decoded = next(
                (
                    e
                    for e in B.events
                    if e["kind"] == "decode" and e["data"].get("camera") == cam and e["data"].get("status") == "ok"
                ),
                None,
            )
            if decoded:
                t = decoded["step"] * B.dt
        info = B.info["cameras"][cam]
        stage.view_record(s, cam, info["resolution"])
        if variant == "cam_plus_z":
            stage.cam.rotation_quaternion = stage.cam.rotation_quaternion @ Quaternion((0, 1, 0), np.pi)
        bpy.context.view_layer.update()
        c = int(np.flatnonzero(B.static["cam_name"] == cam)[0])
        world = expected_world(B, s, pts)
        want = rb.project(info["K"], s["cam_pos"][c], s["cam_quat"][c], world)
        w, h = info["resolution"]
        got, front = [], []
        for p in world:
            v = world_to_camera_view(stage.scene, stage.cam, Vector(tuple(p)))
            got.append((v.x * w, (1 - v.y) * h))
            front.append(v.z > 0)
        front = np.array(front) & (rb.quat_rot(rb_conj(s["cam_quat"][c]), world - s["cam_pos"][c])[:, 2] < 0)
        err = np.linalg.norm(np.array(got) - want, axis=1)
        out[cam] = {"t": t, "points": int(front.sum()), "max_px": float(err[front].max()) if front.any() else None}
        visible = front & (want[:, 0] >= 0) & (want[:, 0] < w) & (want[:, 1] >= 0) & (want[:, 1] < h)
        out[cam].update(
            in_frame=int(visible.sum()), in_frame_max_px=float(err[visible].max()) if visible.any() else None
        )
        if variant == "cam_plus_z" and not front.all():  # points behind the flipped camera are a failure too
            out[cam]["max_px"] = None
    if not out or any(v["max_px"] is None for v in out.values()):
        return {"views": out, "max_error_px": None, "pass": False}
    worst = max(v["max_px"] for v in out.values())
    # Keep the 1 px G1 limit even outside the sensor. Use the stricter tolerance inside.
    sensor = max((v["in_frame_max_px"] for v in out.values() if v["in_frame"]), default=None)
    return {
        "views": out,
        "max_error_px": worst,
        "sensor_max_px": sensor,
        "pass": sensor is not None and worst <= 1 and sensor <= CHECKS["project_px"],
    }


def rb_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def read_png(path):
    """Top-down uint8 RGB of an image written by Blender, read as raw bytes (no colour management)."""
    img = bpy.data.images.load(str(path))
    img.colorspace_settings.name = "Non-Color"
    w, h = img.size
    px = np.empty(w * h * 4, np.float32)
    img.pixels.foreach_get(px)
    bpy.data.images.remove(img)
    return np.rint(px.reshape(h, w, 4)[::-1, :, :3] * 255).astype(np.int32)


def render_still(stage, path):
    stage.scene.render.filepath = str(path)
    bpy.ops.render.render(write_still=True)
    return read_png(path)


def decode_ids(rgb, n):
    pal, _ = sc.id_palette(n)
    ids = np.empty(rgb.shape[:2], np.int32)
    for y in range(0, len(rgb), 16):
        patch = rgb[y : y + 16].astype(np.int32)
        delta = patch[..., None, :] - pal.astype(np.int32)
        d = np.sum(delta * delta, axis=-1, dtype=np.int32)
        ids[y : y + 16] = np.where(d.min(-1) <= 36, d.argmin(-1), -2)
    return np.where(np.abs(rgb).sum(-1) <= 6, -1, ids)  # black background; -2 = colour off the palette


def check_ids(B, ref_dir, out, variant=None):
    stage = sc.Stage(B, "id")
    sc.setup_render(stage.scene, "id", "CYCLES", ARGS.device, 1, ARGS.threads, 0.0)
    stage.scene.render.image_settings.file_format = "PNG"
    stage.scene.render.image_settings.color_mode = "RGB"
    res, ngeom = [], len(B.static["geom_type"])
    for ref in sorted(Path(ref_dir).glob("*.npz")):
        with np.load(ref, allow_pickle=False) as z:
            seg, step, size, cam = z["seg"], int(z["step"]), z["size"].tolist(), str(z["cam"])
            clip = z["clip"].tolist()
        t = step * B.dt
        s = pose_variant(stage, B, t, variant)
        stage.view_record(s, cam, size)
        stage.cam.data.clip_start, stage.cam.data.clip_end = clip  # MuJoCo's planes (znear, zfar) * extent
        ids = decode_ids(render_still(stage, out / f"id_{cam}_{step}{'_' + variant if variant else ''}.png"), ngeom)
        both = (ids >= 0) | (seg >= 0)
        agree = float((ids[both] == seg[both]).mean())
        ious = {}
        for g in np.unique(np.concatenate([ids[ids >= 0], seg[seg >= 0]])):
            a, b = ids == g, seg == g
            if max(a.sum(), b.sum()) >= 200:
                ious[stage.label(int(g))] = round(float((a & b).sum() / (a | b).sum()), 4)
        res.append({"ref": ref.name, "agree": round(agree, 4), "off_palette": int((ids == -2).sum()), "iou": ious})
    links = {stage.label(g) for g in np.flatnonzero(np.isin(B.static["geom_bodyid"], [B.body(x) for x in LINKS]))}
    # IoU is judged on the subject only; thin coplanar bin walls z-fight in MuJoCo and are left to `agree`
    subject = links | {"p", "p_label0"} | {n for n in map(str, B.static["geom_name"]) if n.startswith("right_")}
    for r in res:
        focus = [v for k, v in r["iou"].items() if k in subject]
        r["subject_iou_min"] = min(focus) if focus else None
    ok = bool(res) and all(
        r["agree"] >= CHECKS["agree"] and (r["subject_iou_min"] is not None and r["subject_iou_min"] >= CHECKS["iou"])
        for r in res
    )
    seen = sorted({k for r in res for k in r["iou"]} & links)
    return {"frames": res, "asymmetric_links_seen": seen, "pass": ok and bool(seen)}


def label_ncc(B, rgb, crop, t, tex):
    """Correlation of the rendered label with its texture through the recorded projection, and with the mirror."""
    s = B.sample(t)
    lab = B.geom("p_label0")
    sx, sy, sz = B.static["geom_size"][lab]
    u, v = np.meshgrid(np.linspace(0.03, 0.97, 120), np.linspace(0.03, 0.97, 120))
    local = np.stack([(2 * u - 1) * sx, (2 * v - 1) * sy, np.full_like(u, sz)], -1).reshape(-1, 3)
    pos, quat = B.geom_world(s, [lab])
    world = pos[0] + rb.quat_rot(quat[0], local)
    c = int(np.flatnonzero(B.static["cam_name"] == "scan_bottom")[0])
    px = rb.project(B.info["cameras"]["scan_bottom"]["K"], s["cam_pos"][c], s["cam_quat"][c], world)
    gray = rgb.mean(-1)
    x, y = px[:, 0] - crop[0] - 0.5, px[:, 1] - crop[1] - 0.5
    shot = bilinear(gray, x, y)
    th, tw = tex.shape
    rows, cols = (1 - v.ravel()) * (th - 1), u.ravel() * (tw - 1)  # row 0 of the image is the label's +y edge
    want = bilinear(tex, cols, rows)
    mirror = bilinear(tex, (tw - 1) - cols, rows)
    return ncc(shot, want), ncc(shot, mirror)


def bilinear(img, x, y):
    x0 = np.clip(np.floor(x).astype(int), 0, img.shape[1] - 2)
    y0 = np.clip(np.floor(y).astype(int), 0, img.shape[0] - 2)
    ax, ay = np.clip(x - x0, 0, 1), np.clip(y - y0, 0, 1)
    top = img[y0, x0] * (1 - ax) + img[y0, x0 + 1] * ax
    bot = img[y0 + 1, x0] * (1 - ax) + img[y0 + 1, x0 + 1] * ax
    return top * (1 - ay) + bot * ay


def ncc(a, b):
    a, b = a - a.mean(), b - b.mean()
    return float((a * b).sum() / np.sqrt((a * a).sum() * (b * b).sum()))


def check_label(B, out, mirror=False):
    ev = next(
        e
        for e in B.events
        if e["kind"] == "decode" and e["data"]["camera"] == "scan_bottom" and e["data"].get("status") == "ok"
    )
    t = ev["step"] * B.dt
    stage = sc.Stage(B, "flat", label_mirror=mirror)
    sc.setup_render(stage.scene, "flat", "CYCLES", ARGS.device, 16, ARGS.threads, 0.0)
    r = stage.scene.render
    r.image_settings.file_format, r.image_settings.color_mode = "PNG", "RGB"
    s = B.sample(t)
    w, h = B.info["cameras"]["scan_bottom"]["resolution"]
    stage.pose(s)
    stage.view_record(s, "scan_bottom", (w, h))
    lab = B.geom("p_label0")
    sx, sy, sz = B.static["geom_size"][lab]
    pos, quat = B.geom_world(s, [lab])
    corners = pos[0] + rb.quat_rot(quat[0], np.array([[x, y, sz] for x in (-sx, sx) for y in (-sy, sy)]))
    c = int(np.flatnonzero(B.static["cam_name"] == "scan_bottom")[0])
    px = rb.project(B.info["cameras"]["scan_bottom"]["K"], s["cam_pos"][c], s["cam_quat"][c], corners)
    x0, y0 = (np.floor(px.min(0)) - 60).astype(int).clip(0)
    x1, y1 = np.minimum(np.ceil(px.max(0)) + 60, (w, h)).astype(int)
    r.use_border, r.use_crop_to_border = True, True
    r.border_min_x, r.border_max_x, r.border_min_y, r.border_max_y = x0 / w, x1 / w, (h - y1) / h, (h - y0) / h
    name = "label_crop_mirror.png" if mirror else "label_crop.png"
    rgb = render_still(stage, out / name)
    if rgb.shape[:2] != (y1 - y0, x1 - x0):
        raise SystemExit(f"border crop {rgb.shape[:2]} != {(y1 - y0, x1 - x0)}: crop offset unknown")
    img = bpy.data.images.load(str(B.path / "textures" / B.info["textures"][sc.texture_key(B.static, lab)]))
    img.colorspace_settings.name = "Non-Color"
    tw, th = img.size
    tp = np.empty(tw * th * 4, np.float32)
    img.pixels.foreach_get(tp)
    tex = tp.reshape(th, tw, 4)[::-1, :, :3].mean(-1) * 255
    good, mirrored = label_ncc(B, rgb.astype(np.float64), (x0, y0), t, tex)
    ok = good >= CHECKS["ncc"] and good - mirrored >= CHECKS["ncc_margin"]
    return {"t": t, "decode_event": ev["data"], "crop": name, "px_per_label": float(np.ptp(px[:, 0])),
            "ncc": round(good, 4), "ncc_mirror": round(mirrored, 4), "pass": bool(ok)}  # fmt: skip


def check_tamper(B, out):
    tmp = Path(tempfile.mkdtemp(dir=out))
    shutil.copytree(B.path, tmp, dirs_exist_ok=True)
    f = tmp / "poses.npz"
    data = bytearray(f.read_bytes())
    data[len(data) // 2] ^= 0x01
    f.write_bytes(bytes(data))
    try:
        rb.Bundle(tmp)
        rejected = False
    except ValueError:
        rejected = True
    shutil.rmtree(tmp)
    return {"pass": not rejected}  # a negative "passes" its check only if the tampering went unnoticed


def main(argv):
    global ARGS
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--bundle", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--mjref", help="directory of mjref.py seg outputs (*.npz)")
    ap.add_argument("--device", default="auto")
    ap.add_argument("--threads", type=int, default=2)
    ap.add_argument("--skip-label", action="store_true")
    ARGS = ap.parse_args(argv)
    out = Path(ARGS.out)
    out.mkdir(parents=True, exist_ok=True)
    B = rb.Bundle(ARGS.bundle)
    stage = sc.Stage(B, "grey")
    rep = {"bundle": B.info["source"], "thresholds": CHECKS, "checks": {}, "negatives": {}}
    rep["checks"]["sampling"] = check_sampling(stage, B)
    rep["negatives"]["sampling/reversed"] = check_sampling(stage, B, True)
    rep["checks"]["world"] = check_world(stage, B)
    rep["checks"]["project"] = check_project(stage, B)
    for v in ("quat_xyzw", "no_geom_local", "floor_step"):
        rep["negatives"][f"world/{v}"] = check_world(stage, B, v)
    rep["negatives"]["project/cam_plus_z"] = check_project(stage, B, "cam_plus_z")
    rep["negatives"]["bundle/tampered"] = check_tamper(B, out)
    if ARGS.mjref:
        rep["checks"]["id"] = check_ids(B, ARGS.mjref, out)
        rep["negatives"]["id/quat_xyzw"] = check_ids(B, ARGS.mjref, out, "quat_xyzw")
    if not ARGS.skip_label:
        rep["checks"]["label"] = check_label(B, out)
        rep["negatives"]["label/mirror"] = check_label(B, out, mirror=True)
        texts = rep["checks"]["label"]["decode_event"]["texts"]
        rep["decode_command"] = f"python render/mjref.py decode {out / 'label_crop.png'} --expect {texts[0]}"
    failed = [k for k, v in rep["checks"].items() if not v["pass"]]
    accepted = [k for k, v in rep["negatives"].items() if v["pass"]]
    rep["ok"] = not failed and not accepted
    rep["failed_checks"], rep["negatives_not_rejected"] = failed, accepted
    (out / "calib.json").write_text(
        json.dumps(rep, allow_nan=False, indent=1, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    print(json.dumps({"ok": rep["ok"], "failed_checks": failed, "negatives_not_rejected": accepted}))
    return 0 if rep["ok"] else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []))
