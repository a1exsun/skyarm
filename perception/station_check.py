"""Static joint check against the real station model (sim/scene.py, read-only): its add_parcel label mapping, its
cameras at their own CAMERA_RES and its lights. No physics stepping, no arms moving: the parcel is placed as an
initial state at the end stop (top view) or at the scan pose sim/experiments.py uses (standoff 0.40 m).
Reported apart from the mini scene.

Check print orientation independently of decoding, then swap A/B at each fixed pose under station lighting.

Usage (repo root): nice sim/.venv/bin/python -m perception.station_check  -> perception/out/station.json
"""

import json
import pathlib
import sys

import mujoco
import numpy as np
from PIL import Image

from perception import decoder, labels
from perception.bench import NOREAD_PX, READ_PX, module_m

OUT = pathlib.Path(__file__).resolve().parent / "out"
STANDOFF = 0.40  # sim/experiments.py scan_bottom default
CASES = [  # (size, label face, camera, fmt, side m)
    ((0.30, 0.22, 0.11), "+z", "top", "qr", 0.08),
    ((0.35, 0.25, 0.20), "+z", "top", "qr", 0.08),
    ((0.35, 0.25, 0.20), "+z", "top", "code128", 0.11),
    ((0.35, 0.25, 0.20), "-z", "scan_bottom", "qr", 0.08),
    ((0.35, 0.25, 0.20), "-z", "scan_bottom", "code128", 0.07),
    ((0.35, 0.25, 0.20), "-z", "scan_bottom", "code128", 0.11),
    ((0.22, 0.16, 0.08), "-z", "scan_bottom", "qr", 0.07),
    ((0.30, 0.22, 0.11), "+y", "scan_side", "qr", 0.08),
    ((0.30, 0.22, 0.11), "+y", "scan_side", "code128", 0.07),
    ((0.30, 0.22, 0.11), "+y", "scan_side", "code128", 0.11),
]


def marks(rgb):
    """Require channel dominance and a compact patch. PIL green is 128, red and blue are 255."""
    px = rgb.astype(np.int16)
    out = []
    for ch, floor in enumerate((50, 25, 50)):
        primary = px[..., ch]
        other = np.maximum(px[..., (ch + 1) % 3], px[..., (ch + 2) % 3])
        ys, xs = np.nonzero((primary > floor) & (10 * other < 3 * primary))
        if len(xs) < 20 or len(xs) < 0.5 * (np.ptp(xs) + 1) * (np.ptp(ys) + 1):
            out.append(None)
        else:
            out.append([float(xs.mean()), float(ys.mean())])
    return out


def orientation(c):
    """Expected corner centres from 160 mm print, 450 mm depth, 30 degree FOV and 64/512 marks."""
    if None in c:
        return "missing"
    corners = np.array([[1, 1], [-1, 1], [1, -1]]) * 0.08 * (1 - 64 / 512) * 240 / (0.45 * np.tan(np.radians(15)))
    for name, signs in (("upright", (-1, -1)), ("mirror", (1, -1)), ("rot180", (1, 1))):
        if np.allclose(c, 240 + corners * signs, atol=8):
            return name
    return "unexpected"


def handed(rgb):
    """+1 if the marks read as printed (any rotation), -1 if mirrored, 0 if not visible."""
    c = marks(rgb)
    if None in c:
        return 0
    c = np.array(c)
    a, b = c[1] - c[0], c[2] - c[0]  # red->green (print right), red->blue (print down), image y down
    return int(np.sign(a[0] * b[1] - a[1] * b[0]))


def render(m, d, cam, res):
    with mujoco.Renderer(m, res[1], res[0]) as r:
        r.update_scene(d, cam)
        return r.render()


def shoot(scene, size, face, cam, png, side):
    if cam in ("top", "scan_top"):  # parcel against the end stop, as the infeed leaves it
        pos = (scene.STOP_X - size[0] / 2 - 0.01, 0.0, scene.BELT_Z + size[2] / 2 + 1e-4)
    else:
        pos = (scene.SCAN[0], scene.SCAN[1], scene.BELT_Z + STANDOFF + size[2] / 2)
    yaw = np.pi / 2 if cam == "scan_bottom" and size[0] == 0.35 else 0.0
    spec = scene.build([scene.Parcel("p", size, 1.0, pos, yaw=yaw, labels=[scene.Label(face, str(png), (side, side))])])
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    res = scene.CAMERA_RES[cam]
    rgb = render(m, d, cam, res)
    g, cid = m.geom("p_label0").id, m.camera(cam).id
    to_cam = d.cam_xpos[cid] - d.geom_xpos[g]
    n = d.geom_xmat[g].reshape(3, 3)[:, 2]  # sim labels are thin boxes whose local z is the face normal
    tilt = np.degrees(np.arccos(n @ to_cam / np.linalg.norm(to_cam)))
    depth = to_cam @ d.cam_xmat[cid].reshape(3, 3)[:, 2]
    f_px = res[1] / 2 / np.tan(np.radians(m.cam_fovy[cid]) / 2)
    # crop around the label's image position: the top view also holds red and green station parts
    p = -to_cam @ d.cam_xmat[cid].reshape(3, 3)
    x, y, r = res[0] / 2 + f_px * p[0] / -p[2], res[1] / 2 - f_px * p[1] / -p[2], 0.75 * side * f_px / depth
    crop = rgb[max(0, int(y - r)) : int(y + r), max(0, int(x - r)) : int(x + r)]
    return rgb, f_px / depth * np.cos(np.radians(tilt)), float(tilt), res, crop


def six_faces(scene, png):
    """sim's add_parcel on all six faces of a cube, each seen from outside with image up = +v: marks must be
    upright (red left of green, above blue), not only unmirrored."""
    centre = np.array([1.6, 1.6, 1.0])  # free space away from the cell
    labs = [scene.Label(f, str(png), (0.16, 0.16)) for f in labels.FACES]
    spec = scene.build([scene.Parcel("cube", (0.3, 0.3, 0.3), 1.0, tuple(centre), labels=labs)])
    for f in labels.FACES:
        u, v, n = labels.face_frame(f)
        spec.worldbody.add_camera(name=f"face{f}", pos=(centre + n * 0.6).tolist(), xyaxes=[*u, *v], fovy=30)
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    out = {}
    for f in labels.FACES:
        rgb = render(m, d, f"face{f}", (480, 480))
        c = marks(rgb)
        out[f] = {
            "marks": c,
            "orientation": orientation(c),
            "rgb": [rgb[y, x].tolist() for y, x in ((118, 118), (118, 360), (360, 118), (240, 240))],
        }
    return out


def station_scene():
    """The station imports its sibling line.py by name."""
    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "sim"))
    try:
        from sim import scene
    finally:
        sys.path.pop(0)
    return scene


def main():
    scene = station_scene()

    tmp = OUT / "station"
    tmp.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(5)
    corner = labels.make_label(tmp / "marks.png", None, corner_marks=True)
    blank = labels.make_label(tmp / "blank.png")
    controls = {"upright": six_faces(scene, corner), "blank": six_faces(scene, blank)}
    with Image.open(corner) as img:
        for name, op in (("mirror", Image.Transpose.FLIP_LEFT_RIGHT), ("rot180", Image.Transpose.ROTATE_180)):
            path = tmp / f"{name}.png"
            img.transpose(op).save(path)
            controls[name] = six_faces(scene, path)
    faces = {f: result["orientation"] == "upright" for f, result in controls["upright"].items()}
    print("six faces upright:", faces)
    rows = []
    blanks = {}
    cases = CASES.copy()
    if "scan_top" in scene.CAMERA_RES:
        for height in (0.01, 0.20):
            cases.append(((0.35, 0.25, height), "+z", "scan_top", "code128", 0.07))
    for size, face, cam, fmt, side in cases:
        orient = handed(shoot(scene, size, face, cam, corner, side)[4])
        if cam not in blanks:
            rgb, _, _, _, crop = shoot(scene, size, face, cam, blank, side)
            blanks[cam] = {"marks": marks(crop), "status": decoder.decode(rgb, "blank", cam)["status"]}
        pair = (labels.new_id(rng), labels.new_id(rng))
        assert pair[0] != pair[1]
        for variant, text in zip("AB", pair, strict=True):
            png = labels.make_label(tmp / f"{text}.png", text, fmt)
            rgb, px_per_m, tilt, res, crop = shoot(scene, size, face, cam, png, side)
            px = module_m(fmt, side) * px_per_m
            r = decoder.decode(rgb, f"station-{len(rows)}", cam)
            cls = "readable" if px >= READ_PX else "unreadable" if px < NOREAD_PX else "marginal"
            rows.append(
                {
                    "lighting": "station",
                    "variant": variant,
                    "expected": text,
                    "texts": r["texts"],
                    "role": "location" if cam == "top" else "scanner",
                    "white_p95": int(np.percentile(crop, 95)),
                    "size": size,
                    "face": face,
                    "camera": cam,
                    "res": res,
                    "fmt": fmt,
                    "side_m": side,
                    "module_px": round(float(px), 2),
                    "tilt": round(tilt, 1),
                    "class": cls,
                    "status": r["status"],
                    "read": r["texts"] == [text],
                    "misread": sorted(set(r["texts"]) - {text}),
                    "handedness": orient,
                    "saturated": round(float((rgb.max(2) >= 255).mean()), 3),
                    "ms": r["ms"],
                }
            )
            print({k: rows[-1][k] for k in ("variant", "camera", "fmt", "side_m", "module_px", "status", "saturated")})
    (OUT / "station.json").write_text(
        json.dumps({"six_faces_upright": faces, "controls": controls, "blanks": blanks, "rows": rows}, indent=1)
    )
    for name, results in controls.items():
        for face, result in results.items():
            if name == "blank":
                assert result["marks"] == [None] * 3, (name, face, result)
            else:
                assert result["orientation"] == name, (name, face, result)
    assert all(b == {"marks": [None] * 3, "status": "none"} for b in blanks.values()), blanks
    assert all(r["read"] for r in rows if r["role"] == "scanner"), "scanner missed A/B"
    assert all(faces.values()), "a label face is mirrored or rotated"
    assert all(r["handedness"] == 1 for r in rows), "label mirrored or marks not visible on a station camera"
    assert not any(r["misread"] for r in rows), "misread"


if __name__ == "__main__":
    main()
