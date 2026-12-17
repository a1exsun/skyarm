"""Static joint check against the real station model (sim/scene.py, read-only): its add_parcel label mapping, its
cameras at their own CAMERA_RES and its lights. No physics stepping, no arms moving: the parcel is placed as an
initial state at the end stop (top view) or at the scan pose sim/experiments.py uses (standoff 0.40 m).
Reported apart from the mini scene.

Each case runs twice: with the station lights as built, and with `proposed_lighting` (the calibration suggestion in
README section 6), so the suggestion is measured, not argued. Also checks all six label faces for mirroring.

Usage (repo root): nice sim/.venv/bin/python -m perception.station_check  -> perception/out/station.json
"""

import json
import pathlib
import sys

import mujoco
import numpy as np

from perception import decoder, labels
from perception.bench import NOREAD_PX, READ_PX, module_m

SIM = pathlib.Path(__file__).resolve().parents[1] / "sim"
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


def proposed_lighting(scene, spec):
    """Up-facing albedo-1 surfaces land near 240 instead of > 255: weak headlight (it follows every camera), sun
    with headroom, no specular hot spots, and a ring light per scanner since the bottom face gets no sun."""
    hl = spec.visual.headlight
    hl.ambient, hl.diffuse, hl.specular = [0.15] * 3, [0.15] * 3, [0.0] * 3
    spec.light("sun").diffuse, spec.light("sun").specular = [0.45] * 3, [0.05] * 3
    spec.light("fill").diffuse, spec.light("fill").specular = [0.25] * 3, [0.0] * 3
    sx, sy = scene.SCAN
    for name, pos, d in (("ring_bottom", (sx, sy, scene.BELT_Z + 0.02), (0, 0, 1)),
                         ("ring_side", (sx, sy + 0.5, scene.BELT_Z + 0.4), (0, -1, 0))):  # fmt: skip
        spec.worldbody.add_light(name=name, pos=pos, dir=d, diffuse=[0.6] * 3, specular=[0] * 3, cutoff=60)


def marks(rgb):
    """Image centroids of the red, green and blue corner marks (print top-left, top-right, bottom-left)."""
    px = rgb.astype(int)
    out = []
    for ch in range(3):
        mask = (px[..., ch] > 50) & (px[..., ch] > 2 * np.delete(px, ch, axis=2).max(axis=2))
        ys, xs = np.nonzero(mask)
        if len(xs) < 20:
            return None
        out.append(np.array([xs.mean(), ys.mean()]))
    return out


def handed(rgb):
    """+1 if the marks read as printed (any rotation), -1 if mirrored, 0 if not visible."""
    c = marks(rgb)
    if c is None:
        return 0
    a, b = c[1] - c[0], c[2] - c[0]  # red->green (print right), red->blue (print down), image y down
    return int(np.sign(a[0] * b[1] - a[1] * b[0]))


def render(m, d, cam, res):
    with mujoco.Renderer(m, res[1], res[0]) as r:
        r.update_scene(d, cam)
        return r.render()


def shoot(scene, size, face, cam, png, side, light=False):
    if cam == "top":  # parcel against the end stop, as the infeed leaves it
        pos = (scene.STOP_X - size[0] / 2 - 0.01, 0.0, scene.BELT_Z + size[2] / 2 + 1e-4)
    else:
        pos = (scene.SCAN[0], scene.SCAN[1], scene.BELT_Z + STANDOFF + size[2] / 2)
    spec = scene.build([scene.Parcel("p", size, 1.0, pos, labels=[scene.Label(face, str(png), (side, side))])])
    if light:
        proposed_lighting(scene, spec)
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
    labs = [scene.Label(f, str(png), (0.16, 0.16)) for f in scene.FACE_FRAMES]
    spec = scene.build([scene.Parcel("cube", (0.3, 0.3, 0.3), 1.0, tuple(centre), labels=labs)])
    for f in scene.FACE_FRAMES:
        u, v, n = scene.face_frame(f).T
        spec.worldbody.add_camera(name=f"face{f}", pos=(centre + n * 0.6).tolist(), xyaxes=[*u, *v], fovy=30)
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    out = {}
    for f in scene.FACE_FRAMES:
        c = marks(render(m, d, f"face{f}", (480, 480)))
        out[f] = bool(c and c[0][0] < c[1][0] - 20 and c[0][1] < c[2][1] - 20)
    return out


def main():
    sys.path.insert(0, str(SIM))
    import scene  # sim/scene.py, read-only

    tmp = OUT / "station"
    tmp.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(5)
    corner = labels.make_label(tmp / "marks.png", None, corner_marks=True)
    faces = six_faces(scene, corner)
    print("six faces upright:", faces)
    rows = []
    for light in (False, True):
        for size, face, cam, fmt, side in CASES:
            orient = handed(shoot(scene, size, face, cam, corner, side, light)[4])
            text = labels.new_id(rng)
            png = labels.make_label(tmp / f"{text}.png", text, fmt)
            rgb, px_per_m, tilt, res, _ = shoot(scene, size, face, cam, png, side, light)
            px = module_m(fmt, side) * px_per_m
            r = decoder.decode(rgb, f"station-{cam}-{fmt}", cam)
            cls = "readable" if px >= READ_PX else "unreadable" if px < NOREAD_PX else "marginal"
            rows.append({"lighting": "proposed" if light else "station", "size": size, "face": face, "camera": cam,
                         "res": res, "fmt": fmt, "side_m": side, "module_px": round(float(px), 2),
                         "tilt": round(tilt, 1), "class": cls, "status": r["status"], "read": r["texts"] == [text],
                         "misread": sorted(set(r["texts"]) - {text}), "handedness": orient,
                         "saturated": round(float((rgb.max(2) >= 255).mean()), 3), "ms": r["ms"]})  # fmt: skip
            print({k: rows[-1][k] for k in ("lighting", "camera", "fmt", "side_m", "module_px", "status", "saturated")})
    (OUT / "station.json").write_text(json.dumps({"six_faces_upright": faces, "rows": rows}, indent=1))
    assert all(faces.values()), "a label face is mirrored or rotated"
    assert all(r["handedness"] == 1 for r in rows), "label mirrored or marks not visible on a station camera"
    assert not any(r["misread"] for r in rows), "misread"


if __name__ == "__main__":
    main()
