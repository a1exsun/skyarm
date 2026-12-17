"""Static joint check against the real station model (sim/scene.py, read-only): its add_parcel label mapping and its
own scan cameras, rendered at its offscreen size. No physics stepping, no arms moving: the parcel is placed at the
scan pose that sim/experiments.py uses (standoff 0.40 m) as an initial state. Reported apart from the mini scene.

Usage (repo root): sim/.venv/bin/python -m perception.station_check  -> perception/out/station.json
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
    ((0.35, 0.25, 0.20), "-z", "scan_bottom", "qr", 0.08),
    ((0.35, 0.25, 0.20), "-z", "scan_bottom", "code128", 0.11),
    ((0.22, 0.16, 0.08), "-z", "scan_bottom", "qr", 0.07),
    ((0.30, 0.22, 0.11), "+y", "scan_side", "qr", 0.08),
    ((0.30, 0.22, 0.11), "+y", "scan_side", "code128", 0.11),
]


def handed(rgb):
    """+1 if the red/green/blue corner marks read as printed (any rotation), -1 if mirrored."""
    px = rgb.astype(int)
    c = []
    for ch in range(3):
        mask = (px[..., ch] > 50) & (px[..., ch] > 2 * np.delete(px, ch, axis=2).max(axis=2))
        ys, xs = np.nonzero(mask)
        if len(xs) < 20:
            return 0
        c.append(np.array([xs.mean(), ys.mean()]))
    a, b = c[1] - c[0], c[2] - c[0]  # red->green (print right), red->blue (print down), image y down
    return int(np.sign(a[0] * b[1] - a[1] * b[0]))


def shoot(scene, size, face, cam, png, side):
    pos = (scene.SCAN[0], scene.SCAN[1], scene.BELT_Z + STANDOFF + size[2] / 2)
    p = scene.Parcel("p", size, 1.0, pos, labels=[scene.Label(face, str(png), (side, side))])
    m = scene.build([p]).compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    w, h = m.vis.global_.offwidth, m.vis.global_.offheight
    with mujoco.Renderer(m, h, w) as r:
        r.update_scene(d, cam)
        rgb = r.render()
    g, cid = m.geom("p_label0").id, m.camera(cam).id
    to_cam = d.cam_xpos[cid] - d.geom_xpos[g]
    n = d.geom_xmat[g].reshape(3, 3)[:, 2]  # sim labels are thin boxes whose local z is the face normal
    tilt = np.degrees(np.arccos(n @ to_cam / np.linalg.norm(to_cam)))
    depth = to_cam @ d.cam_xmat[cid].reshape(3, 3)[:, 2]
    f_px = h / 2 / np.tan(np.radians(m.cam_fovy[cid]) / 2)
    return rgb, f_px / depth * np.cos(np.radians(tilt)), float(tilt), (w, h)


def main():
    sys.path.insert(0, str(SIM))
    import scene  # sim/scene.py, read-only

    tmp = OUT / "station"
    tmp.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(5)
    marks = labels.make_label(tmp / "marks.png", None, corner_marks=True)
    rows = []
    for size, face, cam, fmt, side in CASES:
        orient = handed(shoot(scene, size, face, cam, marks, side)[0])
        text = labels.new_id(rng)
        rgb, px_per_m, tilt, res = shoot(
            scene, size, face, cam, labels.make_label(tmp / f"{text}.png", text, fmt), side
        )
        px = module_m(fmt, side) * px_per_m
        r = decoder.decode(rgb, f"station-{cam}-{fmt}", cam)
        cls = "readable" if px >= READ_PX else "unreadable" if px < NOREAD_PX else "marginal"
        rows.append({"size": size, "face": face, "camera": cam, "res": res, "fmt": fmt, "side_m": side,
                     "module_px": round(float(px), 2), "tilt": round(tilt, 1), "class": cls, "status": r["status"],
                     "read": r["texts"] == [text], "misread": sorted(set(r["texts"]) - {text}),
                     "handedness": orient, "ms": r["ms"]})  # fmt: skip
        print(rows[-1])
    (OUT / "station.json").write_text(json.dumps(rows, indent=1))
    assert all(r["handedness"] == 1 for r in rows), "label mirrored or marks not visible on a station camera"
    assert not any(r["misread"] for r in rows), "misread"


if __name__ == "__main__":
    main()
