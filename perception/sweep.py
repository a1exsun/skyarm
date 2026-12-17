"""Trigger-scan parameter sweep: the SAME label imaged at different working distances, fields of view, in-plane yaw
and out-of-plane tilt. Enlarging the label is a separate case, reported separately.

Usage (repo root): sim/.venv/bin/python -m perception.sweep  -> perception/out/sweep.json and a printed table.
Narrow-bar (module) width in pixels is from geometry: module_m * f_px / distance, times cos(tilt) across the tilt.
The box pivots about the label centre, so the label stays on the optical axis at the stated distance.
"""

import json
import math
import pathlib

import mujoco
import numpy as np
import zxingcpp

from perception import decoder, labels, scene

OUT = pathlib.Path(__file__).resolve().parent / "out"
SIZE = (0.35, 0.25, 0.2)
NOISE = 8  # sensor noise std, 8-bit counts; a noiseless render reads below 1.5 px/module, which no camera does
LABELS = [("code128", 0.07), ("code128", 0.11), ("qr", 0.07), ("code128", 0.035), ("qr", 0.02)]
OPTICS = [(d, 32.0) for d in (0.2, 0.3, 0.4, 0.5, 0.6, 0.8)] + [(0.8, 20.0), (0.8, 12.0)]  # (distance m, fovy)
YAWS, TILTS = (0, 30, 45, 60, 90), (0, 20, 40, 55)


def module_m(fmt, side):
    n = np.array(zxingcpp.create_barcode("SA00000000", labels.FORMATS[fmt]).to_image(scale=1)).shape[1]
    k = max(1, (labels.PX - 48 if fmt == "code128" else labels.PX * 3 // 5) // n)
    return side * k / labels.PX


def shot(png, side, dist, fovy, yaw, tilt, rng):
    q, qy, qt = np.zeros(4), np.zeros(4), np.zeros(4)
    mujoco.mju_axisAngle2Quat(qy, np.array([0, 0, 1.0]), math.radians(yaw))
    mujoco.mju_axisAngle2Quat(qt, np.array([1.0, 0, 0]), math.radians(tilt))
    mujoco.mju_mulQuat(q, qt, qy)
    top = np.array([0, 0, scene.BELT_Z + SIZE[2]])  # label centre, kept fixed
    centre = np.zeros(3)
    mujoco.mju_rotVecQuat(centre, np.array([0, 0, -SIZE[2] / 2]), q)
    cams = {"top": (tuple(top + [0, 0, dist]), (1, 0, 0, 0, 1, 0), fovy)}
    m, d = scene.build(SIZE, [("+z", png, side, (0, 0))], top + centre, q, belt=False, cameras=cams)
    return scene.render(m, d, ["top"], NOISE, rng)["top"]


def main():
    tmp = OUT / "sweep"
    tmp.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(3)
    rows = []
    for fmt, side in LABELS:
        mod = module_m(fmt, side)
        text = labels.new_id(rng)
        png = labels.make_label(tmp / f"{fmt}_{round(side * 1000)}.png", text, fmt)
        for dist, fovy in OPTICS:
            f_px = scene.H / 2 / math.tan(math.radians(fovy) / 2)
            for tilt in TILTS:
                for yaw in YAWS:
                    r = decoder.decode(shot(png, side, dist, fovy, yaw, tilt, rng), "sweep", "top")
                    px = mod * f_px / dist
                    rows.append({"fmt": fmt, "side_mm": round(side * 1000), "module_mm": round(mod * 1000, 2),
                                 "dist_m": dist, "fovy": fovy, "yaw": yaw, "tilt": tilt, "module_px": round(px, 2),
                                 "module_px_tilted": round(px * math.cos(math.radians(tilt)), 2),
                                 "read": r["texts"] == [text], "wrong": sorted(set(r["texts"]) - {text})})  # fmt: skip
    (OUT / "sweep.json").write_text(json.dumps({"res": [scene.W, scene.H], "noise": NOISE, "rows": rows}, indent=0))
    assert not any(r["wrong"] for r in rows), "misread in sweep"
    print(f"{scene.W}x{scene.H}, noise {NOISE}. Y = read at that yaw (deg). px = module width across the bars.")
    for fmt, side in LABELS:
        print(f"\n{fmt} {side * 1000:.0f} mm label, module {module_m(fmt, side) * 1000:.2f} mm")
        for tilt in TILTS:
            for dist, fovy in OPTICS:
                rs = [r for r in rows if (r["fmt"], r["side_mm"], r["dist_m"], r["fovy"], r["tilt"])
                      == (fmt, round(side * 1000), dist, fovy, tilt)]  # fmt: skip
                cells = " ".join(("Y" if r["read"] else ".") + f"{r['yaw']}" for r in rs)
                print(
                    f"  tilt {tilt:2d}  d {dist:.1f} m fovy {fovy:4.1f}  {rs[0]['module_px_tilted']:5.2f} px  {cells}"
                )


if __name__ == "__main__":
    main()
