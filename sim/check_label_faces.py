"""Six-face label orientation check (renders; run on the PC, not on the shared Mac).

A 0.30 m cube gets a corner-marked label on every face (perception/labels.make_label(corner_marks=True): red at the
printed top-left, green top-right, blue bottom-left). For each face a camera looks along -n with image-up = +v, the
agreed face frame of scene.FACE_FRAMES. The check passes when, in every image, red is left of green and above blue,
so no face is mirrored or rotated. A QR that still decodes is not accepted as proof (mirrored QR codes can decode).

Usage: .venv/bin/python check_label_faces.py    -> out/label_faces/*.png, exit 1 on any wrong face
"""

import json
import pathlib
import sys

import mujoco
import numpy as np
import scene
from PIL import Image

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE / "out" / "label_faces"
sys.path.insert(0, str(HERE.parent / "perception"))


def _marks(img: np.ndarray) -> dict:
    """Centroid of each corner mark. Side faces are darker than the top (directional light from above), so the test
    is channel dominance rather than brightness; dark green measures 38 on five faces."""
    x = img.astype(int)
    c = {}
    for k, (ch, o) in {"red": (0, (1, 2)), "green": (1, (0, 2)), "blue": (2, (0, 1))}.items():
        mask = (x[..., ch] > 25) & (x[..., o[0]] < 0.3 * x[..., ch]) & (x[..., o[1]] < 0.3 * x[..., ch])
        ys, xs = np.nonzero(mask)
        c[k] = (round(float(xs.mean())), round(float(ys.mean()))) if len(xs) > 50 else None
    return c


def _render(png: pathlib.Path, tag: str) -> dict:
    centre = np.array([1.6, 1.6, 1.0])  # free space away from the cell
    p = scene.Parcel(
        "cube", (0.3, 0.3, 0.3), 1.0, tuple(centre),
        labels=[scene.Label(f, str(png), (0.16, 0.16)) for f in scene.FACE_FRAMES],
    )  # fmt: skip
    spec = scene.build([p])
    for f in scene.FACE_FRAMES:
        R = scene.face_frame(f)
        u, v, n = R[:, 0], R[:, 1], R[:, 2]
        spec.worldbody.add_camera(name=f"face{f}", pos=(centre + n * 0.6).tolist(), fovy=30,
                                  quat=scene._quat(np.column_stack([u, v, n])))  # fmt: skip
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)  # no stepping: the cube is rendered at its build pose
    out = {}
    with mujoco.Renderer(m, 480, 480) as r:
        for f in scene.FACE_FRAMES:
            r.update_scene(d, f"face{f}")
            img = r.render()
            Image.fromarray(img).save(OUT / f"{tag}_face{f.replace('+', 'p').replace('-', 'm')}.png")
            # raw colours at the expected mark centres (label spans pixels 100..379 at this distance)
            raw = {k: img[yx].tolist() for k, yx in {"tl": (100, 100), "tr": (100, 379), "bl": (379, 100)}.items()}
            out[f] = {"marks": _marks(img), "raw_rgb": raw}
    return out


def main() -> int:
    import labels

    OUT.mkdir(parents=True, exist_ok=True)
    marked = _render(labels.make_label(OUT / "corner_marks.png", "SA00000000", "qr", corner_marks=True), "marked")
    blank = _render(labels.make_label(OUT / "blank.png", None, "qr"), "blank")  # no marks: must find none
    bad = []
    for f, r in marked.items():
        c = r["marks"]
        ok = all(c.values()) and c["red"][0] < c["green"][0] and c["red"][1] < c["blue"][1]
        image = Image.open(OUT / f"marked_face{f.replace('+', 'p').replace('-', 'm')}.png")
        flip = _marks(np.asarray(image)[:, ::-1])
        mirrored = all(flip.values()) and flip["red"][0] > flip["green"][0]
        empty = not any(blank[f]["marks"].values())
        print(
            f,
            "ok" if ok and empty and mirrored else "WRONG",
            c,
            "mirror rejected" if mirrored else "",
            "blank clean" if empty else "",
        )
        if not (ok and empty and mirrored):
            bad.append(f)
    (OUT / "result.json").write_text(json.dumps({"marked": marked, "blank": blank, "bad": bad}, indent=1))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
