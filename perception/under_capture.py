"""Pinned controls from initial state. Emit anonymous native bottom-camera frames."""

import hashlib
import json
from pathlib import Path

import mujoco as m
import numpy as np
from PIL import Image

from perception import nero_print
from perception import under_optics as lens
from sim import nero

ROOT = Path("sim/out/nero_press/b7_mu052")
OUT = Path("perception/out/under_scan")
XML = "d0e1a8e5924ab5ddccce7f17cd9c04e208979906233af8416363abaac9dab3cb"
TRACE = "7a8e9f05fb53294e19b7aaee3630db9cddc1b3f0c3678dc3692251600b78735d"
LAYOUTS = ((0, "-z", 0), (2, "-z", 0), (2, "-z", 1), (3, "-z", 0), (0, "+z", 0))


def build(xml, layout):
    spec = nero.build(xml)
    spec.visual.global_.offwidth = lens.W
    spec.visual.global_.offheight = lens.H
    spec.visual.quality.offsamples = 0
    spec.worldbody.add_camera(
        name="under",
        pos=lens.EYE,
        xyaxes=lens.CAM[:2].ravel(),
        fovy=float(np.degrees(2 * np.arctan(lens.H / (2 * lens.F)))),
    )
    index, face, turn = layout
    nero_print.mount(spec, spec.body("feed_000"), [0.175, 0.125, 0.1], [(index, face, 0.0)])
    if turn:
        spec.mesh("feed_000_paper_0").usertexcoord = [0, 1, 0, 0, 1, 0, 1, 1]
    model = spec.compile()
    if model.geom("feed_belt").rgba[3] != 1 or model.ngeom != 51:
        raise ValueError("unexpected station")
    paper = model.geom("feed_000_paper_0")
    if paper.contype[0] or paper.conaffinity[0]:
        raise ValueError("physical label")
    return model


def integrate(model, z, path):
    d = m.MjData(model)
    minimum = float("inf")
    box = model.body("feed_000").id
    arms = (model.geom_bodyid != box) & (model.geom_bodyid != 0)
    moving = model.geom_bodyid != 0
    for k in range(15250):
        for field in ("qpos", "qvel", "time"):
            if not np.array_equal(getattr(d, field), z["t" if field == "time" else field][k]):
                raise ValueError(f"trajectory mismatch {k} {field}")
        d.ctrl[:] = z["ctrl"][k]
        m.mj_step(model, d)
        for field in ("qfrc_constraint", "actuator_force"):
            if not np.array_equal(getattr(d, field), z[field][k]):
                raise ValueError(f"force mismatch {k} {field}")
        lo, hi = lens.bounds(d.geom_xpos, d.geom_xmat.reshape(-1, 3, 3), model.geom_aabb)
        minimum = min(minimum, lens.gap(lo[moving], hi[moving], lens.SUPPORT))
        if k == 8750:
            report = lens.projection(d.xpos[box], d.xmat[box].reshape(3, 3), lo[arms], hi[arms])
            np.testing.assert_allclose(d.cam_xpos[0], lens.EYE, atol=1e-10)
            np.testing.assert_allclose(d.cam_xmat[0].reshape(3, 3).T, lens.CAM * [[1], [1], [-1]], atol=1e-10)
            with m.Renderer(model, lens.H, lens.W) as renderer:
                renderer.update_scene(d, camera="under")
                Image.fromarray(renderer.render()).save(path)
    for field in ("qpos", "qvel"):
        np.testing.assert_array_equal(getattr(d, field), z["final_" + field])
    if d.warning.number.any() or d.time != z["final_t"]:
        raise ValueError("warning or clock mismatch")
    return dict(
        steps=15250,
        exposure=8750,
        sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        support_gap_mm=minimum * 1000,
        **report,
    )


def main():
    xml = nero.pinned((ROOT / "scene.xml").absolute(), XML).read_text()
    trace = nero.pinned((ROOT / "trace.npz").absolute(), TRACE)
    with np.load(trace, allow_pickle=False) as a:
        z = {
            k: a[k]
            for k in (
                "ctrl",
                "qpos",
                "qvel",
                "qfrc_constraint",
                "actuator_force",
                "t",
                "final_t",
                "final_qpos",
                "final_qvel",
            )
        }
    public = OUT / "public"
    public.mkdir(parents=True)
    with (OUT / "checks.jsonl").open("x") as log:
        for i, layout in enumerate(LAYOUTS):
            report = integrate(build(xml, layout), z, public / f"{i:02}.png")
            print(json.dumps(report, allow_nan=False), file=log, flush=True)


if __name__ == "__main__":
    main()
