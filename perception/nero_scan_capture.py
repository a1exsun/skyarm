"""Static native captures from a pinned NERO fixture. No stepping or decoder."""

import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as m
import numpy as np
from PIL import Image

from perception.nero_print import mount
from sim import nero

OUT = Path("perception/out/nero_scan")
LAYOUTS = (
    ((0, "+z", 0),),
    ((1, "+z", 0),),
    ((2, "+z", 0),),
    ((0, "-z", 0),),
    ((0, "+z", -0.036), (1, "+z", 0.036)),
    ((3, "+z", 0),),
)


def fixture():
    xml = Path("sim/out/nero_press/b7_mu052/scene.xml").read_bytes()
    if hashlib.sha256(xml).hexdigest() != "d0e1a8e5924ab5ddccce7f17cd9c04e208979906233af8416363abaac9dab3cb":
        raise ValueError("changed source")
    root = ET.fromstring(xml)
    for camera, x, fovy in (("feed_top", 0, 45), ("scan_top", 0.3, 4.75)):
        ET.SubElement(root.find("worldbody"), "camera", name=camera, pos=f"{x} 0 1.4", fovy=str(fovy))
    return ET.tostring(root, encoding="unicode")


def scene(xml, layout):
    spec = nero.build(xml)
    mount(spec, spec.body("feed_000"), [0.175, 0.125, 0.1], layout)
    model = spec.compile()
    data = m.MjData(model)
    m.mj_forward(model, data)
    return model, data


def check(base, printed, count):
    model, state = base
    other, data = printed
    if other.ngeom != model.ngeom + count or other.geom("feed_belt").rgba[3] != 1:
        raise ValueError("changed geometry or belt")
    keep = ~np.array(["_paper_" in other.geom(i).name for i in range(other.ngeom)])
    if keep.sum() != model.ngeom or other.geom_contype[~keep].any() or other.geom_conaffinity[~keep].any():
        raise ValueError("colliding paper")
    for key in dir(model):
        if key.startswith(("body_", "actuator_", "dof_", "jnt_", "geom_")) and key not in {
            "body_geomnum",
            "body_geomadr",
            "body_bvhadr",
            "body_bvhnum",
            "geom_dataid",
        }:
            original = getattr(model, key)
            if isinstance(original, np.ndarray):
                current = getattr(other, key)
                np.testing.assert_array_equal(original, current[keep] if key.startswith("geom_") else current)
    for field in ("qpos", "qvel", "qacc", "qfrc_bias", "qfrc_constraint", "qM", "actuator_force"):
        np.testing.assert_array_equal(getattr(state, field), getattr(data, field))


def main():
    public = OUT / "public"
    public.mkdir(parents=True)
    xml = fixture()
    base = scene(xml, ())
    records = []
    for i, layout in enumerate(LAYOUTS):
        current = scene(xml, layout)
        check(base, current, len(layout))
        model, data = current
        with m.Renderer(model, 800, 1280) as renderer:
            for shot, camera in enumerate(("feed_top", "scan_top"), 1):
                renderer.update_scene(data, camera=camera)
                rgb = renderer.render()
                path = public / f"{i:02}.png" if shot == 2 else OUT / f"feed_{i:02}.png"
                Image.fromarray(rgb).save(path)
                records.append(
                    dict(
                        camera=camera,
                        shot=shot,
                        t=data.time,
                        geometry_t=data.time,
                        fovy=float(model.camera(camera).fovy[0]),
                        sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                    )
                )
    (OUT / "frames.json").write_text(json.dumps(records, indent=2))


if __name__ == "__main__":
    main()
