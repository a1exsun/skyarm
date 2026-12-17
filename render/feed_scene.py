"""Blender stills from mixed-feed recordings only. No simulator or frame interpolation."""

import argparse
import json
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
import feed  # noqa: E402
import scene as sc  # noqa: E402


def material(name):
    if name == "belt":
        return sc.mat_belt(name)
    if name == "floor":
        return sc.mat_paint(name, (0.16, 0.17, 0.18), 0.7)
    if name.startswith("rail_"):
        return sc.mat_paint(name, (0.55, 0.35, 0.03), 0.4, metal=0.4)
    if name == "plate":
        return sc.mat_paint(name, (0.34, 0.39, 0.42), 0.27, metal=0.8, bevel=0.0007)
    if name in ("box", "large", "upright", "cargo"):
        return sc.mat_cardboard(name)
    n = sc.Nodes(name)
    tex = n.coord("UV" if name == "skin" else "Object")
    color = {"skin": (0.035, 0.23, 0.32), "letter": (0.79, 0.69, 0.49), "drum": (0.37, 0.205, 0.081)}[name]
    b = n.bsdf(color, 0.33 if name == "skin" else 0.59, coat=0.14 if name == "skin" else 0)
    grain = n.noise(tex, 165, 4)
    base = n.ramp(grain, tuple(x * 0.68 for x in color), tuple(x * 1.19 for x in color))
    if name == "skin":
        xyz = n.new("ShaderNodeSeparateXYZ")
        n.t.links.new(tex, xyz.inputs[0])
        diagonal = n.math("ADD", xyz.outputs["X"], n.math("MULTIPLY", xyz.outputs["Y"], 0.6))
        line = n.math("LESS_THAN", n.math("FLOORED_MODULO", diagonal, 0.045), 0.002)
        ink = n.new("ShaderNodeMixRGB")
        n.t.links.new(line, ink.inputs[0])
        n.t.links.new(base, ink.inputs[1])
        ink.inputs[2].default_value = (0.18, 0.51, 0.58, 1)
        base = ink.outputs[0]
    if name == "drum":
        # Printed registration stripe follows the drum's own material coordinates.
        xyz = n.new("ShaderNodeSeparateXYZ")
        n.t.links.new(tex, xyz.inputs[0])
        stripe = n.math("GREATER_THAN", xyz.outputs["X"], 0.0288)
        mix = n.new("ShaderNodeMixRGB")
        n.t.links.new(stripe, mix.inputs[0])
        n.t.links.new(base, mix.inputs[1])
        mix.inputs[2].default_value = (0.06, 0.08, 0.09, 1)
        base = mix.outputs[0]
    n.t.links.new(base, b.inputs["Base Color"])
    n.bump(grain, 0.09, 0.00023, b)
    return n.finish(b)


def add(scene, name, mesh):
    obj = bpy.data.objects.new(name, mesh)
    scene.collection.objects.link(obj)
    obj.rotation_mode = "QUATERNION"
    return obj


def frame_objects(scene, r, i):
    for name, (_, shape, size, _) in r.geoms.items():
        geom = sc.box(*size) if shape == "box" else sc.cylinder(*size, n=128)
        mesh = sc.new_mesh(name, *geom, smooth=shape == "cylinder")
        obj = add(scene, name, mesh)
        obj.location, obj.rotation_quaternion = r.pose(i, name)
        mat = material(name)
        mesh.materials.append(mat)
        if name == "belt":
            mat.node_tree.nodes[mat["shift_node"]].inputs[1].default_value = (-float(r.travel[i]), 0, 0)
    mesh = sc.new_mesh("skin", r.z["nodes"][i], r.faces)
    feed.check(np.array_equal(np.array([p.vertices[:] for p in mesh.polygons]), r.faces), "skin topology")
    uv = mesh.uv_layers.new(name="rest")
    uv.data.foreach_set("uv", r.uv.astype(np.float32).ravel())
    mesh.materials.append(material("skin"))
    add(scene, "skin", mesh)
    got = np.array([v.co[:] for v in mesh.vertices])
    feed.check(np.max(abs(got - r.z["nodes"][i])) < 1e-6, "skin drift")


def view(scene, r, i, shot):
    pts = r.z["nodes"][i]
    if shot == "press":
        aim, eye, width = (0, 0, 0.049), (0.25, -1, 0.105), 0.395
    elif shot == "bag":
        aim, eye, width = pts.mean(0), (0.2, -1, 0.59), 0.61
    elif shot == "drum":
        aim, eye, width = r.pose(i, "drum")[0], (0.38, 1, 0.86), 0.83
    elif shot == "side":
        aim, eye, width = r.pose(i, "letter")[0], (0, -1, 0), 0.68
    else:
        centers = np.array([r.pose(i, k)[0] for k in r.geoms if r.geoms[k][0] != 0])
        aim = ((centers[:, 0].min() + centers[:, 0].max()) / 2, 0, 0.065)
        eye, width = (0.06, -1, 1.03), max(2.36, np.ptp(centers[:, 0]) + 0.76)
    target = Vector(aim)
    cam = add(scene, "camera", bpy.data.cameras.new("lens"))
    cam.location = target + Vector(eye) * 3
    cam.rotation_quaternion = (-Vector(eye)).to_track_quat("-Z", "Y")
    cam.data.type = "ORTHO"
    cam.data.ortho_scale = width
    scene.camera = cam
    scene.world = bpy.data.worlds.new("ambient")
    scene.world.color = (0.060, 0.075, 0.10)
    for name, offset, size, watts, tint in [
        ("window", (-0.85, -0.53, 1.68), 1.32, 120, (1, 0.935, 0.81)),
        ("sky", (0.62, 1.23, 1.32), 1.8, 75, (0.75, 0.88, 1)),
        ("bounce", (1.35, -1, 0.45), 1.15, 28, (1, 0.96, 0.88)),
    ]:
        light = add(scene, name, bpy.data.lights.new(name, "AREA"))
        light.location = target + Vector(offset)
        light.rotation_quaternion = (-Vector(offset)).to_track_quat("-Z", "Y")
        light.data.energy, light.data.size, light.data.color = watts, size, tint
    return {"eye": list(cam.location), "target": list(target), "width_m": float(width)}


def compose(scene, path, lines):
    ed = scene.sequence_editor_create()
    ed.strips.new_image("source", str(path), 1, 1, fit_method="ORIGINAL")
    font = bpy.data.fonts.load(
        str(Path(bpy.utils.system_resource("DATAFILES", path="fonts")) / "Noto Sans CJK Regular.woff2")
    )
    for ch, (line, x, y, side, size) in enumerate(lines, 2):
        text = ed.strips.new_effect(name=str(ch), type="TEXT", channel=ch, frame_start=1, length=1)
        text.text, text.font, text.font_size = line, font, size
        text.anchor_x, text.alignment_x, text.anchor_y = side, side, "CENTER"
        text.location = (x, y)
        text.use_box, text.box_margin, text.box_roundness = True, 0.005, 0.3
        text.box_color, text.blend_type = (0.012, 0.024, 0.035, 0.83), "ALPHA_OVER"
    scene.frame_set(1)
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"
    scene.render.use_sequencer = True
    scene.render.image_settings.file_format = "JPEG"
    scene.render.image_settings.quality = 96
    scene.render.filepath = str(path.with_suffix(".jpg"))
    bpy.ops.render.render(write_still=True)


def still(r, t, shot, out, stem, samples):
    frame = r.frame(t)
    i = frame["frame"]
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    sc.setup_render(scene, "full", "CYCLES", "METAL", samples, 2, 0)
    scene.render.resolution_x, scene.render.resolution_y, scene.render.resolution_percentage = 1440, 810, 100
    frame_objects(scene, r, i)
    frame["camera"] = view(scene, r, i, shot)
    path = out / (stem + ".png")
    scene.render.image_settings.file_format = "PNG"
    scene.render.filepath = str(path)
    bpy.ops.render.render(write_still=True)
    if shot == "press":
        title = ("刚壳" if r.rigid else "软皮") + f"  /  板面瞬时合力 {frame['normal_N']:.2f} N"
        detail = f"持压均值 {r.metrics['mean_N']:.3f} N"
    elif shot == "drum":
        title = f"裸筒  /  累计滚转 {frame['roll_rad']:.2f} rad"
        detail = f"端部外伸 {frame['overhang_mm']:.2f} mm"
    elif shot == "bag":
        title = "软袋  /  随动纹理"
        detail = f"节点形变 RMS {frame['rms_mm']:.2f} mm"
    else:
        title = "混合进料" if shot == "queue" else "负 Y 侧视"
        detail = "负 Y 射线 · 小箱遮挡薄封中心" if frame["letter_center_blocked"] else "负 Y 射线 · 小箱未挡薄封中心"
    lines = [
        ("数值试验  /  离线重建  ·  材料未实测标定", 0.022, 0.945, "LEFT", 22),
        (f"{r.case}  ·  {frame['t']:.4f} s", 0.978, 0.945, "RIGHT", 19),
        (title, 0.022, 0.057, "LEFT", 24),
        (detail, 0.978, 0.057, "RIGHT", 22),
    ]
    compose(scene, path, lines)
    return dict(frame=frame, shot=shot, file=stem + ".jpg", labels=[x[0] for x in lines])


def main(argv):
    p = argparse.ArgumentParser()
    p.add_argument("tag")
    p.add_argument("case")
    p.add_argument("frames", nargs="+", help="queue:0.02 side:0.02 drum:0.631 bag:0.4 press:1.05")
    p.add_argument("--samples", type=int, default=12)
    a = p.parse_args(argv)
    r = feed.read(a.case)
    out = feed.output(a.tag)
    log = dict(
        case=r.case,
        hashes=r.hashes,
        status=r.status,
        dt=r.dt,
        radius_m=r.radius,
        metrics=r.metrics,
        samples=a.samples,
        blender=bpy.app.version_string,
        images=[],
    )
    for j, spec in enumerate(a.frames):
        shot, t = spec.split(":")
        feed.check(
            shot in ("queue", "side", "bag", "drum", "press") and (shot == "press") == ("plate" in r.geoms), "view"
        )
        log["images"].append(still(r, float(t), shot, out, f"{j:02d}_{shot}", a.samples))
    with (out / "index.json").open("x", encoding="utf-8") as f:
        json.dump(log, f, indent=1, allow_nan=False, ensure_ascii=False)


if __name__ == "__main__":
    main(sys.argv[sys.argv.index("--") + 1 :])
