"""Three offline NERO development views, using only frozen geometry and recorded states."""

import json
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
import feed  # noqa: E402
import feed_scene  # noqa: E402
import nero_raw as nr  # noqa: E402
import scene as sc  # noqa: E402


def mount(scene, name, data):
    obj = bpy.data.objects.new(name, data)
    scene.collection.objects.link(obj)
    return obj


def build(scene, m, meshes, visuals):
    parts = []
    cache = {}
    for g, key in {0: "belt", 1: "parcel", **visuals}.items():
        if key not in cache:
            if g < 2:
                v, f = sc.box(*m["geom_size"][g])
                v = v @ nr.rot(m["geom_quat"][g]).T + m["geom_pos"][g]
                mat = sc.mat_cardboard(key, tape=False) if g else feed_scene.studio_material("belt", None)
            else:
                v, f, color = meshes[key]
                rgb = {
                    "nero_black": (0.016, 0.018, 0.021),
                    "nero_gray": (0.52, 0.54, 0.57),
                    "gripper_gray": (0.12, 0.13, 0.15),
                }[color]
                mat = sc.mat_paint(key, rgb, 0.31, metal=0.42, coat=0.19)
            # Stock links 2 and 4 contain coincident triangles. Keep their original indices.
            mesh = bpy.data.meshes.new(key)
            mesh.from_pydata(v.tolist(), [], np.asarray(f).tolist())
            if g >= 2:
                mesh.shade_smooth()
                mesh.set_sharp_from_angle(angle=0.610865)
            loops = np.empty(len(mesh.loops), np.int32)
            mesh.loops.foreach_get("vertex_index", loops)
            nr.check(np.array_equal(loops, np.asarray(f).ravel()), "face order")
            nr.check(len(mesh.vertices) == len(v) and len(mesh.polygons) == len(f), "mesh changed")
            mesh.materials.append(mat)
            cache[key] = mesh, v
        mesh, v = cache[key]
        obj = mount(scene, key, mesh)
        parts.append((obj, m["geom_bodyid"][g], v))
    return parts


def place(parts, poses):
    for obj, b, _ in parts:
        obj.matrix_world = Matrix(poses[b].tolist())
    bpy.context.view_layer.update()
    error = 0.0
    for obj, b, v in parts:
        local = np.empty(len(v) * 3, np.float32)
        obj.data.vertices.foreach_get("co", local)
        mat = np.array(obj.matrix_world)
        got = local.reshape(-1, 3) @ mat[:3, :3].T + mat[:3, 3]
        want = v @ poses[b, :3, :3].T + poses[b, :3, 3]
        error = max(error, float(np.max(abs(want - got))))
    nr.check(error < 2e-6, "world mesh")
    return error


def studio(scene, shot):
    target, eye, width = {
        "wide": ((0, 0, 0.47), (1, -0.54, 0.36), 2.66),
        "lift": ((0, 0, 0.116), (0.51, -1, 0.126), 0.54),
        "tips": ((0, 0, 0.109), (-0.35, -1, 0.25), 0.225),
    }[shot]
    cam = mount(scene, "view", bpy.data.cameras.new("ortho"))
    cam.location = Vector(target) + Vector(eye) * 3
    cam.rotation_euler = (-Vector(eye)).to_track_quat("-Z", "Y").to_euler()
    cam.data.type = "ORTHO"
    cam.data.ortho_scale = width
    scene.camera = cam
    scene.world = bpy.data.worlds.new("ambient")
    scene.world.color = (0.19, 0.23, 0.28)
    for name, p, size, power, color in [
        ("window", (1, -1.5, 2), 1.55, 190, (1, 0.93, 0.83)),
        ("sky", (-1, 0.65, 1.65), 1.1, 165, (0.77, 0.88, 1)),
        ("card", (-0.9, -0.9, 0.56), 0.8, 42, (1, 0.96, 0.91)),
    ]:
        lamp = mount(scene, name, bpy.data.lights.new(name, "AREA"))
        lamp.location = p
        lamp.rotation_euler = (Vector(target) - Vector(p)).to_track_quat("-Z", "Y").to_euler()
        lamp.data.energy, lamp.data.size, lamp.data.color = power, size, color
    return dict(target=target, eye=list(cam.location), width=width)


def main(tag, shots):
    nr.check(shots and set(shots) <= nr.SHOTS.keys() and len(set(shots)) == len(shots), "shot list")
    poses, z, m, meshes, visuals, log = nr.load_run()
    out = feed.output(tag)
    log["images"] = []
    for stem in shots:
        i = nr.SHOTS[stem]
        bpy.ops.wm.read_factory_settings(use_empty=True)
        scene = bpy.context.scene
        sc.setup_render(scene, "full", "CYCLES", "METAL", 24, 2, 0)
        scene.render.resolution_x, scene.render.resolution_y, scene.render.resolution_percentage = 1920, 1080, 100
        parts = build(scene, m, meshes, visuals)
        error = place(parts, poses[i])
        camera = studio(scene, stem)
        path = out / (stem + ".png")
        scene.render.image_settings.file_format = "PNG"
        scene.render.filepath = str(path)
        bpy.ops.render.render(write_still=True)
        lines = [
            ("NERO   /   离线开发仿真 · 整带小件补测", 0.022, 0.95, "LEFT", 26),
            (f"左臂夹持   ·   仿真 {z['t'][i]:.3f} s", 0.978, 0.95, "RIGHT", 25),
            ("180 g   ·   稳持期间仍有滑移", 0.022, 0.05, "LEFT", 23),
        ]
        feed_scene.compose(scene, path, lines)
        hits = z["contact_step"] == i
        log["images"].append(
            dict(
                shot=stem,
                step=i,
                t=float(z["t"][i]),
                camera=camera,
                world_error_m=error,
                bodies=poses[i].tolist(),
                pairs=z["contact_geom"][hits].tolist(),
                contacts=z["contact_pos"][hits].tolist(),
            )
        )
    with (out / "index.json").open("x", encoding="utf-8") as f:
        json.dump(log, f, indent=1, allow_nan=False)


if __name__ == "__main__":
    args = sys.argv[sys.argv.index("--") + 1 :]
    main(args[0], args[1:])
