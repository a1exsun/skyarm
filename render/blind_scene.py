"""Blender: replay the sealed J02 blind-set trajectories offline. No simulation, poses come from the archive traces.

Blender -b --factory-startup --python render/blind_scene.py -- PLAN ITEM RES SAMPLES
writes render/out/blind_j02_item_NN
"""

import hashlib
import io
import json
import sys
from pathlib import Path

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import feed  # noqa: E402
import nero_raw as nr  # noqa: E402
import nero_scene as ns  # noqa: E402
import scene as sc  # noqa: E402


def poses(trial, report, steps):
    """Body poses and belt travel at each requested step, read block by block from the sealed trace."""
    blocks = report["blocks"]
    nr.check(blocks[0][0] == 0 and blocks[-1][1] == report["steps"], "trace span")
    nr.check(all(a[1] == b[0] for a, b in zip(blocks, blocks[1:], strict=False)), "trace gaps")
    travel = np.zeros(6)
    out = {}
    want = sorted(set(steps))
    for start, end, name in blocks:
        raw = nr.read(trial / name, report["sha256"][name])
        with np.load(io.BytesIO(raw), allow_pickle=False) as z:
            t, xpos, xquat = z["t"], z["xpos"], z["xquat"]
            speeds = np.column_stack((z["feed"], z["speed"]))
        nr.check(len(t) == end - start and np.max(abs(t - np.arange(start, end) * 0.002)) < 1e-6, "trace clock")
        before = travel + np.cumsum(speeds * 0.002, axis=0) - speeds * 0.002
        for k in want:
            if start <= k < end:
                pose = np.tile(np.eye(4), (len(xpos[0]), 1, 1))
                pose[:, :3, 3] = xpos[k - start]
                pose[:, :3, :3] = nr.rot(xquat[k - start])
                out[k] = pose, before[k - start]
        travel = travel + speeds.sum(0) * 0.002
    nr.check(set(out) == set(want), "missing steps")
    return out


def paper(scene, parts, spec):
    for h, p in enumerate(spec):
        v = np.array(p["vertices"])
        mesh = sc.new_mesh(f"paper_{h}", v, [(0, 3, 2), (0, 2, 1)])
        uv = mesh.uv_layers.new(name="UVMap")
        for loop in mesh.loops:
            uv.data[loop.index].uv = ((0, 1), (1, 1), (1, 0), (0, 0))[loop.vertex_index]
        file = nr.ROOT / p["image"]
        nr.read(file, p["sha256"])
        image = bpy.data.images.load(str(file))
        nr.check(tuple(image.size) == (512, 512), "paper pixels")
        mesh.materials.append(sc.mat_label(mesh.name, image))
        parts.append((ns.mount(scene, mesh.name, mesh), 2, v))


def main(plan_file, item, res, samples):
    plan = json.loads(Path(plan_file).read_text())
    it = plan["items"][item - 1]
    nr.check(it["item"] == item, "item")
    trial = nr.ROOT / it["trial"]
    report = json.loads(nr.read(trial / "report.json", it["report_sha256"]))
    m = dict(np.load(io.BytesIO(nr.read(trial / "model.npz", report["sha256"]["model.npz"])), allow_pickle=False))
    meshes, visuals, error = nr.stock_meshes(m, "127e4032d2743a9cae5b79f5de3b3f25ff024d5eaa429e086d38b2ae4670b979")
    boxes = report["geoms"][:15]
    lanes = [0, *report["receivers"]]
    states = poses(trial, report, it["steps"])
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    sc.setup_render(scene, "full", "CYCLES", "METAL", samples, 2, 0)
    scene.render.resolution_x, scene.render.resolution_y = 1600, 900
    scene.render.resolution_percentage = res
    parts = ns.build(scene, m, meshes, visuals, boxes, dict.fromkeys(lanes, 0.0), tape=False)
    paper(scene, parts, it["papers"])
    ns.studio(scene, "overview", (0, 0, 0))
    camera = ns.set_view(scene, plan["view"])
    out = feed.output(f"blind_j02_item_{item:02d}")
    log = dict(item=item, report=it["report_sha256"], bounds_max_m=error, camera=camera, images=[])
    for k in it["steps"]:
        pose, travel = states[k]
        for g, d in zip(lanes, travel, strict=True):
            mat = scene.objects[boxes[g]].data.materials[0]
            mat.node_tree.nodes[mat["travel"]].inputs[1].default_value = (-float(d), 0, 0)
        world = ns.place(parts, pose)
        path = out / f"{k:06d}.png"
        scene.render.image_settings.file_format = "PNG"
        scene.render.filepath = str(path)
        bpy.ops.render.render(write_still=True)
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        log["images"].append(dict(step=k, world_error_m=world, sha256=digest, rack_y=float(pose[1, 1, 3])))
    with (out / "index.json").open("x", encoding="utf-8") as f:
        json.dump(log, f)


if __name__ == "__main__":
    a = sys.argv[sys.argv.index("--") + 1 :]
    main(a[0], int(a[1]), int(a[2]), int(a[3]))
