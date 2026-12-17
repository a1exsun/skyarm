"""Offline NERO development views, using only frozen geometry and recorded states."""

import hashlib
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


def conveyor(name, travel, muted_q=False):
    n = sc.Nodes(name)
    offset = n.new("ShaderNodeVectorMath", operation="ADD")
    n.t.links.new(n.coord(), offset.inputs[0])
    offset.inputs[1].default_value = (-float(travel), 0, 0)
    coords = offset.outputs[0]
    dye = (0.041, 0.075, 0.104) if name == "feed_belt" else (0.048, 0.174, 0.156)
    if name.startswith("receive_") and name != "receive_C":
        dye = sc.LANES[name[-1]]
    if muted_q and name == "receive_Q":
        dye = nr.Q_DYE
    rubber = n.bsdf(dye, 0.63, coat=0.045)
    grain = n.noise(coords, 175, 3)
    n.t.links.new(
        n.ramp(grain, tuple(v * 0.68 for v in dye), tuple(v * 1.35 for v in dye)), rubber.inputs["Base Color"]
    )
    n.bump(grain, 0.09, 0.00024, rubber)
    mat = n.finish(rubber)
    mat["travel"] = offset.name
    return mat


def build(scene, m, meshes, visuals, boxes, travel, tape=True, muted_q=False):
    parts = []
    cache = {}
    for g, key in {**dict(enumerate(boxes)), **visuals}.items():
        if key not in cache:
            if g not in visuals:
                drum = key == "feed_000" and m["geom_type"][g] == 5
                if drum:
                    v, f = sc.outward(*nr.silhouette(5, m["geom_size"][g]))
                else:
                    v, f = sc.box(*m["geom_size"][g])
                v = v @ nr.rot(m["geom_quat"][g]).T + m["geom_pos"][g]
                if isinstance(travel, dict) and g in travel:
                    mat = conveyor(key, travel[g], muted_q)
                elif key == "crossbeam" or key.startswith("reflect_"):
                    mat = sc.mat_paint(
                        key, (0.21, 0.27, 0.32) if key == "crossbeam" else (0.78, 0.60, 0.23), 0.34, metal=0.55
                    )
                elif key in ("feed_belt", "receive_C"):
                    mat = conveyor(key, travel if key == "receive_C" else 0)
                elif key.startswith("post"):
                    mat = sc.mat_paint(key, (0.15, 0.19, 0.235), 0.34, metal=0.65, coat=0.14)
                elif drum:
                    mat = sc.mat_paint(key, (0.31, 0.17, 0.07), 0.82, metal=0)
                elif key == "feed_000":
                    mat = sc.mat_cardboard(key, tape=tape)
                else:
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
            if g in visuals:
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
        obj.rotation_mode = "QUATERNION"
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
    nr.check(error < 2e-6, f"world mesh {error}")
    return error


def studio(scene, shot, center):
    target, eye, width = {
        "overview": ((0.02, 0, -0.06), (1.2, -0.40, 0.72), 3.12),
        "raise": (center, (-0.58, -1, 0.33), 1.23),
        "cross": (center, (0.36, -1, 1.65), 2.49),
        "place": (center, (0.69, -1, 0.59), 2.10),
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
    if shot in nr.TRANSFER_SHOTS:
        if scene.world.node_tree is None:
            scene.world.use_nodes = True
        tree = scene.world.node_tree
        bg = tree.nodes.get("Background")
        bg.inputs["Color"].default_value = (0.045, 0.067, 0.095, 1)
        bg.inputs["Strength"].default_value = 0.82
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


# Keep +x pointing right. Camera movements are independent of the recorded object.
VIEWS = (
    nr.NEW_WIDE[0],
    ((-0.31, 0, 0.145), (1.18, -1, 0.43), 1.42, 1.22),
    ((-0.30, -0.08, 0.197), (0.93, -1, 0.30), 0.96, 0.80),
    ((0, 0, 0.20), (0.36, -1, 1.12), 2.18, 2.18),
    ((0.34, 0, 0.145), (0.54, -1, 0.36), 1.30, 1.22),
    ((0.34, 0, 0.105), (0.73, -1, 0.51), 1.06, 1.17),
    nr.NEW_WIDE[6],
    ((0.47, 0, 0.07), (0.26, -1, 0.94), 1.28, 1.28),
)


def movie_view(scene, frame):
    j = frame["cut"]
    target, eye, a, b = VIEWS[j]
    u = (frame["frame"] - nr.CUTS[j]) / (nr.CUTS[j + 1] - nr.CUTS[j] - 1)
    cam = scene.camera
    cam.location = Vector(target) + Vector(eye) * 3
    cam.rotation_euler = (-Vector(eye)).to_track_quat("-Z", "Y").to_euler()
    cam.data.ortho_scale = a + (b - a) * u * u * (3 - 2 * u)
    return dict(target=target, eye=list(cam.location), width=cam.data.ortho_scale)


def movie_labels(frame, log):
    t = frame["t"]
    text = f"试验失败  /  搬运滑移 {max(log['wrist_slip_mm']):.2f} mm"
    if 30.542 <= t < 36.9:
        text += f"    接收带 ↑ {frame['support_z']:.2f} N    指端竖向 {frame['finger_z']:+.3f} N"
    elif t >= 36.9:
        text += "    带撑后仍有向下指力（34–34.5 s）"
    return [
        ("NERO   /   离线开发仿真", 0.022, 0.953, "LEFT", 23),
        (f"仿真 {t:06.3f} s   ·   4×", 0.978, 0.953, "RIGHT", 22),
        (text, 0.022, 0.05, "LEFT", 21),
    ]


def h_labels(frame):
    i = frame["step"]
    if i < 7983:
        stage = "左臂取件"
    elif i < 8931:
        stage = "双臂交接"
    elif i < 10500:
        stage = "右臂独持"
    elif i < 11542:
        stage = "绕 −Y 翻转"
    elif i < 12263:
        stage = "原底转向上方"
    elif i < 13884:
        stage = "空中进入 5° 内"
    elif i < 14083:
        stage = "落带前又超 5°"
    elif i < 14107:
        stage = "触带前" if i < 14091 else "带面首次承重" if i == 14091 else "触带后支撑间歇"
        stage += f"   ·   #{i}   ·   {frame['support_z']:.2f} N"
    else:
        stage = "落带后放平"
    return [
        ("H03   /   离线开发仿真 · 180 g", 0.022, 0.953, "LEFT", 23),
        (f"仿真 {frame['t']:06.3f} s   ·   {frame['speed']}×", 0.978, 0.953, "RIGHT", 22),
        ("完整持握位移及转角超线", 0.022, 0.05, "LEFT", 21),
        (f"{stage}   /   原底距朝上 {frame['up_error_deg']:.2f}°", 0.978, 0.05, "RIGHT", 21),
    ]


def movie(scene, cut, out, data, log, selected=None, hand=False):
    poses, z, m, meshes, visuals = data
    nr.check(0 <= cut < len(VIEWS), "cut")
    timeline = nr.h_timeline((*data, log)) if hand else nr.timeline(z, log)
    cuts = nr.H_CUTS if hand else nr.CUTS
    log["fps"], log["rate"] = timeline["fps"], timeline["rate"]
    sc.setup_render(scene, "full", "CYCLES", "METAL", 10, 2, 0)
    scene.render.resolution_x, scene.render.resolution_y, scene.render.resolution_percentage = 1600, 900, 100
    look = scene.view_settings.look
    parts = build(scene, m, meshes, visuals, log["boxes"], 0.0, tape=not hand)
    studio(scene, "overview", (0, 0, 0))
    mat = scene.objects["receive_C"].data.materials[0]
    offset = mat.node_tree.nodes[mat["travel"]].inputs[1]
    frames = (
        timeline["frames"][cuts[cut] : cuts[cut + 1]] if selected is None else [timeline["frames"][j] for j in selected]
    )
    for frame in frames:
        stem = f"frame_{frame['frame']:04d}"
        path = out / (stem + ".png")
        scene.sequence_editor_clear()
        scene.render.use_sequencer = False
        scene.view_settings.view_transform = "AgX"
        scene.view_settings.look = look
        offset.default_value = (-frame["travel"], 0, 0)
        camera = set_view(scene, frame["view"]) if hand else movie_view(scene, frame)
        error = place(parts, poses[frame["step"]])
        scene.render.image_settings.file_format = "PNG"
        scene.render.filepath = str(path)
        bpy.ops.render.render(write_still=True)
        lines = h_labels(frame) if hand else movie_labels(frame, log)
        feed_scene.compose(scene, path, lines)
        log["images"].append(dict(**frame, camera=camera, world_error_m=error, labels=[line[0] for line in lines]))


def handover_view(scene, log, row):
    view = log["views"][row["view"]]
    studio(scene, "overview", view[0])
    return set_view(scene, view)


def set_view(scene, view):
    target, eye, width = view
    cam = scene.camera
    cam.location = Vector(target) + Vector(eye) * 3
    cam.rotation_euler = (-Vector(eye)).to_track_quat("-Z", "Y").to_euler()
    cam.data.ortho_scale = width
    return dict(target=target, eye=list(cam.location), width=width)


def printed_paper(scene, case, m, parts):
    papers = []
    for h, index in enumerate(nr.J02[case][2]):
        g = 15 + h
        vertices = nr.paper_vertices(case, h, m["geom_pos"][g])
        mesh = sc.new_mesh(f"paper_{h}", vertices, [(0, 3, 2), (0, 2, 1)])
        uv = mesh.uv_layers.new(name="UVMap")
        for loop in mesh.loops:
            uv.data[loop.index].uv = ((0, 1), (1, 1), (1, 0), (0, 0))[loop.vertex_index]
        image = bpy.data.images.load(str(nr.paper_file(index)))
        nr.check(tuple(image.size) == (512, 512), "paper pixels")
        mesh.materials.append(sc.mat_label(mesh.name, image))
        parts.append((mount(scene, mesh.name, mesh), 2, vertices))
        papers.append(vertices)
    return papers


def printed_stills(case, out, *, contact=False):
    review = {}
    if contact:
        review = {f["step"]: f for f in nr.j02_edit(case)["frames"] if f["step"] in nr.J02_CONTACT}
        nr.check(tuple(review) == nr.J02_CONTACT, "contact steps")
    titles = {
        0: "进料起始",
        3551: "空架横移",
        8925: "右臂提起",
        9226: "左臂跨带",
        11500: "C 带独立承重",
        3391: "空架横移",
        10113: "Q 带首次承重",
        15440: "Q 带隔离 · 末停",
    }
    for k, pose, m, meshes, visuals, log, z, travel in nr.printed(case, contact=contact):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        scene = bpy.context.scene
        sc.setup_render(scene, "full", "CYCLES", "METAL", 10, 2, 0)
        scene.render.resolution_x, scene.render.resolution_y, scene.render.resolution_percentage = 1600, 900, 100
        parts = build(scene, m, meshes, visuals, log["boxes"], travel, tape=False, muted_q=contact)
        papers = printed_paper(scene, case, m, parts)
        error = place(parts, pose)
        studio(scene, "overview", (0, 0, 0))
        wide = k in (3551, 3391, 15440)
        center = tuple(pose[2, :3, 3])
        view = (center, (1, -0.18 if case == "turn" else 0.30, 0.55), 0.46)
        if wide:
            view = ((0.4, -0.30, 0.32), (1, -0.18, 1.25), 5.7)
        elif k == 0:
            view = (center, (0.45, -1, 0.85), 0.68)
        if contact:
            view = review[k]["view"]
            nr.check(view == nr.j02_view("touch", center), "contact view")
            log["q_dye"] = nr.Q_DYE
        camera = set_view(scene, view)
        target, basis = nr.sensor(view)
        corners = [((p @ pose[2, :3, :3].T + pose[2, :3, 3] - target) @ basis + [800, 450]).tolist() for p in papers]
        stem = f"{case}_{k:05d}"
        path = out / (stem + ".png")
        scene.render.image_settings.file_format = "PNG"
        scene.render.filepath = str(path)
        bpy.ops.render.render(write_still=True)
        if contact:
            lines = review[k]["lines"]
        else:
            lines = [
                (f"J02   /   {case}   ·   离线开发仿真", 0.022, 0.95, "LEFT", 23),
                (f"{titles[k]}   ·   #{k}   ·   {z['t'][k]:.3f} s", 0.978, 0.95, "RIGHT", 22),
                ("滑轨零位下界失败   ·   未测长时稳持", 0.022, 0.05, "LEFT", 20),
            ]
            if k >= 8900:
                lines.append(("落带后有间歇断载" if k != 10113 else "尚未连续承重", 0.978, 0.05, "RIGHT", 20))
            if wide:
                for g, lane in zip(range(4, 14, 2), "ABCDQ", strict=True):
                    px, py = (pose[1, :3, 3] + m["geom_pos"][g] + [0.66, 0, 0.02] - target) @ basis + [800, 450]
                    lines.append((lane, float(px / 1600), float(1 - py / 900), "CENTER", 21))
            feed_scene.compose(scene, path, lines)
        hits = z["contact_step"] == k
        log["images"].append(
            dict(
                shot=stem,
                step=k,
                t=float(z["t"][k]),
                camera=camera,
                paper_px=corners,
                sample=review.get(k),
                world_error_m=error,
                travel=travel,
                labels=lines,
                pairs=z["contact_geom"][hits].tolist(),
                bodies=pose.tolist(),
            )
        )
    return log


def printed_batch(batch, out):
    case = tuple(nr.J02_EDIT)[batch // 10]
    frames = {f["step"]: f for f in nr.j02_edit(case)["frames"] if f["view"] is not None}
    for i, (k, pose, m, meshes, visuals, log, z, travel) in enumerate(nr.printed(case, batch=batch)):
        if i == 0:
            bpy.ops.wm.read_factory_settings(use_empty=True)
            scene = bpy.context.scene
            sc.setup_render(scene, "full", "CYCLES", "METAL", 10, 2, 0)
            scene.render.resolution_x, scene.render.resolution_y, scene.render.resolution_percentage = 1600, 900, 100
            parts = build(scene, m, meshes, visuals, log["boxes"], travel, tape=False, muted_q=True)
            printed_paper(scene, case, m, parts)
            studio(scene, "overview", (0, 0, 0))
            log.update(case=case, batch=batch, q_dye=nr.Q_DYE)
        for g, distance in travel.items():
            mat = scene.objects[log["boxes"][g]].data.materials[0]
            mat.node_tree.nodes[mat["travel"]].inputs[1].default_value = (-distance, 0, 0)
        frame = frames[k]
        camera = set_view(scene, frame["view"])
        error = place(parts, pose)
        stem = f"{case}_{k:05d}"
        path = out / (stem + ".png")
        scene.render.image_settings.file_format = "PNG"
        scene.render.filepath = str(path)
        bpy.ops.render.render(write_still=True)
        log["images"].append(
            dict(
                step=k,
                t=float(z["t"][k]),
                camera=camera,
                world_error_m=error,
                travel=travel,
                bodies=pose.tolist(),
                sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            )
        )
    return log


def still_review(case, out):
    log, data = nr.review_batch(case)
    poses, _, m, meshes, visuals, source = data
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    sc.setup_render(scene, "full", "CYCLES", "METAL", 10, 2, 0)
    settings = scene.render
    settings.resolution_x, settings.resolution_y, settings.resolution_percentage = 1600, 900, 100
    image = settings.image_settings
    image.file_format, image.color_mode, image.color_depth = "PNG", "RGB", "8"
    boxes = source["boxes"]
    parts = build(scene, m, meshes, visuals, boxes, log["rows"][0]["travel"], tape=False, muted_q=True)
    if case in nr.J02_EDIT:
        printed_paper(scene, case, m, parts)
    studio(scene, "overview", (0, 0, 0))
    log.update(
        boxes=boxes,
        images=[],
        color=[scene.view_settings.view_transform, scene.view_settings.look],
        restriction=nr.REVIEW_NOTES[case],
        q_dye=nr.Q_DYE if case in nr.J02_EDIT else None,
    )
    used = 0
    for row in log["rows"]:
        k = row["step"]
        for g, distance in row["travel"].items():
            mat = scene.objects[boxes[g]].data.materials[0]
            mat.node_tree.nodes[mat["travel"]].inputs[1].default_value = (-distance, 0, 0)
        for mode in row["stills"]:
            view = row[mode]["view"]
            camera = set_view(scene, view)
            error = place(parts, poses[k])
            matrix = np.array(scene.camera.matrix_world)
            target, basis = nr.sensor(view)
            nr.check(
                np.max(abs(matrix[:3, :2] * [1, -1] * 1600 / scene.camera.data.ortho_scale - basis)) < 0.01,
                "camera axes",
            )
            nr.check(np.linalg.norm((matrix[:3, 3] - target) @ basis) < 0.01, "optical centre")
            stem = f"{case}_{k:05d}_{mode}"
            path = out / (stem + ".png")
            nr.check(not path.exists() and not path.is_symlink(), "still exists")
            scene.render.filepath = str(path)
            bpy.ops.render.render(write_still=True)
            raw = path.read_bytes()
            used += len(raw)
            nr.check(used <= (len(log["images"]) + 1) * 5 * 1024**2, "review budget")
            nr.check(
                raw[:8] == bytes.fromhex("89504e470d0a1a0a") and raw[16:26] == bytes.fromhex("00000640000003840802"),
                "RGB frame",
            )
            log["images"].append(
                dict(
                    file=path.name,
                    step=k,
                    t=row["t"],
                    mode=mode,
                    camera=camera,
                    world_error_m=error,
                    sha256=hashlib.sha256(raw).hexdigest(),
                    size=len(raw),
                )
            )
    return log


def main(tag, shots):
    if len(shots) == 2 and shots[0] == "review":
        case = shots[1]
        nr.check(case in nr.REVIEW_STEPS and tag == "review_" + case, "review batch")
        out = feed.output(tag)
        log = still_review(case, out)
        with (out / "index.json").open("x", encoding="utf-8") as f:
            json.dump(log, f, allow_nan=False, ensure_ascii=False)
        return
    if len(shots) == 3 and shots[0] == "j02_batch":
        batch, attempt = map(int, shots[1:])
        nr.check(tag == nr.j02_tag(batch, attempt), "batch output")
        out = feed.output(tag)
        log = printed_batch(batch, out)
        with (out / "index.json").open("x", encoding="utf-8") as f:
            json.dump(log, f, allow_nan=False)
        return
    if shots in (["j02"], ["j02_contact"]):
        out = feed.output(tag)
        log = (
            {"conflict": printed_stills("conflict", out, contact=True)}
            if shots == ["j02_contact"]
            else {case: printed_stills(case, out) for case in nr.J02}
        )
        with (out / "index.json").open("x", encoding="utf-8") as f:
            json.dump(log, f, indent=1, allow_nan=False)
        return
    handover = shots == ["h03"]
    compare = shots == ["reframe"]
    is_movie = len(shots) == 2 and shots[0] in ("film", "hfilm")
    hfilm = is_movie and shots[0] == "hfilm"
    if is_movie or compare:
        cut = 0 if compare else int(shots[1])
        shots = []
    transfer = (is_movie and not hfilm) or compare or bool(set(shots) & nr.TRANSFER_SHOTS.keys())
    plan = nr.TRANSFER_SHOTS if transfer else nr.SHOTS
    if handover:
        plan = {f"h03_{i:05d}": i for i in nr.H03_REVIEW}
        shots = list(plan)
    nr.check(compare or is_movie or shots and set(shots) <= plan.keys() and len(set(shots)) == len(shots), "shot list")
    data = nr.load_run(transfer, handover=handover or hfilm)
    poses, z, m, meshes, visuals, log = data
    if handover:
        rows = {r["step"]: r for r in nr.handover_plan(data)["keys"]}
    out = feed.output(tag)
    log["images"] = []
    if is_movie or compare:
        bpy.ops.wm.read_factory_settings(use_empty=True)
        movie(
            bpy.context.scene, cut, out, (poses, z, m, meshes, visuals), log, (0, 243) if compare else None, hand=hfilm
        )
    for stem in shots:
        i = plan[stem]
        bpy.ops.wm.read_factory_settings(use_empty=True)
        scene = bpy.context.scene
        sc.setup_render(scene, "full", "CYCLES", "METAL", 24, 2, 0)
        scene.render.resolution_x, scene.render.resolution_y, scene.render.resolution_percentage = 1920, 1080, 100
        travel = float(z["travel"][i]) if transfer else 0.0
        if handover:
            scene.render.resolution_x, scene.render.resolution_y = 1600, 900
            scene.cycles.samples = 12
        parts = build(scene, m, meshes, visuals, log.get("boxes", ["belt", "parcel"]), travel, tape=not handover)
        error = place(parts, poses[i])
        camera = handover_view(scene, log, rows[i]) if handover else studio(scene, stem, tuple(poses[i, 1, :3, 3]))
        path = out / (stem + ".png")
        scene.render.image_settings.file_format = "PNG"
        scene.render.filepath = str(path)
        bpy.ops.render.render(write_still=True)
        lines = [
            ("NERO   /   离线开发仿真 · 整带小件补测", 0.022, 0.95, "LEFT", 26),
            (f"左臂夹持   ·   仿真 {z['t'][i]:.3f} s", 0.978, 0.95, "RIGHT", 25),
            ("180 g   ·   稳持期间仍有滑移", 0.022, 0.05, "LEFT", 23),
        ]
        if handover:
            titles = (
                "交载",
                "右臂独持",
                "空中翻转",
                "首次进入 5°",
                "翻转段末",
                "触带前一步",
                "带面开始承重",
                "最后触指",
            )
            title = titles[nr.H03_REVIEW.index(i)]
            lines = [
                ("H03   /   离线开发仿真 · 180 g", 0.022, 0.95, "LEFT", 23),
                (f"{title}   ·   #{i}   ·   {z['t'][i]:.3f} s", 0.978, 0.95, "RIGHT", 22),
                ("完整持握位移及转角超线", 0.022, 0.05, "LEFT", 21),
                (f"计划轴 −Y   /   原底距朝上 {rows[i]['up_error_deg']:.3f}°", 0.978, 0.05, "RIGHT", 21),
            ]
        if transfer:
            title = {"overview": "双臂工位", "raise": "起升段", "cross": "跨带段", "place": "释放后"}[stem]
            note = f"大箱试验失败   ·   搬运滑移 {max(log['wrist_slip_mm']):.2f} mm"
            if stem == "place":
                note += "   ·   释放后仍有指端接触"
            lines = [
                ("NERO   /   跨带开发仿真 · 离线重建", 0.022, 0.953, "LEFT", 25),
                (f"{title}   ·   {z['t'][i]:.3f} s", 0.978, 0.953, "RIGHT", 25),
                (note, 0.022, 0.048, "LEFT", 22),
            ]
        feed_scene.compose(scene, path, lines)
        hits = z["contact_step"] == i
        log["images"].append(
            dict(
                shot=stem,
                labels=[x[0] for x in lines],
                receive_travel_m=travel,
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
