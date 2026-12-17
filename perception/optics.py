"""Single-frame static station trials. Native images and precompile manifests in out/optics/<index>."""

import json
import pathlib
import sys
import time

import mujoco
import numpy as np
from PIL import Image

from perception import decoder, labels
from perception.station_check import station_scene
from perception.station_projection import SIGNS, report, rotation

scene = station_scene()

OUT = pathlib.Path(__file__).parent / "out" / "optics"
TEXT = "SA12345678"
TOP = "SA87654321"


def cases():
    for row in report():
        camera, angle, yaw = row["camera"], row["fovy"], row["yaw"]
        if angle == 42 or (yaw >= 180 and angle not in (49, 43)):
            continue
        if camera == "bottom" and yaw == 0 and angle == 60:
            continue
        for test in ("margin", "module"):
            if yaw >= 180 and test == "margin":
                continue
            yield dict(row, test=test, error=row[test + "_pose"])
    for height in (10, 200):
        for w, angle in ((1920, 45), (3840, 45), (3840, 20)):
            yield dict(
                camera="top",
                height=height,
                yaw=0,
                error=[0, 5, 0, 0, 0, 3],
                resolution=[w, w * 3 // 4],
                fovy=angle,
                test="top",
            )
    for test in ("occluded", "blank"):
        yield dict(camera="side", yaw=0, error=[0] * 6, resolution=[3840, 2880], axis_mm=500, fovy=43, test=test)

    for camera, yaw, angle in (
        ("top", 0, 20),
        ("bottom", 90, 49),
        ("side", 0, 43),
        ("side", 90, 43),
        ("side", 180, 43),
        ("side", 270, 43),
    ):
        yield dict(
            camera=camera, yaw=yaw, error=[0, 5, 0, 0, 0, 3], resolution=[3840, 2880], fovy=angle, test="conflict"
        )
    for row in report():
        if row["camera"] == "bottom" and row["fovy"] == 49 and row["yaw"] in (0, 90):
            yield dict(row, test="edge", error=row["margin_pose"])


def build(case, folder):
    cam, yaw, test = case["camera"], case["yaw"], case["test"]
    w, h = case["resolution"]
    angle = case["fovy"]
    errors = np.array([case["error"]])
    rot = rotation(errors, yaw)[0]
    height = case.get("height", 200)
    size = np.array([350, 250, height])
    centre = np.array([*scene.SCAN, scene.BELT_Z + 0.50]) + errors[0, :3] / 1000
    if cam == "top":
        centre = [scene.STOP_X - (np.abs(rot[0]) @ size / 2 + 5) / 1000, 0.005, scene.BELT_Z + height / 2000]
        face = "+z"
    elif cam == "bottom":
        face = "-z"
    else:
        face = ("+y", "+x", "-y", "-x")[yaw // 90]
    u, v, n = labels.face_frame(face)
    offsets = SIGNS * (np.abs([u, v]) @ size / 2 - 40)
    points = offsets @ np.array([u, v]) @ rot.T
    # Place the label 5 mm from two edges, on the far side for sampling or upper edge for clipping.
    rank = points[:, 2] if cam == "bottom" or test == "margin" else -points[:, 1]
    offset = offsets[rank.argmax()]
    if test == "edge":
        offset = offsets[np.abs(points[:, 0] + errors[0, 0] - 100.6 * rot[0, 2]).argmax()]
    if test == "conflict":
        offset = offsets[0]
    text = TOP if cam == "top" else TEXT
    png = labels.make_label(folder / "print.png", None if test == "blank" else text, "code128")
    lab = scene.Label(face, str(png), (0.07, 0.07), tuple(offset / 1000))
    parcel = scene.Parcel("p", tuple(size / 1000), 1.0, tuple(centre), labels=[lab])
    if test == "conflict":
        parcel.labels = []
        for other, code in (("+z", TOP), ("-z", TEXT)):
            path = labels.make_label(folder / (other + ".png"), code, "code128")
            parcel.labels.append(scene.Label(other, str(path), (0.07, 0.07), (-0.135, -0.085)))
    spec = scene.build([parcel])
    spec.body("p").quat = scene._quat(rot)
    if test == "occluded":
        spec.body("p").add_geom(
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[0.012, 0.001, 0.036],
            pos=(n * (size[1] / 2000 + 0.002) + offset @ np.array([u, v]) / 1000).tolist(),
            mass=0,
            contype=0,
            conaffinity=0,
            rgba=[0.2, 0.2, 0.2, 1],
        )
    name = "top" if cam == "top" else "scan_" + cam
    if cam == "top" and angle == 20:
        name = "scan_top"
        if name not in scene.CAMERA_RES:
            scene._camera(
                spec.worldbody, name, (scene.STOP_X - 0.175, 0, scene.BELT_Z + 1.05), (0, 0, -1), (0, 1, 0), 20
            )
    camera = spec.camera(name)
    original = angle == camera.fovy and (w, h) == scene.CAMERA_RES.get(name)
    if cam == "side":
        target = [scene.SCAN[0], scene.SCAN[1] + 0.55, scene.BELT_Z + case.get("axis_mm", 500) / 1000]
        original = original and bool(np.allclose(camera.pos, target))
        camera.pos = target
    if not original:
        camera.fovy = angle
        spec.visual.global_.offwidth = max(spec.visual.global_.offwidth, w)
        spec.visual.global_.offheight = max(spec.visual.global_.offheight, h)
    config = dict(
        case,
        original=original,
        face=face,
        offset=offset.tolist(),
        pos=list(centre),
        name=name,
        camera_pos=list(camera.pos),
        camera_quat=list(camera.quat),
        expected=[] if test in ("blank", "occluded") or (test == "conflict" and cam == "side") else [text],
    )
    (folder / "config.json").write_text(json.dumps(config, indent=2))
    return spec.compile(), config


def measure(model, data, config, rgb, seg):
    w, h = config["resolution"]
    cid = model.camera(config["name"]).id
    gid = model.geom("p_label1" if config["test"] == "conflict" and config["camera"] == "bottom" else "p_label0").id
    body = model.body("p").id
    u, v, n = labels.face_frame(config["face"])
    half = np.array([175, 125, config.get("height", 200) / 2])
    a, b = (np.abs([u, v]) @ half).astype(int)
    uv = np.array(np.meshgrid(np.arange(-a, a) + 0.5, np.arange(-b, b) + 0.5)).reshape(2, -1).T
    local = (uv @ np.array([u, v]) + n * (np.abs(n) @ half)) / 1000
    world = local @ data.xmat[body].reshape(3, 3).T + data.xpos[body]
    p = (world - data.cam_xpos[cid]) @ data.cam_xmat[cid].reshape(3, 3)
    f = h / 2 / np.tan(np.radians(model.cam_fovy[cid] / 2))
    x, y = np.floor([w / 2, h / 2] + p[:, :2] * [f, -f] / -p[:, 2:]).astype(int).T
    on = (x >= 0) & (x < w) & (y >= 0) & (y < h)
    hits = seg[y[on], x[on]]
    face = dict(
        face_samples=len(uv),
        face_in_frame=int(on.sum()),
        face_visible=int(((hits[:, 1] == mujoco.mjtObj.mjOBJ_GEOM) & (model.geom_bodyid[hits[:, 0]] == body)).sum()),
    )
    if config["camera"] == "side" and config["test"] == "conflict":
        return face

    def project(uv):
        xyz = np.column_stack([uv, np.full(len(uv), 0.3)]) / 1000
        world = xyz @ data.geom_xmat[gid].reshape(3, 3).T + data.geom_xpos[gid]
        p = (world - data.cam_xpos[cid]) @ data.cam_xmat[cid].reshape(3, 3)
        return [w / 2, h / 2] + p[:, :2] * [f, -f] / -p[:, 2:]

    grid = np.linspace(-34.5, 34.5, 70)
    points = project(np.array(np.meshgrid(grid, grid)).reshape(2, -1).T)
    x, y = np.floor(points).astype(int).T
    inside = (x >= 0) & (x < w) & (y >= 0) & (y < h)
    ids = seg[y[inside], x[inside]]
    visible = (ids[:, 0] == gid) & (ids[:, 1] == mujoco.mjtObj.mjOBJ_GEOM)
    # Measure intervals directly on a native row/column at print centre. No resized images.
    ends = project(np.array([[-32, 0], [32, 0]]))
    delta = ends[1] - ends[0]
    axis = np.abs(delta).argmax()
    raw = {}
    if np.all((ends >= 0) & (ends < [w, h])):
        line = rgb if axis == 0 else rgb.transpose(1, 0, 2)
        lo, hi = sorted(ends[:, axis].astype(int))
        gray = line[int(ends[:, 1 - axis].mean()), lo:hi].mean(axis=1)
        edges = np.flatnonzero(np.diff((gray < gray.max() / 2).astype(int)))
        # Exclude quiet zones. Infer pitch from the known printed start-to-stop span.
        with Image.open(config["source"]) as source:
            src = np.asarray(source)[256, 22:-22, 0]
        ref = np.flatnonzero(np.diff((src < 128).astype(int)))
        if len(edges) == len(ref) and len(ref) > 1:
            pitch = (edges[-1] - edges[0]) * 3 / (ref[-1] - ref[0]) * abs(delta[axis]) / np.linalg.norm(delta)
            raw = dict(pixel_pitch=float(pitch), min_run=int(np.diff(edges).min()))
    return dict(**face, in_frame=int(inside.sum()), visible=int(visible.sum()), samples=len(points), **raw)


def run(case, folder):
    folder.mkdir(parents=True)
    model, cfg = build(case, folder)
    cfg["source"] = str(folder / "print.png")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    w, h = cfg["resolution"]
    with mujoco.Renderer(model, h, w) as renderer:
        t = time.perf_counter()
        renderer.update_scene(data, cfg["name"])
        rgb = renderer.render()
        ms = 1000 * (time.perf_counter() - t)
        read = decoder.decode(rgb, folder.name, cfg["name"])
        Image.fromarray(rgb).save(folder / "frame.png", compress_level=1)
        renderer.enable_segmentation_rendering()
        renderer.update_scene(data, cfg["name"])
        sample = measure(model, data, cfg, rgb, renderer.render())
    result = dict(render_ms=round(ms, 2), read=read, **sample)
    (folder / "result.json").write_text(json.dumps(result, indent=2))
    print(folder.name, ms, read["status"], read["texts"], sample, flush=True)


if __name__ == "__main__":
    trials = list(cases())
    for index in map(int, sys.argv[1:]):
        run(trials[index], OUT / f"{index:02d}")
