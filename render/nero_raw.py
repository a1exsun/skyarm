"""Offline NERO visual FK from pinned bench and transfer inputs."""

import hashlib
import io
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
STOCK = ROOT / "research/work/grip8e1/a/mujoco/agilex_arm/agilex_nero"
RUN = ROOT / "sim/out/nero/left_parcel"
PIN = "ca022fbe448924df1734854935b76f4f71ffe2645394a9b37ccccd3c12106a07"
SHOTS = {"wide": 4000, "lift": 5500, "tips": 9750}


def check(ok, label):
    if not ok:
        raise ValueError(label)


def read(file, pin):
    check(file.resolve() == file, "redirect")
    raw = file.read_bytes()
    check(hashlib.sha256(raw).hexdigest() == pin, file.name)
    return raw


def rot(q):
    q = np.asarray(q)
    norm = np.linalg.norm(q, axis=-1, keepdims=True)
    check(np.all(abs(norm - 1) < 1e-8), "quaternion")
    w, x, y, z = np.moveaxis(q / norm, -1, 0)
    return np.stack(
        [
            1 - 2 * (y * y + z * z),
            2 * (x * y - z * w),
            2 * (x * z + y * w),
            2 * (x * y + z * w),
            1 - 2 * (x * x + z * z),
            2 * (y * z - x * w),
            2 * (x * z - y * w),
            2 * (y * z + x * w),
            1 - 2 * (x * x + y * y),
        ],
        axis=-1,
    ).reshape(q.shape[:-1] + (3, 3))


def clock(t, end, count=12750):
    check(
        t.shape == (count,) and np.max(abs(t - np.arange(count) * 0.002)) < 1e-9 and abs(end - count * 0.002) < 1e-9,
        "clock",
    )


def belt_travel(t, end, speed):
    """World +x surface motion at each pre-step and at the independent terminal state."""
    dt = np.diff(np.r_[t, end])
    check(speed.shape == t.shape and np.all(dt > 0) and np.isfinite(speed).all(), "speed samples")
    check(np.min(speed) >= -1e-12 and np.max(speed) <= 0.15 + 1e-12, "belt direction/rate")
    return np.r_[0.0, np.cumsum(speed * dt)]


def fixture(xml, m):
    """Validate the unrotated world fixtures and the local free-box frame."""
    world = xml.find("worldbody")
    boxes = world.findall("geom") + world.findall("body/geom")
    names = [g.get("name") for g in boxes]
    check(len(names) == 5 and set(names) == {"feed_belt", "receive_C", "post0", "post1", "feed_000"}, "fixture names")
    for i, g in enumerate(boxes):
        check(
            g.get("type") == "box" and m["geom_type"][i] == 6 and m["geom_bodyid"][i] == int(names[i] == "feed_000"),
            "box owner",
        )
        for field, default in (("pos", "0 0 0"), ("size", "")):
            raw = np.fromstring(g.get(field, default), sep=" ")
            check(raw.shape == (3,) and np.allclose(m["geom_" + field][i], raw, atol=1e-10, rtol=0), "box " + field)
        check(np.allclose(rot(m["geom_quat"][i]), np.eye(3), atol=1e-10), "box axes")
    for name, lo, hi, width in (("feed_belt", -20, 0.09, 0.72), ("receive_C", 0.11, 1.31, 0.54)):
        j = names.index(name)
        x, y, z = m["geom_pos"][j]
        a, b, c = m["geom_size"][j]
        check(np.allclose([x - a, x + a, 2 * b, y, z + c], [lo, hi, width, 0, 0], rtol=0, atol=1e-9), "belt extent")
    for sign, arm in ((1, "left"), (-1, "right")):
        base = m["body_pos"][list(m["name_body"]).index(arm + "_base_link")]
        check(np.allclose(base, [0, sign * 0.64, 0.15], atol=1e-10, rtol=0), "base")
        check(
            any(
                np.allclose(m["geom_pos"][j] + [0, 0, m["geom_size"][j, 2]], base, atol=1e-10, rtol=0)
                for j in (names.index("post0"), names.index("post1"))
            ),
            "post top",
        )
    return names


def fk(m, q, *, free=1):
    n = len(q)
    poses = np.tile(np.eye(4), (n, len(m["name_body"]), 1, 1))
    poses[:, free, :3, 3] = q[:, :3]
    poses[:, free, :3, :3] = rot(q[:, 3:7])
    check(not m["jnt_pos"].any(), "joint pivot")
    for b in range(1, poses.shape[1]):
        if b == free:
            continue
        j = m["body_jntadr"][b]
        local = np.tile(np.eye(4), (n, 1, 1))
        base = rot(m["body_quat"][b])
        local[:, :3, :3] = base
        local[:, :3, 3] = m["body_pos"][b]
        if j >= 0:
            angle = q[:, m["jnt_qposadr"][j], None]
            axis = m["jnt_axis"][j]
            if m["jnt_type"][j] == 2:
                local[:, :3, 3] += angle * (base @ axis)
            else:
                check(m["jnt_type"][j] == 3, "hinge")
                local[:, :3, :3] = base @ rot(np.c_[np.cos(angle / 2), np.sin(angle / 2) * axis])
        poses[:, b] = poses[:, m["body_parentid"][b]] @ local
    return poses


def triangles(raw, ext):
    if ext == ".obj":
        lines = raw.splitlines()
        v = np.array([line.split()[1:4] for line in lines if line.startswith(b"v ")], float)
        f = np.array(
            [[int(x.split(b"/")[0]) - 1 for x in line.split()[1:]] for line in lines if line.startswith(b"f ")]
        )
    else:
        count = int.from_bytes(raw[80:84], "little")
        check(ext == ".stl" and len(raw) == 84 + 50 * count, "stl")
        tris = np.ndarray((count, 3, 3), dtype="<f4", buffer=raw, offset=96, strides=(50, 12, 4))
        v, f = np.unique(tris.reshape(-1, 3), axis=0, return_inverse=True)
        f = f.reshape(-1, 3)
    check(f.shape[1] == 3 and f.min() >= 0 and f.max() < len(v) and np.isfinite(v).all(), "triangles")
    return v, f


def bounds(v, m, g):
    points = (v - m["geom_pos"][g]) @ rot(m["geom_quat"][g])
    lo, hi = points.min(0), points.max(0)
    error = float(np.max(abs(np.r_[lo + hi, hi - lo] / 2 - m["geom_aabb"][g])))
    check(error < 1e-6, f"geom {g} error {error}")
    return error


TRANSFER_RUN = ROOT / "sim/out/nero_transfer/t01/large"
TRANSFER_PIN = "f99d4f1f578474964f029e29a3c3bdaf730686d23449fd88f511705bb33ecaef"
TRANSFER_SHOTS = {"overview": 4750, "raise": 6250, "cross": 12450, "place": 17125}


def transfer_checks(report, xml, m, z):
    names = fixture(xml, m)
    check(names == report["geoms"][:5] and names[-1] == "feed_000", "fixture order")
    check(report["options"]["timestep"] == 0.002 and report["name"] == "large", "transfer input")
    check(np.allclose(report["parcel"][:3], 2 * m["geom_size"][4]), "parcel")
    phases = report["phases"]
    count = phases["stop"][1]
    check(count == 22250 and float(xml.find("option").get("timestep")) == 0.002, "span")
    clock(z["t"], z["final_t"], count)
    for i, label in zip(TRANSFER_SHOTS.values(), ("raise", "hold", "transfer", "settle"), strict=True):
        lo, hi = phases[label]
        check(lo <= i < hi, "phase " + label)
    speed = z["speed"]
    travel = belt_travel(z["t"], z["final_t"], speed)
    lo, hi = phases["convey"]
    check(not speed[:lo].any() and not speed[hi:].any() and abs(travel[-1] - 0.30) < 1e-8, "convey")
    check(hi - lo == 1250 and hi == count - 250, "convey interval")
    u = np.minimum(np.arange(1, 1251), np.arange(1249, -1, -1)).clip(0, 250) / 250
    expected = 0.15 * u**3 * (10 - 15 * u + 6 * u * u)
    check(np.max(abs(speed[lo:hi] - expected)) < 1e-10, "speed timing")
    z["travel"] = travel
    start, end = phases["raise"][0], phases["lower"][1]
    slips = []
    for wrist in (1, 4):
        delta = z["xpos"][start:end, 0] - z["xpos"][start:end, wrist]
        local = rot(z["xquat"][start:end, wrist]).transpose(0, 2, 1) @ delta[..., None]
        slips.append(float(np.linalg.norm(local - local[0], axis=1).max() * 1000))

    return dict(
        boxes=names,
        wrist_slip_mm=slips,
        parcel=report["parcel"],
        phases=phases,
        warnings=report["warnings"],
        travel_m=float(travel[-1]),
        axis="+x",
        speed_max=float(speed.max()),
        parcel_dx_m=float(z["final_qpos"][0] - z["qpos"][lo, 0]),
    )


H03 = ROOT / "sim/out/nero_handover/h03"
H03_PIN = "c5567b4ad683273972002f264a18bfa1e116d359de93c2acfd5d3a1cd08ee283"


def load_run(transfer=False, *, handover=False):
    check(not (transfer and handover), "one recording")
    folder, pin = (TRANSFER_RUN, TRANSFER_PIN) if transfer else (RUN, PIN)
    if handover:
        folder, pin = H03, H03_PIN
    report = json.loads(read(folder / "report.json", pin))
    pins = report["sha256"]
    scene_xml = ET.fromstring(read(folder / "scene.xml", pins["scene.xml"]))
    with np.load(io.BytesIO(read(folder / "model.npz", pins["model.npz"])), allow_pickle=False) as a:
        m = {k[5:]: a[k] for k in a.files if k.startswith("dual_")}
    with np.load(io.BytesIO(read(folder / "trace.npz", pins["trace.npz"])), allow_pickle=False) as a:
        z = {
            k: a[k]
            for k in (
                "qpos",
                "t",
                *(() if handover else ("speed" if transfer else "belt",)),
                "xpos",
                "xquat",
                "final_qpos",
                "final_t",
                "contact_step",
                "contact_geom",
                "contact_pos",
                "contact_frame",
                "contact_force",
            )
        }
    if handover:
        clock(z["t"], z["final_t"], 16000)
        boxes = fixture(scene_xml, m)
        check(
            report["name"] == "h03" and report["geoms"][:5] == boxes and report["phases"]["flip"] == [10500, 13000],
            "H03",
        )
        check(np.allclose(m["geom_size"][4], [0.03, 0.05, 0.04]) and not m["geom_surfacevel"].any(), "bench")
        extra = dict(boxes=boxes, phases=report["phases"], parcel=report["parcel"])
    elif transfer:
        extra = transfer_checks(report, scene_xml, m, z)
    else:
        extra = {}
        clock(z["t"], z["final_t"])
        check(not z["belt"].any(), "station")
    check(z["qpos"].shape == (len(z["t"]), 25), "pose count")
    poses = fk(m, np.vstack([z["qpos"], z["final_qpos"]]))
    names = list(m["name_body"])
    ids = [names.index(name) for name in report["bodies"]]
    err = max(
        np.max(abs(poses[:-1, ids][:, :, :3, 3] - z["xpos"])), np.max(abs(poses[:-1, ids, :3, :3] - rot(z["xquat"])))
    )
    check(err < 1e-8 and np.isfinite(poses).all(), "pose")
    for arm, (pos, yaw) in report["mounts"].items():
        p = poses[0, names.index(arm + "_base_link")]
        check(
            np.allclose(p[:3, 3], pos) and np.allclose(p[:3, :3], rot([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])),
            "mount",
        )
    meshes, visuals, error = stock_meshes(
        m, pins["nero.sha256"] if transfer or handover else report["stock_manifest_sha256"]
    )
    audit = dict(report=pin, **extra, hashes=pins, pose_max=float(err), bounds_max_m=error, final_t=float(z["final_t"]))
    return poses, z, m, meshes, visuals, audit


def stock_meshes(m, digest):
    manifest = read(ROOT / "research/nero.sha256", digest)
    assets = {name: read(STOCK / name, pin) for pin, name in (line.split() for line in manifest.decode().splitlines())}
    xml = ET.fromstring(assets["nero_arm.xml"])
    visuals = xml.findall(".//worldbody//geom[@group='1']")
    files = {e.get("name"): e.get("file") for e in xml.findall("asset/mesh")}
    gids = np.flatnonzero(m["geom_group"] == 1)
    check(len(gids) == 24 and len(visuals) == 12, "visual count")
    meshes = {}
    errors = []
    for g, geom in zip(gids, visuals * 2, strict=True):
        key = geom.get("mesh")
        if key not in meshes:
            file = files[key]
            v, f = triangles(assets["assets/" + file], Path(file).suffix)
            local = rot(np.fromstring(geom.get("quat", "1 0 0 0"), sep=" "))
            v = v @ local.T + np.fromstring(geom.get("pos", "0 0 0"), sep=" ")
            meshes[key] = (v, f, geom.get("material", "gripper_gray"))
        errors.append(bounds(meshes[key][0], m, g))
    return meshes, dict(zip(gids, [e.get("mesh") for e in visuals] * 2, strict=True)), max(errors)


J02 = {
    "single": (
        "74fd33ccfea418e07a362b6af9a716f22f6c3f0ecd3d7b7de86e9cb07079dbbd",
        (0, 3551, 8925),
        (1,),
        ((1, 0, 0), (0, 1, 0)),
    ),
    "turn": (
        "be3ccdc986d8b5adb7bb0f7d138b5479db57c985a76ee60afca60c9a50bb21d7",
        (9226, 11500),
        (0,),
        ((-1, 0, 0), (0, 0, 1)),
    ),
    "conflict": (
        "f2677adac26ce23f1e577e6c6293fe1ecea1a2c632405988855f92353dd89f75",
        (3391, 10113, 15440),
        (0, 1),
        ((1, 0, 0), (0, 0, 1)),
    ),
}
PAPERS = (
    "1f47bc1afd84ea544742d11c9cd3b7334c3d453d793528b7824e908e9b37f6c9",
    "e939ffc5dedbf2f5ab6809b2461a72e663adb6c97f5be182d7ca2814f6ac14c9",
)


def paper_file(index):
    check(type(index) is int and index in (0, 1), "paper")
    file = ROOT / "perception/prints" / ("0.png" if index == 0 else "1.png")
    read(file, PAPERS[index])
    return file


def paper_vertices(case, h, center):
    _, _, ids, axes = J02[case]
    u, v = np.array(axes)
    shift = 0 if len(ids) == 1 else (2 * h - 1) * 0.0145
    check(np.allclose(center, np.cross(u, v) * 0.0301 + shift * u, atol=1e-9, rtol=0), "paper offset")
    return center + (0.0275 if len(ids) == 1 else 0.014) * np.array([-u + v, u + v, u - v, -u - v])


J02_CONTACT = (10113, 10115, 10116, 10777)


def j02_tag(batch, attempt):
    check(type(batch) is int and 0 <= batch < 20 and type(attempt) is int and 0 <= attempt < 100, "batch id")
    return f"j02b_{batch:02d}_{attempt:02d}"


def j02_batch(case, batch):
    j02_tag(batch, 0)
    check(case == tuple(J02_EDIT)[batch // 10], "batch source")
    steps = [k for k, name, _, _ in j02_samples(case) if name != "optical"]
    start = (batch % 10) * 24
    return steps[start : start + 24]


def printed(case, *, contact=False, batch=None):
    pin, steps, ids, _ = J02[case]
    if batch is not None:
        check(not contact, "one mode")
        steps = j02_batch(case, batch)
    if contact:
        check(case == "conflict", "Q only")
        steps = J02_CONTACT
    folder = ROOT / "sim/out/nero_printed/j02" / case / "trial"
    report = json.loads(read(folder / "report.json", pin))
    hashes = report["sha256"]
    for name in ("initial.xml", "rack.xml", "receipts.json", "frame1.npz", "frame2.npz", "frame3.npz", "frame4.npz"):
        read(folder / name, hashes[name])
    with np.load(io.BytesIO(read(folder / "model.npz", hashes["model.npz"])), allow_pickle=False) as model:
        m = dict(model)
    meshes, visuals, error = stock_meshes(m, "127e4032d2743a9cae5b79f5de3b3f25ff024d5eaa429e086d38b2ae4670b979")
    with np.load(io.BytesIO(read(folder / "trace.npz", hashes["trace.npz"])), allow_pickle=False) as trace:
        z = {
            k: trace[k]
            for k in (
                "t",
                "final_t",
                "xpos",
                "xquat",
                "qpos",
                "feed",
                "speed",
                "contact_step",
                "contact_geom",
                "contact_pos",
                "contact_frame",
                "contact_force",
            )
        }
    clock(z["t"], z["final_t"], report["steps"])
    check(
        np.array_equal(z["qpos"][:, 1:4], z["xpos"][:, 2]) and np.allclose(z["qpos"][:, 0], z["xpos"][:, 1, 1]),
        "rack clock",
    )
    speeds = np.column_stack((z["feed"], z["speed"]))
    travel = np.cumsum(speeds * 0.002, axis=0) - speeds * 0.002
    log = dict(
        report=pin,
        boxes=report["geoms"][:15],
        bounds_max_m=error,
        papers=[PAPERS[i] for i in ids],
        hashes=hashes,
        images=[],
    )
    for k in steps:
        pose = np.tile(np.eye(4), (len(m["name_body"]), 1, 1))
        pose[:, :3, 3] = z["xpos"][k]
        pose[:, :3, :3] = rot(z["xquat"][k])
        yield k, pose, m, meshes, visuals, log, z, dict(zip([0, *report["receivers"]], travel[k].tolist(), strict=True))


# Cuts are also batch boundaries. Frame 267 is the exclusive end, at simulated 44.5 s.
CUTS = (0, 36, 84, 126, 168, 192, 222, 246, 267)


def film_steps():
    return (np.arange(CUTS[-1]) * 250 + 1) // 3


def vertical(z, others, parcel=4):
    a, b = z["contact_geom"].T
    sign = ((b == parcel) & np.isin(a, others)).astype(int) - ((a == parcel) & np.isin(b, others)).astype(int)
    basis = z["contact_frame"].reshape(-1, 3, 3)
    fz = np.sum(basis[:, :, 2] * z["contact_force"][:, :3], axis=1) * sign
    return np.bincount(z["contact_step"], weights=fz, minlength=len(z["t"]))


def timeline(z, log):
    steps = film_steps()
    check(np.max(abs(z["t"][steps] - np.arange(len(steps)) / 6)) < 0.001, "frame alignment")
    fingers = vertical(z, [26, 28, 50, 52])
    support = vertical(z, [1])
    start, end = log["phases"]["settle"]
    check(np.all(fingers[start:end] < 0) and np.all(support[start:end] > 0), "residual force")
    last = int(np.flatnonzero(abs(fingers) > 1e-8)[-1])
    frames = []
    for j, step in enumerate(steps.tolist()):
        phase = next(k for k, (lo, hi) in log["phases"].items() if lo <= step < hi)
        frames.append(
            dict(
                frame=j,
                cut=int(np.searchsorted(CUTS, j, side="right")) - 1,
                step=step,
                t=float(z["t"][step]),
                phase=phase,
                travel=float(z["travel"][step]),
                finger_z=float(fingers[step]),
                support_z=float(support[step]),
            )
        )
    return dict(
        source=log["report"],
        fps=24,
        rate=4,
        frames=frames,
        last_finger_z_step=last,
        settle_z=[float(fingers[start:end].min()), float(fingers[start:end].max())],
    )


# Orthographic sensors, 1600 x 900. Optical axis points from eye toward target.
H03_WIDE = ((0, 0, 0.48), (1, -0.48, 0.44), 3.18)
H03_DETAIL = ((0, 0, 0.267), (0.69, -1, 0.31), 0.57)
H03_LAND = ((0, 0, 0.084), (0.69, -1, 0.31), 0.52)
H03_KEYS = (0, 3974, 4625, 5999, 7022, 7983, 8500, 8930, 8931, 10499, 11500, 12263, 12999, 14090, 14091, 14931, 15999)
# First two entries reproduce the archived t01 shots. Second pair is the corrected framing.
OLD_WIDE = {0: ((-0.34, 0, 0.42), (0.39, -1, 0.62), 2.75, 2.48), 6: ((0.10, 0, 0.32), (0.32, -1, 0.87), 1.88, 1.95)}
NEW_WIDE = {0: ((-0.46, 0, 0.49), (0.29, -1, 0.28), 3.18, 2.94), 6: ((-0.46, 0, 0.49), (0.29, -1, 0.28), 2.94, 3.18)}


def sensor(view):
    target, eye, width = view
    right = np.cross([0, 0, 1], eye)
    up = np.cross(eye, right)
    check(width > 0 and np.linalg.norm(right) > 0, "camera")
    basis = np.array([right, -up], float).T
    basis *= 1600 / width / np.linalg.norm(basis, axis=0)
    return np.array(target), basis


def margins(points):
    return np.stack(
        [points[..., 0].min(-1), 1600 - points[..., 0].max(-1), points[..., 1].min(-1), 900 - points[..., 1].max(-1)],
        axis=-1,
    )


def box_vertices(half):
    return np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * half


def envelope(data, view):
    poses, _, m, meshes, visuals, _ = data
    target, basis = sensor(view)
    result = np.full((len(poses), 4), np.inf)
    for g, key in {4: None, **visuals}.items():
        if key is None:
            corners = box_vertices(m["geom_size"][4])
        else:
            vertices = meshes[key][0]
            lo, hi = vertices.min(0), vertices.max(0)
            corners = box_vertices((hi - lo) / 2) + (lo + hi) / 2
        pose = poses[:, m["geom_bodyid"][g]]
        pixels = corners @ (pose[:, :3, :3] @ basis) + ((pose[:, :3, 3] - target) @ basis)[:, None, :] + [800, 450]
        result = np.minimum(result, margins(pixels))
    return result


def orientation(pose, view):
    target, basis = sensor(view)
    center = pose[:3, 3]
    normal = -pose[:3, 2]
    # Starts and tips are projected world points, not marks on the box.
    axis = np.array([0.0, -1.0, 0.0])

    def pixel(p):
        return ((p - target) @ basis + [800, 450]).tolist()

    return dict(
        bottom_world=normal.tolist(),
        up_error_deg=float(np.degrees(np.arccos(np.clip(normal[2], -1, 1)))),
        axis_world=axis.tolist(),
        axis_px=[pixel(center - 0.075 * axis), pixel(center + 0.075 * axis)],
        bottom_px=[pixel(center + 0.04 * normal), pixel(center + 0.08 * normal)],
    )


H03_REVIEW = (8500, 10499, 11500, 12263, 12999, 14090, 14091, 14931)


def handover_plan(data=None):
    if data is None:
        data = load_run(handover=True)
    poses, z, m, _, _, report = data
    wide = envelope(data, H03_WIDE)
    check(wide.min() > 90, "overview safe area")
    check(np.allclose(poses[0, 1, :3, 2], [0, 0, 1]), "initial bottom")
    report["overview_min_px"] = wide.min(0).tolist()
    report["views"] = dict(wide=H03_WIDE, detail=H03_DETAIL, land=H03_LAND)
    report["keys"] = []
    for i in H03_KEYS:
        view = "wide" if i in (0, 15999) else "land" if i < 5000 or i >= 14090 else "detail"
        row = orientation(poses[i, 1], report["views"][view])
        target, basis = sensor(report["views"][view])
        corners = box_vertices(m["geom_size"][4]) @ poses[i, 1, :3, :3].T + poses[i, 1, :3, 3]
        row["corners_px"] = ((corners - target) @ basis + [800, 450]).tolist()
        check(margins(np.array(row["corners_px"] + row["axis_px"] + row["bottom_px"])).min() > 60, "detail crop")
        row.update(step=i, t=float(z["t"][i]), view=view, wide_px=wide[i].tolist())
        report["keys"].append(row)
    return report


def transfer_projection():
    poses, _, m, meshes, visuals, report = load_run(True)
    rows = []
    for cut in OLD_WIDE:
        for j in range(CUTS[cut], CUTS[cut + 1]):
            step = int(film_steps()[j])
            u = (j - CUTS[cut]) / (CUTS[cut + 1] - CUTS[cut] - 1)
            row = dict(frame=j, step=step)
            for name, views in (("original", OLD_WIDE), ("corrected", NEW_WIDE)):
                target, eye, a, b = views[cut]
                center, basis = sensor((target, eye, a + (b - a) * u * u * (3 - 2 * u)))
                bounds = {}
                for g, key in {4: None, **visuals}.items():
                    v = meshes[key][0] if key else box_vertices(m["geom_size"][4])
                    pose = poses[step, m["geom_bodyid"][g]]
                    pixels = v @ (pose[:3, :3] @ basis) + (pose[:3, 3] - center) @ basis + [800, 450]
                    bounds[g] = margins(pixels)
                g = min(bounds, key=lambda k: bounds[k].min())
                row[name] = dict(
                    min_px=np.min(list(bounds.values()), axis=0).tolist(),
                    limiting=str(m["name_body"][m["geom_bodyid"][g]]),
                    geom=int(g),
                )
            check(min(row["corrected"]["min_px"]) > 90, "corrected crop")
            rows.append(row)
    return dict(source=report["report"], frames=rows)


def diagram(report):
    """Static diagnostic overlay isolated from any real material or sensor."""
    print('<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="850" viewBox="0 0 1200 850">')
    print('<rect width="1200" height="850" fill="#10202d"/>')
    print('<g font-family="sans-serif" fill="white" font-size="20">')
    print('<text x="32" y="38">H03　箱体正交投影　·　仅示方向，未计算遮挡</text>')
    print('<text x="32" y="72" fill="#64daef">青色虚线　计划轴 −Y</text>')
    print('<text x="365" y="72" fill="#ffc25e">橙色　原底面与实测外法向　·　角度为距朝上误差</text>')
    keys = [r for r in report["keys"] if r["step"] in H03_REVIEW]
    for j, r in enumerate(keys):
        x, y = 20 + 295 * (j % 4), 94 + 375 * (j // 4)
        print(f'<rect x="{x}" y="{y}" width="275" height="352" rx="10" fill="#1c3244"/>')
        print(f'<text x="{x + 16}" y="{y + 34}">#{r["step"]}　{r["t"]:.3f} s</text>')
        print(f'<text x="{x + 16}" y="{y + 324}" fill="#ffc25e">{r["up_error_deg"]:.3f}°</text>')
        points = np.array(r["corners_px"])
        center = points.mean(0)

        def point(p, center=center, x=x, y=y):
            a, b = (np.asarray(p) - center) * 0.39 + [x + 137, y + 167]
            return f"{a:.2f},{b:.2f}"

        for k in range(8):
            for bit in (1, 2, 4):
                if not k & bit:
                    pair = point(points[k]) + " " + point(points[k + bit])
                    print(f'<polyline points="{pair}" stroke="#b6cdd9" stroke-width="1.6"/>')
        bottom = " ".join(point(points[k]) for k in (0, 2, 6, 4))
        print(f'<polygon points="{bottom}" fill="#ffc25e" fill-opacity=".25" stroke="#ffc25e" stroke-width="3"/>')
        for key, color, dash in (("axis_px", "#64daef", "6 3"), ("bottom_px", "#ffc25e", "none")):
            a, b = map(np.array, r[key])
            v = (a - b) / np.linalg.norm(a - b)
            normal = np.array([-v[1], v[0]])
            print(f'<path d="M{point(a)} {point(b)}" stroke="{color}" stroke-width="3" stroke-dasharray="{dash}"/>')
            arrow = " ".join(point(p) for p in (b, b + 28 * v + 12 * normal, b + 28 * v - 12 * normal))
            print(f'<polygon points="{arrow}" fill="{color}"/>')
    print("</g></svg>")


def raster(vertices, faces, n):
    """Orthographic triangle depth at integer sample centres; positive z is toward camera."""
    tri = vertices[faces]
    left = np.ceil(tri[:, :, :2].min(1)).astype(int).clip(0, n)
    right = (np.floor(tri[:, :, :2].max(1)).astype(int) + 1).clip(0, n)
    span = right - left
    counts = span[:, 0] * span[:, 1]
    idx = np.repeat(np.arange(len(tri)), counts)
    offset = np.arange(len(idx)) - np.repeat(np.cumsum(counts) - counts, counts)
    x = left[idx, 0] + offset % span[idx, 0]
    y = left[idx, 1] + offset // span[idx, 0]
    a, b, c = tri.transpose(1, 0, 2)
    u, v = b - a, c - a
    det = u[:, 0] * v[:, 1] - v[:, 0] * u[:, 1]
    valid = abs(det) > 1e-12
    det[~valid] = 1
    dx, dy = x - a[idx, 0], y - a[idx, 1]
    r = (dx * v[idx, 1] - dy * v[idx, 0]) / det[idx]
    t = (dy * u[idx, 0] - dx * u[idx, 1]) / det[idx]
    ok = valid[idx] & (r >= -1e-9) & (t >= -1e-9) & (r + t <= 1 + 1e-9)
    depth = np.full((n, n), -np.inf)
    np.maximum.at(depth, (y[ok], x[ok]), (a[idx, 2] + r * u[idx, 2] + t * v[idx, 2])[ok])
    return depth


def silhouette(kind, size):
    if kind == 5:
        radius, half, _ = size
        count = 96
        theta = np.arange(count) * (2 * np.pi / count)
        ring = np.column_stack((radius * np.cos(theta), radius * np.sin(theta)))
        points = np.vstack([np.c_[ring, np.full(count, z)] for z in (-half, half)])
        faces = []
        for j in range(count):
            k = (j + 1) % count
            faces.extend([(j, k, j + count), (k, k + count, j + count)])
        for start in (0, count):
            faces.extend((start, start + j, start + j + 1) for j in range(1, count - 1))
        return points, faces
    check(kind == 6, "parcel shape")
    faces = []
    for a, b, c, d in ((0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)):
        faces.extend(((a, b, c), (a, c, d)))
    return box_vertices(size), faces


def blockage(data, i, eye, n=128, *, parcel=4, fixtures=False):
    poses, _, m, meshes, visuals, _ = data
    box = poses[i, m["geom_bodyid"][parcel]]
    check(not m["geom_pos"][parcel].any() and np.array_equal(m["geom_quat"][parcel], [1, 0, 0, 0]), "parcel offset")
    vertices, faces = silhouette(m["geom_type"][parcel], m["geom_size"][parcel])
    span = max(0.16, 2.1 * np.linalg.norm(vertices, axis=1).max())
    _, xy = sensor(((0, 0, 0), eye, span * 1600 / n))
    basis = np.column_stack([xy, np.array(eye) / np.linalg.norm(eye)])
    origin = np.array([(n - 1) / 2, (n - 1) / 2, 0])
    corners = vertices @ box[:3, :3].T @ basis + origin
    surface = raster(corners, faces, n)
    nearest = surface.copy()
    owner = np.zeros((n, n), int)
    for g, key in visuals.items():
        body = m["geom_bodyid"][g]
        pose = poses[i, body]
        verts, tri, _ = meshes[key]
        offset = (pose[:3, 3] - box[:3, 3]) @ basis + origin
        pts = verts @ (pose[:3, :3].T @ basis) + offset
        if (pts[:, :2].min(0) >= n).any() or (pts[:, :2].max(0) < 0).any() or pts[:, 2].max() < -span / 2:
            continue
        depth = raster(pts, tri, n)
        mask = (depth > nearest) & np.isfinite(surface)
        nearest[mask] = depth[mask]
        owner[mask] = body
    denominator = np.isfinite(surface).sum()
    check(denominator > 0, "empty projection")
    blocked = np.zeros_like(owner, dtype=bool)
    if fixtures:
        for g in range(parcel):
            check(m["geom_type"][g] == 6, "fixture shape")
            pose = poses[i, m["geom_bodyid"][g]]
            local, tri = silhouette(6, m["geom_size"][g])
            points = local @ rot(m["geom_quat"][g]).T + m["geom_pos"][g]
            offset = (pose[:3, 3] - box[:3, 3]) @ basis + origin
            pts = points @ (pose[:3, :3].T @ basis) + offset
            if (pts[:, :2].min(0) >= n).any() or (pts[:, :2].max(0) < 0).any() or pts[:, 2].max() < -span / 2:
                continue
            depth = raster(pts, tri, n)
            blocked |= (depth > surface) & np.isfinite(surface)

    right = [
        j
        for j, name in enumerate(m["name_body"])
        if name in ("right_link7", "right_gripper_link1", "right_gripper_link2")
    ]
    return dict(
        step=i,
        samples=int(denominator),
        hidden=float(np.count_nonzero((owner != 0) | blocked) / denominator),
        **({"fixture": float(blocked.sum() / denominator)} if fixtures else {}),
        wrist_and_fingers=float(np.isin(owner, right).sum() / denominator),
    )


def comparison():
    data = load_run(handover=True)
    return {
        label: [blockage(data, i, eye) for i in [*range(11500, 13000, 125), 12263, 12999]]
        for label, eye in (("old", H03_DETAIL[1]), ("reverse", (0.69, 1, 0.31)), ("oblique", OBLIQUE))
    }


H_CUTS = (0, 36, 72, 108, 132, 156, 169, 193, 216)
OBLIQUE = (1, 0.53, 0.4)


def h_steps():
    # One physical step per frame during the 24-frame contact detail.
    return np.r_[film_steps()[:169], np.arange(14083, 14107), 14107 + film_steps()[:23]]


def h_view(j):
    if j < 36:
        return H03_WIDE
    if j < 72:
        return ((0, 0, 0.176), (0.8, -1, 0.48), 1.15)
    if j < 132:
        u = float(np.clip((j - 108) / 17, 0, 1))
        u = u * u * (3 - 2 * u)
        eye = tuple((1 - u) * np.array(H03_DETAIL[1]) + u * np.array(OBLIQUE))
        return (H03_DETAIL[0], eye, 0.57)
    if j < 156:
        return (H03_DETAIL[0], OBLIQUE, 0.46)
    if j < 169:
        return ((0, 0, 0.16), OBLIQUE, 0.84)
    return (H03_LAND[0], OBLIQUE, 0.56)


def h_timeline(data):
    poses, z, m, _, _, report = data
    support = vertical(z, [0])
    upward = -poses[:, 1, 2, 2]
    check(np.flatnonzero(upward > 0)[0] == 11542, "bottom hemisphere")
    check(np.flatnonzero(support[13000:] > 0)[0] + 13000 == 14091, "return support")
    check(np.flatnonzero(upward >= np.cos(np.radians(5)))[0] == 12263, "bottom angle")
    frames = []
    for j, i in enumerate(h_steps().tolist()):
        view = h_view(j)
        target, basis = sensor(view)
        box = poses[i, 1]
        pixels = (box_vertices(m["geom_size"][4]) @ box[:3, :3].T + box[:3, 3] - target) @ basis + [800, 450]
        check(margins(pixels).min() > 70, "parcel crop")
        frames.append(
            dict(
                frame=j,
                step=i,
                t=float(z["t"][i]),
                view=view,
                travel=0.0,
                speed=0.048 if 169 <= j < 193 else 4,
                support_z=float(support[i]),
                **orientation(box, view),
            )
        )
    return dict(source=report["report"], fps=24, rate="variable", frames=frames)


# The two fixtures are independent. Each optical card is one still with a duration,
# never a synthesized sequence of physics samples.
J02_EDIT = {
    "single": ("B", 2050, 10273, 10937, 10946, 410),
    "conflict": ("Q", 1890, 10113, 10777, 10786, 405),
}
Q_DYE = (0.25, 0.091, 0.072)


def j02_samples(case):
    _, shot, first, stable, _, _ = J02_EDIT[case]
    cuts = (
        (0, 24, "inlet"),
        (shot, 24, "rack"),
        (shot + 3000, 20, "approach"),
        (shot + 5500, 24, "lift"),
        (shot + 7000, 24, "carry"),
        (first - 8, 24, "touch"),
        (first + 16, 16, "release"),
        (stable - 8, 24, "receive"),
        (stable + 16, 12, "settle"),
        (shot + 9551, 20, "retreat"),
        (shot + 12051, 12, "outlet"),
        (shot + 12801, 8, "destination"),
        (shot + 13301, 6, "stop"),
        (shot + 13550, 1, "end"),
    )
    for (a, count, shot_name), (b, _, _) in zip(cuts, cuts[1:], strict=False):
        if shot_name == "rack":
            yield a, "optical", 0, 36
        for j in range(count):
            yield a + (j * (b - a) + count // 2) // count, shot_name, (b - a) * 0.048 / count, 1
    yield cuts[-1][0], "stop", 0, 1


def j02_view(name, box):
    if name == "optical":
        return None
    if name in ("rack", "approach", "retreat", "destination", "stop"):
        return ((0.4, -0.30, 0.32), (1, -0.18, 1.25), 5.7)
    if name == "inlet":
        return (box, (0.45, -1, 0.85), 0.68)
    if name == "outlet":
        return ((0.35, 0, 0.06), (0.32, -1, 0.84), 0.92)
    if name in ("lift", "carry"):
        return (box, (1, 0.30, 0.55), 0.46)
    return ((0.20, 0, 0.042), (1, 0.30, 0.36), 0.43)


def j02_state(k, forces, case):
    _, _, first, stable, last, _ = J02_EDIT[case]
    belt, one, two = forces
    if k < first:
        return "尚未到接收带"
    if k == first:
        return "接收带首次承重"
    if k < stable:
        if belt > 0:
            return "再次承重 · 后续仍有断载" if k == first + 3 else "间歇承重"
        if one < 0 < two and one + two < 0:
            return "无带撑 · 指一向下、指二向上 · 合力向下"
        return "无带撑 · 指合力向下" if one + two < 0 else "无带撑"
    if k <= last:
        return "持续承重 · 尚在撤指"
    return "接收带独立承重"


def j02_layout(case, frame, texts):
    """Pixel positions in a 1920 × 1080 frame. Keep text outside the 1600 × 900 image."""
    lane, shot, first, stable, _, _ = J02_EDIT[case]
    k, name = frame["step"], frame["shot"]
    speed = frame["speed"]
    label = "01   单码件" if case == "single" else "02   双码件"
    phase = {
        "inlet": "进料",
        "optical": "同刻双镜回看",
        "rack": "空架对位",
        "approach": "右臂接近",
        "lift": "夹取",
        "carry": "转运",
        "touch": "落带观察",
        "release": "间歇接收",
        "receive": "撤指观察",
        "settle": "静置",
        "retreat": "退臂",
        "outlet": "送出",
        "destination": "送出去向",
        "stop": "末停",
    }[name]
    rate = f"{speed:.3f}×" if speed else ("原图定格" if name == "optical" else "末步")
    command = frame["command"]
    belt, one, two = frame["forces"]
    lines = [
        (38, 22, 34, "white", f"J02   /   {label}    ·    {phase}"),
        (875, 26, 28, "muted", f"仿真 {frame['t']:.3f} s     #{k}     {rate}"),
        (1630, 26, 25, "accent", "离线开发仿真"),
        (1630, 120, 24, "muted", "开发命令 · 开环指定道"),
        (1630, 163, 48, "accent", ("待指定" if not command else f"指定 {lane}")),
        (1630, 271, 22, "muted", "窄场读数" if k >= shot else "等待拍摄"),
        (1630, 460, 22, "muted", "对箱竖力    N   ↑ 为正"),
        (1630, 511, 26, "white", f"接收带   {belt:+.3f}"),
        (1630, 559, 26, "white", f"右指一   {one:+.3f}"),
        (1630, 607, 26, "white", f"右指二   {two:+.3f}"),
        (1630, 655, 26, "accent", f"指合力   {one + two:+.3f}"),
        (38, 1011, 28, "white", frame["state"]),
        (970, 1014, 23, "warn", "滑轨下界失败    /    未测 10 秒稳持    /    开发命令，非盲测"),
    ]
    if k >= shot:
        lines.extend((1630, 312 + i * 37, 25, "white", text) for i, text in enumerate(texts))
        if len(texts) > 1:
            lines.append((1630, 396, 21, "warn", "双码无唯一归属"))
    for i, (step, title) in enumerate(
        [(first, "首次承重"), (first + 2, "无带撑 · 指合力↓"), (first + 3, "再次承重"), (stable, "持续承重")]
    ):
        if k >= step:
            lines.append((1630, 745 + 58 * i, 21, "accent" if k == step else "muted", f"#{step}  {title}"))
    if name == "optical":
        lines.extend(
            [
                (30, 188, 25, "white", "广角  /  全幅缩览"),
                (830, 188, 25, "white", "窄场  /  中心裁切 2×"),
                (30, 800, 24, "muted", f"同一几何步   ·   回执 {frame['exposure_t']:.3f} s   ·   不计入物理耗时"),
            ]
        )
    return lines


def j02_edit(case):
    lane, shot, first, stable, last, gaps = J02_EDIT[case]
    _, _, m, _, _, log, z, _ = next(printed(case))
    n = len(z["t"])
    folder = ROOT / "sim/out/nero_printed/j02" / case / "trial"
    scans = json.loads(read(folder / "report.json", log["report"]))["scans"]
    texts = scans[0]["read"]["texts"]
    check(texts == scans[1]["read"]["texts"] and len(texts) == len(J02[case][2]), "printed reads")
    exposure = []
    for j in range(1, 5):
        name = f"frame{j}.npz"
        k = shot + (3000 if j > 2 else 0)
        with np.load(io.BytesIO(read(folder / name, log["hashes"][name])), allow_pickle=False) as a:
            check(a["t"] == z["t"][k + 1] and a["shot"] == j and a["rgb"].shape == (800, 1280, 3), "optical clock")
            exposure.append(dict(file=name, step=k, t=float(a["t"]), camera=str(a["camera"])))

    finger = 61 if case == "single" else 62
    ids = (log["boxes"].index("receive_" + lane), finger, finger + 2)
    forces = np.column_stack([vertical(z, [g], 14) for g in ids])
    belt = forces[:, 0]
    check(
        n == shot + 13551 and np.flatnonzero(belt > 0)[0] == first and np.flatnonzero(belt <= 0)[-1] + 1 == stable,
        "support boundary",
    )
    check(np.count_nonzero(belt[first:] <= 0) == gaps, "gap count")
    down = np.flatnonzero((np.arange(n) >= first) & (belt <= 0) & (forces[:, 1:].sum(axis=1) < 0))
    check(down.tolist() == [first + 2] and forces[first + 2, 1] < 0 < forces[first + 2, 2], "finger signs")
    check(belt[first + 3] > 0 and np.any(belt[first + 4 : stable] <= 0), "temporary return")
    a, b = z["contact_geom"].T
    touching = ((a == 14) & np.isin(b, ids[1:])) | ((b == 14) & np.isin(a, ids[1:]))
    check(z["contact_step"][touching].max() == last, "last finger")
    frames = []
    tick = 0
    for k, name, speed, count in j02_samples(case):
        center = z["xpos"][k, 2].tolist()
        rack = z["xpos"][k, 1, 1]
        view = j02_view(name, center)
        marks = {}
        bounds = None
        if view:
            target, basis = sensor(view)
            pixels = (box_vertices(m["geom_size"][14]) @ rot(z["xquat"][k, 2]).T + center - target) @ basis + [800, 450]
            check(margins(pixels).min() > 30, "parcel crop")
            bounds = [pixels.min(0).tolist(), pixels.max(0).tolist()]
            if name in ("rack", "approach", "retreat", "destination", "stop"):
                for g, letter in zip(range(4, 14, 2), "ABCDQ", strict=True):
                    xy = (m["geom_pos"][g] + [0.66, rack, 0.02] - target) @ basis + [800, 450]
                    check(np.all(xy > [32, 32]) and np.all(xy < [1568, 868]), "lane mark")
                    marks[letter] = xy.tolist()
        state = j02_state(k, forces[k], case)
        frames.append(
            dict(
                tick=tick,
                count=count,
                step=k,
                t=float(z["t"][k]),
                speed=speed,
                shot=name,
                view=view,
                bounds=bounds,
                lanes=marks,
                forces=forces[k].tolist(),
                state=state,
                command=lane if k > shot else None,
                exposure_t=float(z["t"][k + 1]) if name == "optical" else None,
            )
        )
        frame = frames[-1]
        frame["lines"] = j02_layout(case, frame, texts)
        if marks:
            frame["locator"] = (np.mean(bounds, axis=0)).tolist()
            check(min(np.linalg.norm(np.array(xy) - frame["locator"]) for xy in marks.values()) > 60, "marker overlap")
        tick += count
    return dict(
        case=case,
        exposure=exposure,
        report=log["report"],
        hashes=log["hashes"],
        ticks=tick,
        frames=frames,
        contact_start=first - 8,
        contact_columns=["belt_z", "finger1_z", "finger2_z"],
        contact_N=forces[first - 8 : last + 2].tolist(),
    )


def j02_plan():
    segments = [j02_edit(case) for case in J02_EDIT]
    tick = 0
    for segment in segments:
        segment["start_tick"] = tick
        tick += segment["ticks"]
    return dict(
        fps=24,
        ticks=tick,
        segments=segments,
        canvas=[1920, 1080],
        image_rect=[0, 84, 1600, 900],
        q_dye=Q_DYE,
        optical_rects=[[0, 242, 800, 500], [800, 242, 800, 500]],
        narrow_crop=[440, 275, 400, 250],
        colors=dict(white="#F4F8FA", accent="#6CE5D2", muted="#B2C5D1", warn="#FFC97B", background="#101E2A"),
    )


STATIC_RUNS = {
    "trial": "c9cb3cb68349721021c9b1946181b1798c04fb92c6682ec68843f59320aec97a",
    "normal": "16075e6f82c6599adde3c1d8b7e654822a559f8f69544a4665f27d011cd24ff0",
    "late": "e78615c6570c3b4e37a0c2a41ed54055e21a15f29a79f94e1c092bed0bd3248c",
    "brake": "9b4b3cf7ee000d524e78d175eac64886b88d3a6d24b859ea51de1160f731714f",
}


def static_run(case):
    pin = STATIC_RUNS[case]
    drum = case == "trial"
    folder = ROOT / "sim/out" / ("nero_round/r01" if drum else "nero_handover/h07") / case
    report = json.loads(read(folder / "report.json", pin))
    hashes = report["sha256"]
    with np.load(io.BytesIO(read(folder / "model.npz", hashes["model.npz"])), allow_pickle=False) as model:
        m = dict(model)
    meshes, visuals, error = stock_meshes(m, "127e4032d2743a9cae5b79f5de3b3f25ff024d5eaa429e086d38b2ae4670b979")
    with np.load(io.BytesIO(read(folder / "trace.npz", hashes["trace.npz"])), allow_pickle=False) as trace:
        z = {
            key: trace[key]
            for key in (
                "qpos",
                "qvel",
                "t",
                "final_qpos",
                "final_t",
                "xpos",
                "xquat",
                "contact_step",
                "contact_geom",
                "contact_force",
                "contact_frame",
            )
        }
        if drum:
            z.update(feed=trace["feed"], speed=trace["speed"])
    clock(z["t"], z["final_t"], report["steps"])
    names = list(m["name_body"])
    free = names.index("feed_000")
    check(m["body_jntadr"][free] == 0 and m["jnt_type"][0] == 0 and m["geom_bodyid"][4] == free, "free joint")
    check(
        m["geom_type"][4] == (5 if drum else 6)
        and np.array_equal(m["geom_size"][4], [0.03, 0.21, 0] if drum else [0.03, 0.05, 0.04]),
        "scale",
    )
    poses = fk(m, z["qpos"], free=free)
    ids = [names.index(name) for name in report.get("bodies", names)]
    delta = max(abs(poses[:, :, :3, 3][:, ids] - z["xpos"]).max(), abs(poses[:, ids, :3, :3] - rot(z["xquat"])).max())
    check(delta < 1e-9, "pose binding")
    return poses, z, m, meshes, visuals, dict(fk_error=float(delta), mesh_error=float(error), boxes=report["geoms"][:5])


def follow_view(pose, kind, size, eye):
    vertices, _ = silhouette(kind, size)
    _, basis = sensor(((0, 0, 0), eye, 1))
    span = np.ptp(vertices @ pose[:3, :3].T @ basis, axis=0)
    width = max(0.46, span[0] / 1240, span[1] / 650)
    return pose[:3, 3], eye, width


def follow_probe(case):
    eye = (1, 0.30, 0.55)
    g = 4
    if case in J02_EDIT:
        _, _, m, meshes, visuals, _, z, _ = next(printed(case))
        poses = np.tile(np.eye(4), (*z["xpos"].shape[:2], 1, 1))
        poses[:, :, :3, 3] = z["xpos"]
        poses[:, :, :3, :3] = rot(z["xquat"])
        g = 14
        data = poses, z, m, meshes, visuals, {}
        samples = [(k, name) for k, name, *_ in j02_samples(case) if name != "optical"][::6]
    else:
        data = static_run(case)
        poses, z, m = data[:3]
        if case == "trial":
            steps = [0, 2826, 6076, 6701, 8086, 11701, 12101, 13060, 13375, 14310, 16876, 18126]
            rotations = poses[:, 1, :3, :3]
            relative = rotations[:-1].transpose(0, 2, 1) @ rotations[1:]
            twist = np.arctan2(relative[:, 1, 0] - relative[:, 0, 1], relative[:, 0, 0] + relative[:, 1, 1])
            data[-1]["roll_rad"] = [float(twist[a:b].sum()) for a, b in [(0, 2826), (16876, 18126)]]
            check(np.max(abs(twist - z["qvel"][1:, 5] * 0.002)) < 1e-6, "roll clock")
        else:
            steps = [7541, 7800, 8000, 8151, 8468, 10499, 11500, 12263, 12999, 15870, 16863, len(poses) - 1]
        samples = [(k, None) for k in steps]
    body = m["geom_bodyid"][g]
    args = m["geom_type"][g], m["geom_size"][g]
    vertices, _ = silhouette(*args)
    rows = []
    for i, name in samples:
        pose = poses[i, body]
        previous = j02_view(name, pose[:3, 3]) if name else (pose[:3, 3], eye, 0.46)
        direction = (1, -0.25, 2) if case in ("normal", "late", "brake") and i < 9550 else eye
        follow = follow_view(pose, *args, direction)
        row = {"step": i, "width": float(follow[2])}
        for label, view in (("baseline", previous), ("follow", follow)):
            target, basis = sensor(view)
            px = (vertices @ pose[:3, :3].T + pose[:3, 3] - target) @ basis + [800, 450]
            hidden = blockage(data, i, view[1], 96, parcel=g)["hidden"]
            row[label] = [float(np.ptp(px, axis=0).min()), hidden, float(margins(px).min())]
        row["finger_margin"] = finger_edges(data, i, follow)
        rows.append(row)
    return dict(data[-1], rows=rows)


def finger_edges(data, i, view):
    poses, _, m, *_ = data
    tips = {}
    target, basis = sensor(view)
    for gid, key in data[4].items():
        joint = m["geom_bodyid"][gid]
        link = str(m["name_body"][joint])
        if "gripper_link" in link:
            hand = poses[i, joint]
            points = data[3][key][0] @ hand[:3, :3].T + hand[:3, 3]
            tips[link] = float(margins((points - target) @ basis + [800, 450]).min())
    check(len(tips) == 4, "finger binding")
    return tips


# Separate stills, never concatenated. H07 step 7800 has two optical axes.
REVIEW_STEPS = {
    "single": (854, 8175),
    "conflict": (709, 10115, 10777),
    "trial": (13060, 14309, 14310),
    "normal": (7800, 8151, 16863),
}
REVIEW_NOTES = {
    "single": "J02 单纸 · 开发指定 B · 滑轨下界失败",
    "conflict": "J02 双码 · 开发指定 Q · 滑轨下界失败，带撑有中断",
    "trial": "r01 裸筒 · 滑移超限，间歇再触，末态仍滚动",
    "normal": "H07 标称 · 滑移超限，锁停未松指，未独立放件",
}
LOW_EYE = (1, 0.30, 0.55)
HIGH_EYE = (1, -0.25, 2)


def camera_jump(before, after):
    if before is None:
        return None
    a, b = before[1], after[1]
    cosine = 1 if np.array_equal(a, b) else np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b))
    delta = np.asarray(after[0]) - before[0]
    return dict(
        angle=float(np.degrees(np.arccos(np.clip(cosine, -1, 1)))),
        zoom=max(before[2], after[2]) / min(before[2], after[2]),
        pan_px=float(np.linalg.norm(delta @ sensor(after)[1])),
    )


def audit_view(data, g, k, view, previous):
    m = data[2]
    pose = data[0][k, m["geom_bodyid"][g]]
    target, basis = sensor(view)
    pts = silhouette(m["geom_type"][g], m["geom_size"][g])[0]
    pixels = (pts @ pose[:3, :3].T + pose[:3, 3] - target) @ basis + [800, 450]
    result = blockage(data, k, view[1], 96, parcel=g, fixtures=True)
    tips = finger_edges(data, k, view)
    return dict(
        result,
        view=(target.tolist(), view[1], view[2]),
        jump=camera_jump(previous, view),
        short_px=float(np.ptp(pixels, axis=0).min()),
        margin_px=float(margins(pixels).min()),
        fingers=tips,
    )


def review_source(case):
    picks = REVIEW_STEPS[case]
    if case in J02_EDIT:
        edit = j02_edit(case)
        _, _, m, meshes, visuals, log, z, _ = next(printed(case))
        poses = np.tile(np.eye(4), (*z["xpos"].shape[:2], 1, 1))
        poses[:, :, :3, 3] = z["xpos"]
        poses[:, :, :3, :3] = rot(z["xquat"])
        data = poses, z, m, meshes, visuals, log
        frames = edit["frames"]
        g = 14
        check(sum(row["count"] for row in frames) == 275, "segment duration")
    else:
        data = static_run(case)
        poses, z, m = data[:3]
        g = 4
        frames = [dict(step=k, shot=case) for k in picks]
    return data, frames, g


def review_index(case, *, selected=False):
    data, frames, g = review_source(case)
    poses, z, m = data[:3]
    picks = REVIEW_STEPS[case]
    old = new = None
    rows = []
    for row in frames:
        k = row["step"]
        if selected and (k not in picks or row["shot"] == "optical"):
            continue
        if row["shot"] == "optical":
            rows.append(dict(step=k, tick=row["tick"], hold=row["count"], exposure_t=row["exposure_t"]))
            old = new = None
            continue
        center = poses[k, m["geom_bodyid"][g], :3, 3]
        width = 0.55 if case == "trial" else 0.46
        prior = row.get("view", (center, LOW_EYE, width))
        view = (center, HIGH_EYE if case == "normal" and k < 9550 else LOW_EYE, width)
        sampled = k in picks
        record = dict(
            step=k,
            t=float(z["t"][k]),
            shot=row["shot"],
            tick=row.get("tick"),
            pick=sampled,
            original=audit_view(data, g, k, prior, old),
            follow=audit_view(data, g, k, view, new),
        )
        if sampled:
            record["stills"] = ["original", "follow"] if case == "normal" and k == 7800 else ["follow"]
            ids = z["contact_geom"][z["contact_step"] == k]
            others = np.unique(ids[(ids == g).any(axis=1)])
            record["vertical_N"] = {str(j): float(vertical(z, [j], g)[k]) for j in others if j != g}
        rows.append(record)
        old, new = prior, view
    check(tuple(x["step"] for x in rows if x.get("pick")) == picks, "sample binding")
    result = dict(case=case, report=J02[case][0] if g == 14 else STATIC_RUNS[case], rows=rows)
    return (result, data) if selected else result


def parcel_depth(points, kind, size):
    """Signed inside distance for visual vertices in the recorded local parcel frame."""
    if kind == 5:
        return np.minimum(size[0] - np.linalg.norm(points[:, :2], axis=1), size[1] - abs(points[:, 2]))
    check(kind == 6, "parcel shape")
    return np.min(size - np.abs(points), axis=1)


def review_batch(case):
    result, data = review_index(case, selected=True)
    poses, z, m, meshes, visuals, log = data
    boxes = log["boxes"]
    g = len(boxes) - 1
    check(boxes[g] == "feed_000", "parcel name")
    if case in J02_EDIT:
        lanes = [0, 4, 6, 8, 10, 12]
        check([boxes[j] for j in lanes] == ["feed_belt", *["receive_" + letter for letter in "ABCDQ"]], "lanes")
        speeds = np.column_stack([z["feed"], z["speed"]])
    elif case == "trial":
        lanes = [0, 1]
        check(boxes[:2] == ["feed_belt", "receive_C"], "drum lanes")
        speeds = np.column_stack([z["feed"], z["speed"]])
    else:
        lanes = [0, 3]
        check(boxes[0] == "receive_C" and boxes[3] == "deck", "fixed deck")
        speeds = np.zeros((len(z["t"]), 2))
    check(speeds.shape == (len(z["t"]), len(lanes)) and np.isfinite(speeds).all(), "surface clock")
    travel = np.cumsum(speeds * 0.002, axis=0) - speeds * 0.002
    for row in result["rows"]:
        k = row["step"]
        pose = poses[k]
        parcel = pose[m["geom_bodyid"][g]]
        row["travel"] = dict(zip(lanes, travel[k].tolist(), strict=True))
        row["owners"] = {gid: str(m["name_body"][m["geom_bodyid"][int(gid)]]) for gid in row["vertical_N"]}
        fingers = {}
        for gid, key in visuals.items():
            body = m["geom_bodyid"][gid]
            name = str(m["name_body"][body])
            if "gripper_link" not in name:
                continue
            part = pose[body]
            points = meshes[key][0] @ part[:3, :3].T + part[:3, 3]
            local = (points - parcel[:3, 3]) @ parcel[:3, :3]
            fingers[name] = float(parcel_depth(local, m["geom_type"][g], m["geom_size"][g]).max())
        check(set(fingers) == {side + "_gripper_link" + i for side in ("left", "right") for i in "12"}, "finger owners")
        row["max_inside_m"] = fingers
        for mode in row["stills"]:
            info = row[mode]
            check(info["margin_px"] >= 64 and info["short_px"] >= 180 and info["fixture"] < 0.01, "view bounds")
            check(mode == "original" or info["hidden"] <= 0.25, "unexpected occlusion")
            check(abs(row["t"] - 0.002 * k) < 1e-9, "still time")
    return result, data


if __name__ == "__main__":
    import sys

    if sys.argv[1:] == ["review"]:
        for case in REVIEW_STEPS:
            print(json.dumps(review_index(case), allow_nan=False), flush=True)
    elif sys.argv[1:] == ["follow"]:
        print(json.dumps({case: follow_probe(case) for case in (*J02_EDIT, *STATIC_RUNS)}, allow_nan=False))
    elif sys.argv[1:] == ["j02_plan"]:
        print(json.dumps(j02_plan(), allow_nan=False, ensure_ascii=False, indent=1))
    elif sys.argv[1:] == ["hfilm"]:
        print(json.dumps(h_timeline(load_run(handover=True)), allow_nan=False, indent=1))
    elif sys.argv[1:] == ["occlusion"]:
        print(json.dumps(comparison(), allow_nan=False, indent=1))
    elif sys.argv[1:] == ["diagram"]:
        diagram(handover_plan())
    elif sys.argv[1:] == ["h03"]:
        print(json.dumps(handover_plan(), allow_nan=False, indent=1))
    elif sys.argv[1:] == ["projection"]:
        print(json.dumps(transfer_projection(), allow_nan=False, indent=1))
    elif sys.argv[1:] == ["film"]:
        _, record, _, _, _, report = load_run(True)
        print(json.dumps(timeline(record, report), allow_nan=False, indent=1))
    else:
        print(load_run()[-1])
