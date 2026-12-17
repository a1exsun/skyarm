"""Offline NERO visual FK from the pinned left_parcel replay inputs."""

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


def fk(m, q):
    n = len(q)
    poses = np.tile(np.eye(4), (n, len(m["name_body"]), 1, 1))
    poses[:, 1, :3, 3] = q[:, :3]
    poses[:, 1, :3, :3] = rot(q[:, 3:7])
    check(not m["jnt_pos"].any(), "joint pivot")
    for b in range(2, poses.shape[1]):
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


def load_run():
    report = json.loads(read(RUN / "report.json", PIN))
    pins = report["sha256"]
    read(RUN / "scene.xml", pins["scene.xml"])
    with np.load(io.BytesIO(read(RUN / "model.npz", pins["model.npz"])), allow_pickle=False) as a:
        m = {k[5:]: a[k] for k in a.files if k.startswith("dual_")}
    with np.load(io.BytesIO(read(RUN / "trace.npz", pins["trace.npz"])), allow_pickle=False) as a:
        z = {
            k: a[k]
            for k in (
                "qpos",
                "t",
                "belt",
                "xpos",
                "xquat",
                "final_qpos",
                "final_t",
                "contact_step",
                "contact_geom",
                "contact_pos",
            )
        }
    clock(z["t"], z["final_t"])
    check(not z["belt"].any() and z["qpos"].shape == (12750, 25), "station")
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
    manifest = read(ROOT / "research/nero.sha256", report["stock_manifest_sha256"])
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
    audit = dict(report=PIN, hashes=pins, pose_max=float(err), bounds_max_m=max(errors), final_t=float(z["final_t"]))
    return poses, z, m, meshes, dict(zip(gids, [e.get("mesh") for e in visuals] * 2, strict=True)), audit


if __name__ == "__main__":
    print(load_run()[-1])
