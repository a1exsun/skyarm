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


def clock(t, end):
    check(len(t) == 12750 and np.max(abs(t - np.arange(len(t)) * 0.002)) < 1e-9 and abs(end - 25.5) < 1e-9, "clock")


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
