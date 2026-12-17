"""Offline checks for two stock NERO arms. No model loading or state changes."""

import argparse
import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ORIGINAL = ROOT / "research/work/grip8e1/a/mujoco/agilex_arm/agilex_nero"
MANIFEST = ROOT / "research/nero.sha256"
WEIGHT = 0.18 * 9.81
DT = 0.002


def digest(path):
    if path.absolute() != path.resolve(strict=True):
        raise ValueError("symbolic link or noncanonical path")
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def stock():
    if digest(MANIFEST) != "127e4032d2743a9cae5b79f5de3b3f25ff024d5eaa429e086d38b2ae4670b979":
        raise ValueError("factory manifest")
    for line in MANIFEST.read_text().splitlines():
        expected, name = line.split()
        if digest(ORIGINAL / name) != expected:
            raise ValueError(name)
    return ET.parse(ORIGINAL / "nero_arm.xml").getroot()


def lower_clearance(pos, rotation, top, shape):
    z = rotation[:, 2]
    if shape == "box":
        radius = 0.03 * abs(z).sum(axis=1)
    elif shape == "cylinder":
        radius = 0.03 * (abs(z[:, 2]) + np.linalg.norm(z[:, :2], axis=1))
    else:
        raise ValueError("unsupported shape")
    return pos[:, 2] - top - radius


def world_wrench(basis, force, side):
    if (
        not np.isfinite(force).all()
        or not np.allclose(basis @ basis.transpose(0, 2, 1), np.eye(3), atol=1e-7, rtol=0)
        or not np.allclose(np.linalg.det(basis), 1, atol=1e-7, rtol=0)
    ):
        raise ValueError("contact basis")
    signed = basis * (2 * side - 1)[:, None, None]
    return np.einsum("ni,nij->nj", force[:, :3], signed), np.einsum("ni,nij->nj", force[:, 3:], signed)


def assess(start, clearance, position, relative, velocity, forces, grip, table, external, neighbor, depth):
    """SI arrays. Forces are signed world vectors on the piece, grip is inward compression."""
    stop = start + 5000
    n = len(position)
    if (
        start < 1
        or n < stop + 250
        or any(
            len(a) != n or not np.isfinite(a).all()
            for a in (clearance, position, relative, velocity, forces, grip, table, external, neighbor, depth)
        )
    ):
        raise ValueError("incomplete or nonfinite cycle")
    steady = slice(stop - 250, stop)
    hold = slice(start, stop)
    lift = forces[:, :, 2].sum(axis=1)
    slip = np.linalg.norm(relative[hold] - relative[start], axis=1)
    reset = np.linalg.norm(position[-250:, :2] - position[0, :2], axis=1)
    speed = np.linalg.norm(velocity[steady], axis=1)
    accel = np.linalg.norm(np.diff(velocity[stop - 251 : stop], axis=0), axis=1) / DT
    error = abs(lift[steady] / WEIGHT - 1)
    checks = dict(
        initial_support=bool((table[:start] > 0).any()),
        lifted=bool(clearance[hold].min() >= 0.02 and not table[hold].any()),
        both=bool((grip[hold] > 0).all()),
        stable=bool(speed.max() <= 0.005 and accel.max() <= 0.2),
        load=bool(error.max() <= 0.05),
        slip=bool(slip.max() <= 0.001),
        penetration=bool(depth.max() <= 0.001),
        external=not external.any(),
        neighbor=not neighbor.any(),
        returned=bool((table[-250:] > 0).all() and not forces[-250:].any() and reset.max() <= 0.01),
    )
    return dict(
        failures=[k for k, v in checks.items() if not v],
        min_clearance_mm=1000 * clearance[hold].min(),
        slip_mm=1000 * slip.max(),
        slip_peak_frame=start + int(slip.argmax()),
        return_mm=1000 * reset.max(),
        depth_mm=1000 * depth.max(),
        vertical_N=forces[steady, :, 2].mean(axis=0).tolist(),
        inward_N=grip[steady].mean(axis=0).tolist(),
        inward_difference_N=abs(grip[steady, 0] - grip[steady, 1]).max(),
        weight_error=error.max(),
        speed_mm_s=1000 * speed.max(),
        accel_m_s2=accel.max(),
    )


def rotations(q):
    if not np.allclose(np.linalg.norm(q, axis=1), 1, atol=1e-8, rtol=0):
        raise ValueError("nonunit quaternion")
    w, x, y, z = q.T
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
        axis=1,
    ).reshape(-1, 3, 3)


def check_model(root, center0=(0, 0, 0.0302), half=(0.03,) * 3, mass=0.18):
    """Allow only the minimal unassembled box fixture, without scene overrides."""
    if any(e.tag not in {"option", "worldbody", "compiler"} for e in root) or len(root.findall("worldbody")) != 1:
        raise ValueError("extra scene component")
    world = root.find("worldbody")
    if (
        not all(e.tag == "camera" and len(e) == 0 or e.tag in ("body", "geom") for e in world)
        or len(world.findall("body")) != 1
        or len(world.findall("geom")) != 1
    ):
        raise ValueError("unexpected support")
    if (
        len(root.findall("option")) != 1
        or root.find("option").attrib != {"timestep": "0.002"}
        or root.find("compiler") is not None
    ):
        raise ValueError("unexpected support")
    if len(root.find("option")) or any(len(g) for g in world.iter("geom")):
        raise ValueError("nested overrides")
    belt = world.find("geom")
    body = world.find("body")
    if (
        body.get("name") != "feed_000"
        or sorted(e.tag for e in body) != ["freejoint", "geom"]
        or body.find("freejoint").attrib != {"name": "feed_000_free"}
    ):
        raise ValueError("not free")
    piece = body.find("geom")
    for g, name in ((piece, "feed_000"), (belt, "feed_belt")):
        if (
            g.get("name") != name
            or g.get("type") != "box"
            or set(g.attrib) - {"name", "type", "pos", "size", "mass", "friction", "rgba"}
        ):
            raise ValueError("fixture shape or override")

    def vec(e, key):
        return np.fromstring(e.get(key, "0 0 0"), sep=" ")

    if (
        set(body.attrib) != {"pos", "name"}
        or not np.array_equal(vec(body, "pos"), center0)
        or not np.array_equal(vec(piece, "size"), half)
        or np.any(vec(piece, "pos"))
        or float(piece.get("mass", "0")) != mass
        or not np.array_equal(vec(piece, "friction"), [1, 0.005, 0.0001])
    ):
        raise ValueError("probe mismatch")
    center, size = vec(belt, "pos"), vec(belt, "size")
    if (
        not np.array_equal(size, [1, 0.36, 0.02])
        or not np.array_equal(center, [0, 0, -0.02])
        or not np.array_equal(vec(belt, "friction"), [1, 0.005, 0.0001])
        or size[1] != 0.36
        or size[2] <= 0
        or center[2] + size[2] != 0
        or (abs(np.array(center0[:2])) + half[:2] > size[:2]).any()
    ):
        raise ValueError("edge or gap")
    return size.tolist()


def contacts(n, steps, geoms, dist, basis, loads, labels, active, finger_rot, hold_start=5000):
    """Map collision body names to signed forces on the free item."""
    if (
        not np.isfinite(dist).all()
        or not np.isfinite(loads).all()
        or steps.dtype.kind not in "iu"
        or geoms.dtype.kind not in "iu"
        or (steps < 0).any()
        or (steps >= n).any()
        or (geoms < 0).any()
        or (geoms >= len(labels)).any()
    ):
        raise ValueError("contact indices")
    names = np.asarray(labels)[geoms]
    item = names == "feed_000"
    rows = item.any(axis=1)
    side = item[:, 1].astype(int)
    force, torque = world_wrench(basis, loads, side)
    other = names[np.arange(len(steps)), 1 - side]
    normals = basis[:, 0] * (2 * side - 1)[:, None]
    table = rows & (other == "feed_belt")
    allowed = table.copy()
    grips = np.zeros((n, 2))
    forces = np.zeros((n, 2, 3))
    for j in range(2):
        mask = rows & (other == f"{active}_gripper_link{j + 1}")
        ids = np.flatnonzero(mask)
        inward = -finger_rot[steps[ids], j, :, 2]
        ok = (inward * normals[ids]).sum(axis=1) >= np.cos(np.deg2rad(5))
        good = ids[ok]
        allowed[good] = True
        np.add.at(grips[:, j], steps[good], loads[good, 0] * (inward[ok] * normals[good]).sum(axis=1))
        np.add.at(forces[:, j], steps[good], force[good])

    def flag(mask):
        return np.bincount(steps[mask], minlength=n) > 0

    depth = np.zeros(n)
    np.maximum.at(depth, steps[rows], -dist[rows])
    support = np.zeros(n)
    np.add.at(support, steps[table], force[table, 2])
    invalid = rows & ~allowed
    hit_belt = (names == "feed_belt").any(axis=1) & ~rows
    neighboring = np.char.startswith(names, "feed_") & ~item & (names != "feed_belt")
    excluded = flag(invalid | hit_belt)
    excluded[hold_start : hold_start + 5000] |= flag(table)[hold_start : hold_start + 5000]
    excluded[-250:] |= flag(rows & ~table)[-250:]
    return (
        dict(
            grip=grips,
            forces=forces,
            table=support,
            depth=depth,
            external=excluded,
            neighbor=flag(neighboring.any(axis=1)),
        ),
        rows,
        force,
        torque,
    )


def same(actual, expected, name):
    if np.shape(actual) != np.shape(expected) or not np.allclose(actual, expected, rtol=1e-11, atol=1e-11):
        raise ValueError(name)


def compiled(z, mass=0.18, half=(0.03, 0.03, 0.03), mount=0.45, belt_half=1, second=False, transfer=False):
    """Compare each prefixed block with the sealed single-arm export, remapping object IDs."""
    one = {k[6:]: z[k] for k in z.files if k.startswith("stock_")}
    two = {k[5:]: z[k] for k in z.files if k.startswith("dual_")}
    if one.keys() != two.keys():
        raise ValueError("incomplete model")
    counts = {"body": (11, 22), "jnt": (9, 19), "dof": (9, 24), "actuator": (8, 16), "geom": (24, 50), "eq": (1, 2)}
    fixtures = 3 if transfer else 0
    if transfer:
        counts["geom"] = (24, 53)
        same(
            two["geom_pos"][:4],
            [[-9.955, 0, -0.02], [0.71, 0, -0.02], [0, 0.64, -0.425], [0, -0.64, -0.425]],
            "station",
        )
        same(two["geom_size"][1:4], [[0.60, 0.27, 0.02], [0.065, 0.065, 0.575], [0.065, 0.065, 0.575]], "receiver")
        same(two["geom_bodyid"][:4], np.zeros(4), "static station")
    extra = int(second)
    if second:
        for key, num in (("body", 1), ("geom", 1), ("jnt", 1), ("dof", 6)):
            a, b = counts[key]
            counts[key] = (a, b + num)
        same(two["geom_size"][2], [0.115, 0.085, 0.035], "second box")
        same(two["body_mass"][2], 0.55, "second mass")
        same(two["jnt_type"][1], 0, "second free")
        same(two["geom_bodyid"][2], 2, "second body")
    for key, n in counts.items():
        attr = dict(body="mass", jnt="axis", dof="damping", actuator="gainprm", geom="bodyid", eq="data")[key]
        if tuple(len(m[key + "_" + attr]) for m in (one, two)) != n:
            raise ValueError(key)
    same(two["geom_bodyid"][[0, 1 + fixtures]], [0, 1], "fixture IDs")
    same(two["geom_size"][[0, 1 + fixtures]], [[belt_half, 0.36, 0.02], list(half)], "fixture size")
    same(two["body_gravcomp"], np.zeros(22 + extra), "gravity compensation")
    same(two["body_mass"][1], mass, "parcel mass")
    same(two["body_inertia"][1], mass / 3 * (np.sum(np.square(half)) - np.square(half)), "parcel inertia")
    same(two["jnt_type"][0], 0, "parcel free")
    same(two["jnt_bodyid"][0], 1, "parcel body")
    factory = stock()
    bodies = factory.findall(".//worldbody//body")
    body_names = [b.get("name") for b in bodies]
    if list(one["name_body"][1:]) != body_names:
        raise ValueError("body mapping")
    for idx, b in enumerate(bodies, 1):
        inertial = b.find("inertial")
        if inertial is not None:
            same(one["body_mass"][idx], float(inertial.get("mass")), "stock mass")
            for field, attr in (("inertia", "diaginertia"), ("ipos", "pos"), ("iquat", "quat")):
                value = np.fromstring(inertial.get(attr), sep=" ")
                if attr == "quat":
                    value /= np.linalg.norm(value)
                same(one["body_" + field][idx], value, "stock inertia")
    joints = factory.findall(".//worldbody//joint")
    for key, attr in (("range", "range"), ("axis", "axis"), ("actfrcrange", "actuatorfrcrange")):
        same(one["jnt_" + key], [np.fromstring(j.get(attr), sep=" ") for j in joints], key)
    drives = factory.findall("actuator/position")
    kp = np.array([float(x.get("kp")) for x in drives])
    kv = np.array([float(x.get("kv")) for x in drives])
    same(one["actuator_gainprm"][:, 0], kp, "stock gain")
    same(one["actuator_biasprm"][:, 1:3], np.column_stack([-kp, -kv]), "stock damping")
    same(one["actuator_trnid"][:, 0], np.arange(8), "stock drives")
    same(one["dof_damping"], np.full(9, 0.5), "joint damping")
    same(one["dof_armature"], np.full(9, 0.005), "joint armature")
    same(one["dof_frictionloss"], [0.3] * 7 + [0, 0], "friction")
    same([one["eq_obj1id"][0], one["eq_obj2id"][0]], [8, 7], "coupled joints")
    excluded = [
        (body_names.index(e.get("body1")) + 1) * 65536 + body_names.index(e.get("body2")) + 1
        for e in factory.findall("contact/exclude")
    ]
    same(sorted(one["exclude_signature"]), sorted(excluded), "stock exclusions")
    same(one["eq_data"][0, :5], [0, -1, 0, 0, 0], "coupling")
    same(one["actuator_forcerange"], [[-100, 100]] * 7 + [[-10, 10]], "force limits")
    same(one["actuator_ctrlrange"], one["jnt_range"][:8], "inherited control ranges")
    same(one["actuator_forcelimited"], np.ones(8), "force clamps")
    same(one["eq_active0"], [1], "enabled coupling")
    same(one["actuator_ctrlrange"][-1], [0, 0.05], "finger travel")
    excludes = []
    fields = {
        "body": "mass inertia ipos iquat gravcomp",
        "jnt": "type axis pos range actfrcrange limited",
        "dof": "damping frictionloss armature",
        "geom": "type size pos quat contype conaffinity friction solref solimp",
        "actuator": "gainprm biasprm gear ctrllimited forcelimited ctrlrange forcerange trntype",
        "eq": "type active0 data solref solimp",
    }
    for idx, side in enumerate(("left", "right")):
        start = dict(
            body=2 + extra + 10 * idx,
            jnt=1 + extra + 9 * idx,
            dof=6 + 6 * extra + 9 * idx,
            geom=2 + fixtures + extra + 24 * idx,
            actuator=8 * idx,
            eq=idx,
        )
        for key, attrs in fields.items():
            first = int(key == "body")
            loc = slice(start[key], start[key] + counts[key][0] - first)
            for attr in attrs.split():
                name = key + "_" + attr
                same(two[name][loc], one[name][first:], name)
            if key in ("body", "jnt", "actuator"):
                name = "name_" + ("joint" if key == "jnt" else key)
                if list(two[name][loc]) != [side + "_" + x for x in one[name][first:]]:
                    raise ValueError(name)
        offset = start["body"] - 1
        for key in ("body_pos", "body_quat"):
            same(two[key][offset + 2 : offset + 11], one[key][2:], key)
        sign = 1 - 2 * idx
        same(two["body_pos"][offset + 1], [0, sign * mount, 0.15], "mount")
        same(two["body_quat"][offset + 1], np.array([1, 0, 0, sign]) / np.sqrt(2), "yaw")
        parent = one["body_parentid"][1:]
        same(two["body_parentid"][offset + 1 : offset + 11], np.where(parent, parent + offset, 0), "parent")
        for key in ("geom", "jnt", "dof"):
            name = key + "_bodyid"
            same(two[name][start[key] : start[key] + counts[key][0]], one[name] + offset, name)
        for key in ("eq_obj1id", "eq_obj2id"):
            same(two[key][idx], one[key][0] + start["jnt"], key)
        same(
            two["actuator_trnid"][8 * idx : 8 * idx + 8, 0], one["actuator_trnid"][:, 0] + start["jnt"], "drive linkage"
        )
        excludes.extend(one["exclude_signature"] + offset * 65537)
    same(sorted(two["exclude_signature"]), sorted(excludes), "collision exclusions")
    return two


def audit(folder):
    report = json.loads((folder / "report.json").read_text())
    name = report["run"]
    if (
        name not in ("base", "left", "right", "left_mu03", "left_parcel")
        or folder.name != name
        or report["stock_manifest_sha256"] != digest(MANIFEST)
    ):
        raise ValueError("run identity")
    for file in ("scene.xml", "trace.npz", "model.npz"):
        if digest(folder / file) != report["sha256"][file]:
            raise ValueError(file)
    root = ET.parse(folder / "scene.xml").getroot()
    slick = name == "left_mu03"
    parcel = name == "left_parcel"
    if slick or parcel:
        g = root.find("worldbody/body/geom")
        if g.attrib.pop("priority") != "1" or g.get("friction") != (".52 .003 .0001" if parcel else ".3 .005 .0001"):
            raise ValueError("friction control")
        if parcel and g.attrib.pop("solref") != ".004 1":
            raise ValueError("parcel solref")
        g.set("friction", "1 .005 .0001")
    check_model(root)
    with np.load(folder / "model.npz", allow_pickle=False) as data:
        m = compiled(data)
    with np.load(folder / "trace.npz", allow_pickle=False) as data:
        d = dict(data)
    idle = name == "base"
    n = 8500 if idle else 12750
    same(m["geom_priority"][:2], [0, int(parcel or slick)], "priority")
    same(
        m["geom_friction"][1],
        [0.52, 0.003, 0.0001] if parcel else [0.3 if slick else 1, 0.005, 0.0001],
        "compiled friction",
    )
    same(m["geom_solref"][1], [0.004 if parcel else 0.02, 1], "compiled solref")
    same(d["t"], np.arange(n) * DT, "clock")
    if not all(np.isfinite(a).all() for a in d.values()):
        raise ValueError("nonfinite")
    q, v, u = d["qpos"], d["qvel"], d["ctrl"]
    same(q[0], np.r_[0, 0, 0.0302, 1, 0, 0, 0, np.zeros(18)], "initial")
    same(v[0], np.zeros(24), "initial velocity")
    same(np.diff(q[:, :3], axis=0), DT * v[1:, :3], "translation")
    same(np.diff(q[:, 7:], axis=0), DT * v[1:, 6:], "joint timing")
    same(m["jnt_qposadr"], np.r_[0, 7:25], "joint addresses")
    same(m["jnt_dofadr"], np.r_[0, 6:24], "velocity addresses")
    bounds = m["actuator_ctrlrange"]
    if ((u < bounds[:, 0]) | (u > bounds[:, 1])).any():
        raise ValueError("control limit")
    ids = m["actuator_trnid"][:, 0]
    predicted = (u - q[:, m["jnt_qposadr"][ids]]) * m["actuator_gainprm"][:, 0] + v[:, m["jnt_dofadr"][ids]] * m[
        "actuator_biasprm"
    ][:, 2]
    same(d["actuator_force"], np.clip(predicted, *m["actuator_forcerange"].T), "actuator force")
    bodies = ["feed_000"] + [
        s + "_" + b for s in ("left", "right") for b in ("link7", "gripper_link1", "gripper_link2")
    ]
    if bodies != report["bodies"]:
        raise ValueError("pose mapping")
    x = d["xpos"]
    pos = x[:, 0]
    same(pos, q[:, :3], "box pose")
    same(d["xquat"][:, 0], q[:, 3:7], "box orientation")
    rot = rotations(q[:, 3:7])
    labels = m["name_body"][m["geom_bodyid"]].tolist()
    labels[0] = "feed_belt"
    steps = d["contact_step"]
    pairs = d["contact_geom"]
    if not len(steps) or steps.min() == 0 or np.diff(steps).min() < 0:
        raise ValueError("missing contacts or initial collision")
    active = "right" if name == "right" else "left"
    hand = 4 if active == "right" else 1
    finger_rot = np.stack([rotations(d["xquat"][:, hand + i]) for i in (1, 2)], axis=1)
    trace, rows, force, torque = contacts(
        n,
        steps,
        pairs,
        d["contact_dist"],
        d["contact_frame"].reshape(-1, 3, 3),
        d["contact_force"],
        labels,
        active,
        finger_rot,
    )
    if (m["geom_contype"][pairs] == 0).any():
        raise ValueError("visual geometry")
    mu = np.unique(d["contact_friction"][rows, :2])
    same(mu, [0.52 if parcel else 0.3 if slick else 1], "friction")
    total = np.zeros((n, 3))
    moment = np.zeros_like(total)
    np.add.at(total, steps[rows], force[rows])
    np.add.at(moment, steps[rows], torque[rows] + np.cross(d["contact_pos"][rows] - pos[steps[rows]], force[rows]))
    total[:, 2] -= WEIGHT
    angular = 0.000108 * np.einsum("tij,tj->ti", rot, v[:, 3:6])

    def balance(p, f):
        return np.linalg.norm(np.diff(p, axis=0) - DT * f[:-1], axis=1).max()

    result = dict(
        report_sha256=digest(folder / "report.json"),
        inputs=report["sha256"],
        frames=n,
        warnings=report["warnings"],
        iteration_peak=int(d["niter"].max()),
        friction=mu.tolist(),
        contacts=np.unique(pairs, axis=0).tolist(),
        coupling_peak_mm=(1000 * abs(q[:, [14, 23]] + q[:, [15, 24]]).max(axis=0)).tolist(),
        gripper_peak_N=abs(d["actuator_force"][:, [7, 15]]).max(axis=0).tolist(),
        linear_error_Ns=balance(0.18 * v[:, :3], total),
        angular_error_Nms=balance(angular, moment),
    )
    if idle:
        result["idle_only"] = True
        return result
    ends = [0, 3, 5, 6.5, 8, 10, 20, 22, 23.5, 25, 25.5]
    if [r[:3] for r in report["phases"]] != [
        [label, ends[j], ends[j + 1]]
        for j, label in enumerate("ready hover reach close raise hold lower release retreat rest".split())
    ]:
        raise ValueError("phase windows")
    relative = np.einsum("tji,tj->ti", rotations(d["xquat"][:, hand]), pos - x[:, hand])
    clearance = lower_clearance(pos, rot, 0, "box")
    result.update(assess(5000, clearance, pos, relative, v[:, :3], **trace))
    grip_start = 23 if active == "right" else 14
    landed = np.flatnonzero((trace["table"] > 0) & (np.arange(n) >= 10000))
    let_go = np.flatnonzero((trace["grip"] > 0).any(axis=1))
    times = d["t"][7500:10000]
    centered = times - times.mean()
    slope = 1000 * (centered @ relative[7500:10000]) / (centered @ centered)
    result.update(
        second_half_link7_mm_s=slope.tolist(),
        second_half_world_z_mm_s=1000 * (centered @ pos[7500:10000, 2]) / (centered @ centered),
        hold_coupling_mm=1000 * abs(q[5000:10000, grip_start : grip_start + 2].sum(axis=1)).max(),
        slip_local_mm=(1000 * (relative[9999] - relative[5000])).tolist(),
        land_s=DT * landed[0] if len(landed) else None,
        last_grip_s=DT * let_go[-1] if len(let_go) else None,
        final_offset_mm=(1000 * (pos[-1] - pos[0])).tolist(),
        peak_clearance_mm=1000 * clearance.max(),
        supported_hold_steps=int(np.count_nonzero(trace["table"][5000:10000])),
        both_hold_steps=int((trace["grip"][5000:10000] > 0).all(axis=1).sum()),
        external_steps=int(trace["external"].sum()),
        return_N=trace["table"][-250:].mean(),
        neighbor_tested=False,
    )
    if not len(landed) or not len(let_go) or landed[0] > let_go[-1]:
        result["failures"].append("released_before_support")
    if result["warnings"] or result["iteration_peak"] >= 100:
        result["failures"].append("solver")
    return result


def tip_face(local, normal):
    """Distance from the finger-side witness to the closed +y end rectangle, SI."""
    offset = local - np.clip(local, [-0.01, 0, 0], [0.01, 0, 0.007])
    return (np.linalg.norm(offset, axis=-1) <= 0.001) & (normal[..., 1] >= np.cos(np.deg2rad(5)))


def press_motion(x, r, half):
    """Ordered bodies: box, left wrist and fingers, right wrist and fingers."""
    box = x[:, 0]
    turns = r[:, 0]
    fingers = [2, 3, 5, 6]
    wrists = [1, 4]
    ends = x[:, fingers] + 0.0035 * r[:, fingers][..., 2]
    local = np.einsum("tji,tfj->tfi", turns, ends - box[:, None])
    wrist = np.einsum("twji,twj->twi", r[:, wrists], box[:, None] - x[:, wrists])
    relative = np.concatenate([local, wrist], axis=1)
    return dict(
        relative=relative,
        ends=ends,
        bottom=box[:, 2] - abs(turns[:, 2]) @ half,
        tilt=np.rad2deg(np.arccos(np.clip(turns[:, 2, 2], -1, 1))),
        rail_angle=np.rad2deg(np.arcsin(np.clip(abs(r[:, fingers, 2, 2]), 0, 1))),
        orientation=r[:, wrists].transpose(0, 1, 3, 2) @ turns[:, None],
    )


def hold_metrics(motion, box, normal, vertical, belt, velocity, weight, start, stop):
    hold = slice(start, stop)
    steady = slice(stop - 250, stop)
    drift = motion["relative"][hold] - motion["relative"][start]
    slip = 1000 * np.linalg.norm(drift, axis=2).max(axis=0)
    attitude = motion["orientation"][hold] @ motion["orientation"][start].transpose(0, 2, 1)
    angle = np.rad2deg(np.arccos(np.clip((np.trace(attitude, axis1=2, axis2=3) - 1) / 2, -1, 1)))
    height = motion["bottom"][hold]
    tilt = motion["tilt"][hold]
    speed = np.linalg.norm(velocity[steady], axis=1).max()
    accel = np.linalg.norm(np.diff(velocity[stop - 251 : stop], axis=0), axis=1).max() / DT
    load = abs(vertical[steady].sum(axis=1) / weight - 1).max()
    four = (normal[hold] > 0).all(axis=1)
    sides = vertical[hold].reshape(-1, 2, 2).sum(axis=2)
    checks = dict(
        four_tips=four.all(),
        unsupported=not belt[hold].any(),
        both_lifting=(sides > 0).all(),
        clearance=height.min() >= 0.1,
        tilt=tilt.max() <= 5,
        slip=slip.max() <= 1,
        steady=speed <= 0.005 and accel <= 0.2,
        weight=load <= 0.05,
    )
    return dict(
        failed=[k for k, v in checks.items() if not v],
        tip_wrist_mm=slip.tolist(),
        world_drift_mm=1000 * np.linalg.norm(box[hold] - box[start], axis=1).max(),
        relative_angle_deg=angle.max(axis=0).tolist(),
        tilt_deg=tilt.max(),
        min_height_mm=1000 * height.min(),
        min_rise_mm=1000 * (height.min() - motion["bottom"][0]),
        four_steps=int(four.sum()),
        full_steps=int((four & ~belt[hold] & (height >= 0.1) & (sides > 0).all(axis=1)).sum()),
        speed_mm_s=1000 * speed,
        accel_m_s2=accel,
        weight_error=load,
        normal_N=normal[steady].mean(axis=0).tolist(),
        vertical_N=vertical[steady].mean(axis=0).tolist(),
        rail_deg=motion["rail_angle"][hold].max(axis=0).tolist(),
        tip_height_mm=(1000 * motion["ends"][start, :, 2]).tolist(),
    )


def return_metrics(bottom, depth, box, normal, support, robot, velocity, stop, weight):
    squeeze = (normal.reshape(-1, 2, 2).sum(axis=2) > 0).all(axis=1)
    loss = np.flatnonzero(~squeeze[stop:])
    release = stop + int(loss[0]) if len(loss) and squeeze[stop - 1] else None
    drop = max(0.0, 1000 * bottom[release]) if release is not None else None
    terminal = slice(-250, None)
    offset = 1000 * np.linalg.norm(box[terminal, :2] - box[0, :2], axis=1).max()
    peak = 1000 * max(0.0, depth.max(), -bottom.min())
    stable = (
        not robot[terminal].any()
        and (support[terminal] > 0).all()
        and np.linalg.norm(velocity[terminal], axis=1).max() <= 0.005
    )
    checks = dict(penetration=peak <= 1, release=drop is not None and drop <= 10, rest=stable and offset <= 10)
    return dict(
        failed=[k for k, v in checks.items() if not v],
        release_frame=release,
        drop_mm=drop,
        peak_mm=peak,
        return_penetration_mm=1000 * max(0.0, depth[stop:].max(), -bottom[stop:].min()),
        offset_mm=offset,
        rest_support_ratio=support[terminal].mean() / weight,
    )


def press_loads(d, x, r):
    n = len(x)
    t, g = d["contact_step"], d["contact_geom"]
    if (
        not len(t)
        or t.dtype.kind != "i"
        or g.dtype.kind != "i"
        or t.min() <= 0
        or t.max() >= n
        or np.any(np.diff(t) < 0)
        or g.min() < 0
        or g.max() >= 50
        or np.any(g[:, 0] == g[:, 1])
    ):
        raise ValueError("contact identity")
    rows = (g == 1).any(axis=1)
    side = (g[:, 1] == 1).astype(int)
    other = g[np.arange(len(t)), 1 - side]
    basis = d["contact_frame"].reshape(-1, 3, 3)
    load = d["contact_force"]
    if (load[:, 0] < -1e-10).any():
        raise ValueError("negative normal")
    f, tau = world_wrench(basis, load, side)
    normal = basis[:, 0] * (2 * side - 1)[:, None]
    p = d["contact_pos"]
    torque = tau + np.cross(p - x[t, 0], f)
    total = np.zeros((n, 3))
    moment = np.zeros_like(total)
    np.add.at(total, t[rows], f[rows])
    np.add.at(moment, t[rows], torque[rows])
    belt = rows & (other == 0)
    support = np.zeros(n)
    np.add.at(support, t[belt], f[belt, 2])
    push = np.zeros((n, 4))
    lift = np.zeros_like(push)
    ok = belt.copy()
    for i, (geom, body) in enumerate(zip((23, 25, 47, 49), (2, 3, 5, 6), strict=True)):
        idx = np.flatnonzero(rows & (other == geom))
        step = t[idx]
        inv = r[step, body].transpose(0, 2, 1)
        local = p[idx] - normal[idx] * d["contact_dist"][idx, None] / 2 - x[step, body]
        face = tip_face(np.einsum("nij,nj->ni", inv, local), np.einsum("nij,nj->ni", inv, normal[idx]))
        valid = idx[face & (normal[idx, 1] * (-1 if i < 2 else 1) > 0)]
        ok[valid] = True
        np.add.at(push[:, i], t[valid], load[valid, 0])
        np.add.at(lift[:, i], t[valid], f[valid, 2])
    left = rows & (other >= 2) & (other < 26)
    left_load = np.zeros(n)
    np.add.at(left_load, t[left], np.linalg.norm(f[left], axis=1))
    robot_force = np.zeros_like(total)
    np.add.at(robot_force, t[rows & ~belt], f[rows & ~belt])
    return dict(
        left_load=left_load,
        robot_force=robot_force,
        push=push,
        lift=lift,
        total=total,
        moment=moment,
        support=support,
        belt=np.bincount(t[belt], minlength=n) > 0,
        robot=np.bincount(t[rows & ~belt], minlength=n) > 0,
        forbidden=np.unique(g[~ok], axis=0).tolist(),
        bad_rows=int((~ok).sum()),
        mu=np.unique(d["contact_friction"][rows, :2]).tolist(),
    )


def press_audit(folder):
    report = json.loads((folder / "report.json").read_text())
    name = folder.name
    mu = {
        "b7_mu052": 0.52,
        "b7_mu03": 0.3,
        "b7_mu06": 0.6,
        "b7_withdraw": 0.52,
        "b7_nopress": 0.52,
        "large_mu052": 0.52,
    }[name]
    if report["run"] != name or report["stock_manifest_sha256"] != digest(MANIFEST):
        raise ValueError("identity")
    for file in ("scene.xml", "trace.npz", "model.npz"):
        if digest(folder / file) != report["sha256"][file]:
            raise ValueError(file)
    large = name == "large_mu052"
    withdraw = name == "b7_withdraw"
    half = np.array([0.2, 0.145, 0.07] if large else [0.175, 0.125, 0.1])
    mass = 1.1 if large else 2.5
    center = [0.3, 0, 0.0702 if large else 0.1002]
    root = ET.parse(folder / "scene.xml").getroot()
    geom = root.find("worldbody/body/geom")
    if (
        geom.attrib.pop("priority") != "1"
        or geom.attrib.pop("solref") != ".004 1"
        or geom.get("friction") != f"{mu} .003 .0001"
    ):
        raise ValueError("material")
    geom.set("friction", "1 .005 .0001")
    check_model(root, center, half, mass)
    with np.load(folder / "model.npz", allow_pickle=False) as model:
        m = compiled(model, mass, half)
    same(m["geom_friction"][1], [mu, 0.003, 0.0001], "material")
    same(m["geom_priority"][:2], [0, 1], "priority")
    same(m["geom_solref"][1], [0.004, 1], "contact")
    if report["bodies"] != ["feed_000", *m["name_body"][m["geom_bodyid"][[21, 23, 25, 45, 47, 49]]]]:
        raise ValueError("body mapping")
    with np.load(folder / "trace.npz", allow_pickle=False) as data:
        d = dict(data)
    if not all(np.isfinite(a).all() for a in d.values()):
        raise ValueError("nonfinite")
    start, stop, n = 6250, 7750 if withdraw else 11250, 9000 if withdraw else 15250
    same(d["t"], np.arange(n) * DT, "time")
    same(d["final_t"], n * DT, "end")
    same(d["belt"], np.zeros((n, 6)), "belt")
    q = np.vstack([d["qpos"], d["final_qpos"]])
    v = np.vstack([d["qvel"], d["final_qvel"]])
    same(q[0], np.r_[center, 1, np.zeros(21)], "initial")
    same(v[0], np.zeros(24), "initial velocity")
    same(np.diff(q[:, :3], axis=0), DT * v[1:, :3], "translation")
    same(np.diff(q[:, 7:], axis=0), DT * v[1:, 6:], "joint timing")
    x = d["xpos"]
    same(x[:, 0], q[:-1, :3], "position")
    same(d["xquat"][:, 0], q[:-1, 3:7], "orientation")
    r = rotations(d["xquat"].reshape(-1, 4)).reshape(n, 7, 3, 3)
    ctrl = d["ctrl"]
    same(ctrl, np.clip(ctrl, *m["actuator_ctrlrange"].T), "control")
    same(ctrl[:, [7, 15]], np.full((n, 2), 0.05), "open")
    ids = m["actuator_trnid"][:, 0]
    command = (ctrl - q[:-1, m["jnt_qposadr"][ids]]) * m["actuator_gainprm"][:, 0] + v[:-1, m["jnt_dofadr"][ids]] * m[
        "actuator_biasprm"
    ][:, 2]
    same(d["actuator_force"], np.clip(command, *m["actuator_forcerange"].T), "drive")
    peaks = abs(d["actuator_force"]).max(axis=0).reshape(2, 8)
    rail = q[:, [14, 15, 23, 24]] * [1, -1, 1, -1]
    loads = press_loads(d, x, r)
    weight = mass * 9.81
    force = loads["total"] - [0, 0, weight]
    impulse = np.diff(v[:, :3], axis=0) * mass - DT * force
    turns = rotations(q[:, 3:7])
    h = np.einsum("tij,tj->ti", turns, v[:, 3:6] * m["body_inertia"][1])
    angular = np.diff(h, axis=0) - DT * loads["moment"]
    local_tau = np.einsum("tji,tj->ti", turns[:-1], loads["moment"])
    constraint = np.column_stack((loads["total"], local_tau))
    same(d["qfrc_constraint"][:, :6], constraint, "free joint wrench")
    omega = v[:, 3:6]
    inertia = m["body_inertia"][1]
    discrete = np.diff(omega, axis=0) * inertia + DT * (np.cross(omega[:-1], omega[:-1] * inertia) - local_tau)
    dp = np.linalg.norm(impulse, axis=1).max()
    dh = np.linalg.norm(angular, axis=1).max()
    motion = press_motion(x, r, half)
    push = loads["push"]
    arms = push.reshape(n, 2, 2).sum(axis=2)
    hold = hold_metrics(motion, x[:, 0], push, loads["lift"], loads["belt"], v[:-1, :3], weight, start, stop)
    depth = np.zeros(n)
    np.maximum.at(depth, d["contact_step"], -d["contact_dist"])
    end = return_metrics(
        motion["bottom"], depth, x[:, 0], push, loads["support"], loads["robot"], v[:-1, :3], stop, weight
    )
    fail = hold["failed"] + end["failed"]
    if loads["bad_rows"] or loads["mu"] != [mu]:
        fail.append("contact")
    if dp > 1e-6 or dh > 1e-5 or np.linalg.norm(discrete, axis=1).max() > 1e-5:
        fail.append("balance")
    if report["warnings"] or d["niter"].max() >= 100:
        fail.append("solver")
    if withdraw or name == "b7_nopress":
        fail.append("control_only")
    out = dict(
        report_sha256=digest(folder / "report.json"),
        inputs=report["sha256"],
        frames=n,
        warnings=report["warnings"],
        hold=hold,
        release=end,
        failures=fail,
        mu=loads["mu"],
        forbidden=loads["forbidden"],
        bad_rows=loads["bad_rows"],
        dp_Ns=dp,
        dh_Nms=dh,
        torque_Nm=peaks[:, :7].tolist(),
        grip_N=peaks[:, 7].tolist(),
        rail_over_mm=(1000 * abs(rail - rail.clip(0, 0.05)).max(axis=0)).tolist(),
        rail_constraint_N=abs(d["qfrc_constraint"][:, [13, 14, 22, 23]]).max(axis=0).tolist(),
        hold_arm_mean_N=arms[start:stop].mean(axis=0).tolist(),
        hold_arm_min_N=arms[start:stop].min(axis=0).tolist(),
        hold_arm_max_N=arms[start:stop].max(axis=0).tolist(),
        terminal_speed_mm_s=1000 * np.linalg.norm(v[-251:, :3], axis=1).max(),
    )
    second = slice((start + stop) // 2, stop)
    times = d["t"][second]
    times = times - times.mean()
    vz = np.column_stack(
        (
            x[second, 0, 2],
            x[second, 0, 2, None] - x[second][:, [1, 4], 2],
            x[second, 0, 2, None] - motion["ends"][second, :, 2],
        )
    )
    out["second_half_z_mm_s"] = (1000 * (times @ vz) / (times @ times)).tolist()
    out["second_half_tilt_deg"] = motion["tilt"][second].max()
    excess = abs(rail - rail.clip(0, 0.05))
    out.update(
        rail_peak_frame=excess.argmax(axis=0).tolist(),
        hold_over_mm=(1000 * excess[start:stop].max(axis=0)).tolist(),
        discrete_Nms=np.linalg.norm(discrete, axis=1).max(),
        peak_moment_Nm=np.linalg.norm(loads["moment"], axis=1).max(),
        lift_peak_N=loads["robot_force"][:, 2].max(),
        hold_belt_steps=int(loads["belt"][start:stop].sum()),
        max_bottom_mm=1000 * motion["bottom"].max(),
        last_touch_mm=1000 * motion["bottom"][np.flatnonzero(loads["robot"])[-1]] if loads["robot"].any() else None,
        solver_peak=int(d["niter"].max()),
    )
    if withdraw or name == "b7_nopress":
        base = folder.parent / "b7_mu052"
        ref = json.loads((base / "report.json").read_text())
        if digest(base / "trace.npz") != ref["sha256"]["trace.npz"] or any(
            report["sha256"][k] != ref["sha256"][k] for k in ("scene.xml", "model.npz")
        ):
            raise ValueError("control reference")
        cut = 7750 if withdraw else 3500
        with np.load(base / "trace.npz", allow_pickle=False) as original:
            for key in ("qpos", "qvel", "ctrl", "xpos", "xquat"):
                count = cut + int(key != "ctrl")
                if not np.array_equal(original[key][:count], d[key][:count]):
                    raise ValueError("prefix")
            if not withdraw:
                same(d["goal"], original["goal"], "no pressure path")
                same(d["carry"], original["carry"], "no pressure load")
                same(d["press"], np.zeros((n, 2)), "no pressure")
            else:
                same(ctrl[:, 8:], original["ctrl"][:n, 8:], "right arm")
        out["prefix_steps"] = cut
        out["reference_trace"] = ref["sha256"]["trace.npz"]
    if withdraw:
        out["after_left_all_N"] = loads["left_load"][8000:].max()
        out["last_robot_frame"] = int(np.flatnonzero(loads["robot"])[-1]) if loads["robot"].any() else None
        land = np.flatnonzero(loads["support"][stop:] > 0)
        out["land_frame"] = stop + int(land[0]) if len(land) else None
        out["after_left_peak_N"] = arms[8000:, 0].max()
        out["after_belt_steps"] = int(loads["belt"][8000:].sum())
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--press", action="store_true")
    parser.add_argument("folders", type=Path, nargs="+")
    args = parser.parse_args()
    run = press_audit if args.press else audit
    print(json.dumps({p.name: run(p) for p in args.folders}, allow_nan=False, indent=2))
