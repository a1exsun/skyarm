"""Isolated instrumented conveyor. SI units. No station, robot, or policy imports."""

import argparse
import hashlib
import io
import json
import math
import os
import platform
import random
import resource
import sys
import time
from itertools import product
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

DT = 0.001
R = 0.003
ROOT = Path(__file__).resolve().parent / "out" / "mixed_feed"


def vec(a):
    return " ".join(f"{v:.12g}" for v in a)


def skin(dims=(4, 3, 2)):
    # Closed oriented triangular mesh. Gather the top seam into alternating folds.
    grid = [
        ijk
        for ijk in product(*(range(n + 1) for n in dims))
        if any(i in (0, n) for i, n in zip(ijk, dims, strict=True))
    ]
    points = []
    for i, j, k in grid:
        z = 0.036 * (k - 1)
        if k == 2:
            z += 0.004 * (-1) ** (i + j)
        points.append([0.069 * (i - 2), 0.048 * (j - 1.5), z])
    faces = []
    for axis, n in enumerate(dims):
        a, b = (axis + 1) % 3, (axis + 2) % 3
        for edge, i, j in product((0, n), range(dims[a]), range(dims[b])):
            quad = []
            for u, v in ((0, 0), (1, 0), (1, 1), (0, 1)):
                key = [0] * 3
                key[axis], key[a], key[b] = edge, i + u, j + v
                quad.append(grid.index(tuple(key)))
            if edge == 0:
                quad.reverse()
            faces.extend([quad[:3], [quad[0], *quad[2:]]])
    return np.array(points), faces


def free(world, name, pos, yaw=0.0, roll=0.0):
    b = ET.SubElement(world, "body", name=name, pos=vec(pos), euler=vec((roll, 0, yaw)))
    ET.SubElement(b, "freejoint")
    return b


def bag(root, world, center, yaw, rigid):
    points, faces = skin()
    c, s = math.cos(yaw), math.sin(yaw)
    points = points @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
    mass = 0.16
    if rigid:
        b = free(world, "shell", center)
        inertia = mass / len(points) * sum(np.dot(p, p) * np.eye(3) - np.outer(p, p) for p in points)
        ET.SubElement(
            b,
            "inertial",
            pos="0 0 0",
            mass=str(mass),
            fullinertia=vec([*inertia.diagonal(), inertia[0, 1], inertia[0, 2], inertia[1, 2]]),
        )
    else:
        for i, p in enumerate(points):
            b = ET.SubElement(world, "body", pos=vec(center + p), name=f"v{i}")
            ET.SubElement(b, "inertial", pos="0 0 0", mass=str(mass / len(points)), diaginertia="1e-7 1e-7 1e-7")
            for axis in np.eye(3):
                ET.SubElement(b, "joint", type="slide", axis=vec(axis))
            ET.SubElement(b, "site", name=f"n{i}", size=".001")
        springs = ET.SubElement(root, "tendon")
        links = {tuple(sorted((a, b))) for tri in faces for a, b in zip(tri, tri[1:] + tri[:1], strict=True)}
        for a, b in sorted(links):
            length = np.linalg.norm(points[a] - points[b])
            t = ET.SubElement(
                springs, "spatial", stiffness="950", damping=".45", springlength=vec([length * 0.995, length * 1.005])
            )
            for i in (a, b):
                ET.SubElement(t, "site", site=f"n{i}")
    bodies = "shell" if rigid else " ".join(f"v{i}" for i in range(len(points)))
    f = ET.SubElement(
        ET.SubElement(root, "deformable"),
        "flex",
        name="pouch",
        dim="2",
        radius=str(R),
        body=bodies,
        vertex=vec((points if rigid else np.zeros_like(points)).ravel()),
        element=vec(np.ravel(faces)),
    )
    if not rigid:
        ET.SubElement(f, "edge", damping=".02")
    ET.SubElement(f, "contact", selfcollide="auto", friction=".38 .002 .0001", solref=".004 1")
    core = free(world, "cargo", center + np.array([0.012 * c, 0.012 * s, -0.01]), yaw)
    ET.SubElement(core, "geom", name="cargo", type="box", size=".051 .036 .020", mass=".32", friction=".23 .001 .0001")


def build(rigid=False, layout=()):
    root = ET.Element("mujoco")
    ET.SubElement(root, "compiler", angle="radian", eulerseq="XYZ")
    ET.SubElement(root, "option", timestep=str(DT), integrator="implicitfast", cone="elliptic", fricmix="min")
    ET.SubElement(ET.SubElement(root, "default"), "geom", solref=".004 1", friction=".52 .003 .0001")
    w = ET.SubElement(root, "worldbody")
    ET.SubElement(w, "geom", name="belt", type="box", pos="0 0 -.02", size="3 .35 .02")
    if not layout:
        b = ET.SubElement(w, "body", name="ram", pos="0 0 .120", gravcomp="1")
        ET.SubElement(b, "joint", name="stroke", type="slide", axis="0 0 -1", range="0 .08", damping="14")
        ET.SubElement(b, "geom", name="plate", type="box", size=".080 .057 .005", mass=".18")
        ET.SubElement(ET.SubElement(root, "actuator"), "position", joint="stroke", kp="800", forcerange="-12 12")
        bag(root, w, np.array([0.0, 0.0, 0.041]), 0.0, rigid)
    for row in layout:
        name = row["name"]
        if name == "bag":
            bag(root, w, np.array(row["pos"]), row["yaw"], rigid)
        else:
            b = free(w, name, row["pos"], row["yaw"], row["roll"])
            ET.SubElement(b, "geom", name=name, type=row["shape"], size=vec(row["size"]), mass=str(row["mass"]))
    return ET.tostring(root, encoding="unicode")


def drive(model, data, speed, load):
    model.flg_surfacevel = 1
    model.geom_surfacevel[model.geom("belt").id, 0] = speed
    if model.nu:
        data.ctrl[0] = load


def catalog(seed):
    rng = random.Random(seed)
    x = rng.uniform(-2.55, -2.28)
    specs = (
        ("box", "box", (0.115, 0.085, 0.035), 0.55, False),
        ("letter", "box", (0.115, 0.0775, 0.006), 0.09, False),
        ("upright", "box", (0.125, 0.100, 0.060), 0.38, True),
        ("large", "box", (0.2, 0.145, 0.07), 1.1, False),
        ("drum", "cylinder", (0.03, 0.21), 0.3, True),
        ("bag", "flex", (0.138, 0.072, 0.039), 0.48, False),
    )
    return specs, rng, x


def arrivals(seed):
    specs, rng, x = catalog(seed)
    rows = []
    for name, shape, size, mass, side in specs:
        yaw = rng.uniform(-math.pi, math.pi)
        a, b, h = (*size, 0.03) if shape == "cylinder" else size
        if shape == "box" and side:
            b, h = h, b
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        margin = R if shape == "flex" else 0.0
        dx, dy = a * c + b * s + margin, b * c + a * s + margin
        trials = []
        if name == "box":
            y = -0.35 + dy + rng.uniform(0.0002, 0.002)
            anchor = x
        elif name == "letter":
            y = rows[0]["pos"][1] + rows[0]["half"][1] + dy + rng.uniform(0.0005, 0.002)
            x = anchor + rng.uniform(-0.01, 0.01)
        else:
            x = max(r["pos"][0] + r["half"][0] for r in rows) + rng.uniform(0.001, 0.13) + dx
            for _ in range(100):
                y = rng.uniform(-0.35, 0.35)
                trials.append(y)
                if abs(y) + dy <= 0.35:
                    break
            else:
                raise ValueError("lateral attempts exhausted")
        if abs(y) + dy > 0.35 or abs(x) + dx > 3:
            raise ValueError("outside belt")
        rows.append(
            dict(
                name=name,
                trials=trials,
                shape=shape,
                size=size,
                mass=mass,
                roll=math.pi / 2 if side else 0.0,
                yaw=yaw,
                pos=(x, y, h + 0.002),
                half=(dx, dy),
            )
        )
    return rows, rng.uniform(0.32, 0.85)


def start(xml):
    m = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    if np.any(d.contact.dist < 0):
        raise ValueError("initial overlap")
    return m, d


def record(m, d, steps, speed, *, timing=None, bare=False, witness=False, probe=None):
    # mj_step leaves positions, contacts and solved forces at the pre-integration configuration.
    dt = m.opt.timestep
    substeps = round(DT / dt)
    if not bare:
        trace = {k: np.empty((steps, *getattr(d, k).shape)) for k in ("qpos", "qvel", "xpos", "xquat")}
        trace["nodes"] = np.empty((steps, m.nflexvert, 3))
        trace["t"] = np.arange(steps) * dt
        trace["speed"] = np.full(steps, speed)
        for k in ("stroke", "force", "spin"):
            trace[k] = np.zeros(steps)
        trace["body_names"] = np.array([m.body(i).name for i in range(m.nbody)])
        trace["geom_names"] = np.array([m.geom(i).name for i in range(m.ngeom)])
        if m.nu:
            plate = m.geom("plate").id
            trace["ram_acc"] = np.zeros(steps)
            for key in ("plate_n", "plate_t"):
                trace[key] = np.zeros((steps, 3))
        blocks = []
        if witness:
            trace["flex_names"] = np.array([mj.mj_id2name(m, mj.mjtObj.mjOBJ_FLEX, j) for j in range(m.nflex)])
            trace["flex_elem"] = m.flex_elem.copy().reshape(-1, 3)
            trace["flex_elemadr"] = m.flex_elemadr.copy()
            trace["flex_vertadr"] = m.flex_vertadr.copy()
            trace["flex_elemdataadr"] = m.flex_elemdataadr.copy()
            trace["flex_vertbodyid"] = m.flex_vertbodyid.copy()
            trace["flex_radius"] = m.flex_radius.copy()
            trace["flex_elemnum"] = m.flex_elemnum.copy()
            extras = {key: [] for key in ("index", "flex", "vert", "frame", "force")}
    step_ns = contact_ns = contact_count = 0
    if timing is not None:
        snapshots = []
    for frame in range(steps):
        i = frame // substeps
        stroke = 0.0 if speed else min(0.07, max(0, min(i - 400, 1400 - i) * 0.00024))
        drive(m, d, speed, stroke)
        if not bare:
            trace["stroke"][frame] = stroke
            trace["qpos"][frame] = d.qpos
            trace["qvel"][frame] = d.qvel
        if probe is not None and frame <= 1742:
            if not np.array_equal(d.qpos, probe["qpos"][frame]) or not np.array_equal(d.qvel, probe["qvel"][frame]):
                raise RuntimeError(f"prefix mismatch {frame}")
            if frame == 1742:
                probe["state"] = signature(d)
                switch_ccd(m, probe["choice"])
        if timing is not None:
            before = time.perf_counter_ns()
        mj.mj_step(m, d)
        if timing is not None:
            elapsed = time.perf_counter_ns() - before
            step_ns += elapsed
        if abs(d.time - (frame + 1) * dt) > 1e-8 or d.warning.number.any():
            raise RuntimeError(f"solver warning or time discontinuity at {i}")
        if probe is not None and frame >= 1739:
            probe["window"].append(contact_window(m, d, frame, elapsed))
        if bare:
            continue
        trace["nodes"][frame] = d.flexvert_xpos
        trace["xpos"][frame] = d.xpos
        trace["xquat"][frame] = d.xquat
        if speed and "drum" in trace["body_names"]:
            drum = d.body("drum")
            trace["spin"][frame] = drum.cvel[:3] @ drum.xmat.reshape(3, 3)[:, 2]
        elif m.nu:
            trace["force"][frame] = d.actuator_force[0]
            trace["ram_acc"][frame] = d.qacc[0]
            for j in np.flatnonzero((d.contact.geom == plate).any(axis=1)):
                c = d.contact[j]
                load = np.zeros(6)
                mj.mj_contactForce(m, d, j, load)
                basis = c.frame.reshape(3, 3) * (1 if c.geom[1] == plate else -1)
                trace["plate_n"][frame] += load[0] * basis[0]
                trace["plate_t"][frame] += load[1:3] @ basis[1:]
        if timing is not None:
            before = time.perf_counter_ns()
        if d.ncon:
            c = d.contact
            # Elliptic cone: the first constraint row is the normal component.
            addr = c.efc_address
            fn = np.where(addr >= 0, d.efc_force[np.maximum(addr, 0)], 0.0)
            blocks.append(np.column_stack((np.full(d.ncon, frame), c.geom, c.elem, c.dist, fn, c.pos)))
            if witness:
                extras["index"].append(np.arange(d.ncon, dtype=np.int32))
                extras["flex"].append(c.flex.copy())
                extras["vert"].append(c.vert.copy())
                extras["frame"].append(c.frame.copy().reshape(-1, 3, 3))
                forces = np.zeros((d.ncon, 6))
                for j, load in enumerate(forces):
                    mj.mj_contactForce(m, d, j, load)
                extras["force"].append(forces)
        if timing is not None:
            extraction = time.perf_counter_ns() - before
            contact_ns += extraction
            contact_count += d.ncon
            snapshots.append((frame, d.time, elapsed, extraction, d.ncon, d.nefc, int(d.solver_niter.sum())))
            if "convergence" in timing:
                timing["convergence"].append(island_stats(d))
    if timing is not None:
        timing.update(step_ns=step_ns)
    if bare:
        return None
    before = time.perf_counter_ns()
    trace["contacts"] = np.concatenate(blocks)
    if witness:
        for key, parts in extras.items():
            trace["contact_" + key] = np.concatenate(parts)
    if timing is not None:
        timing.update(
            contact_ns=contact_ns + time.perf_counter_ns() - before, contacts=contact_count, snapshots=snapshots
        )
    return trace


def analyze(z, rows):
    dt = z["t"][1]
    scale = round(DT / dt)
    nodes = z["nodes"]
    center = nodes.mean(axis=1)
    p = nodes - center[:, None]
    u, _, vt = np.linalg.svd(p.transpose(0, 2, 1) @ p[0])
    rot = u @ vt
    if np.any(np.linalg.det(rot) < 0):
        raise ValueError("inverted fit")
    pos = dict(zip(z["body_names"], z["xpos"].transpose(1, 0, 2), strict=True))
    cargo = np.einsum("ni,nij->nj", pos["cargo"] - center, rot)
    contact = z["contacts"]
    result = dict(
        depth_mm=-contact[:, 5].min() * 1000,
        internal_mm=np.linalg.norm(cargo - cargo[0], axis=1).max() * 1000,
        rms_mm=np.sqrt(((p @ rot - p[0]) ** 2).sum(axis=2).mean(axis=1)).max() * 1000,
        failures=[],
    )
    if result["depth_mm"] > 1:
        result["failures"].append("depth_over_1mm")
    if not rows:
        height = (np.ptp(nodes[:, :, 2], axis=1) + 2 * R) * 1000
        plate = list(z["geom_names"]).index("plate")
        on_plate = contact[(contact[:, 1:3] == plate).any(axis=1)]
        normal = np.bincount(on_plate[:, 0].astype(int), weights=on_plate[:, 6], minlength=len(height))
        result.update(
            height_mm=[height[a * scale : (a + 100) * scale].mean() for a in (300, 1000, 1800)],
            hold_n=normal[1000 * scale : 1100 * scale].mean(),
            peak_n=normal.max(),
        )
        return result
    pos["bag"] = center
    result["roll_rad"] = np.abs(z["spin"]).sum() * dt
    result["arrivals"] = {}
    for row in rows:
        name = row["name"]
        xyz = pos[name]
        hit = np.flatnonzero(xyz[:, 0] >= 0.2)
        if not len(hit):
            result["failures"].append("miss_" + name)
            continue
        i = int(hit[0])
        if name == "drum" and (xyz[i, 2] <= 0 or abs(xyz[i, 1]) > 0.35):
            result["failures"].append("off_belt_drum")
            continue
        result["arrivals"][name] = [i, *xyz[i]]
    for name in ("letter", "bag"):
        delta = pos[name][:, 0] - pos[name][0, 0]
        result[name + "_lag_mm"] = 1000 * (z["speed"] * z["t"] - delta).max()
    return result


def run(folder, seed, rigid):
    rows, speed = arrivals(seed) if seed is not None else ([], 0.0)
    stem = ("press" if not rows else str(seed)) + ("_rigid" if rigid else "_soft")
    xml = build(rigid, rows)
    m, d = start(xml)
    if rows:
        target = np.array(rows[1]["pos"])
        target[1] = -1.0
        gid = np.array([-1], dtype=np.int32)
        mj.mj_ray(m, d, target, np.array([0.0, 1.0, 0.0]), None, 1, -1, gid)
        if gid[0] != m.geom("box").id or any(r["pos"][0] >= 0.2 for r in rows):
            raise ValueError("invalid occlusion or read plane")
    steps = math.ceil(3.05 / (speed * DT)) if rows else 1900
    now = time.perf_counter()
    trace = record(m, d, steps, speed)
    seconds = time.perf_counter() - now
    result = analyze(trace, rows)
    (folder / f"{stem}.xml").write_text(xml)
    path = folder / f"{stem}.npz"
    np.savez_compressed(path, **trace)
    result.update(seconds=seconds, rtf=DT * steps / seconds, bytes=path.stat().st_size, speed=speed, rows=rows)
    print(stem, result["failures"], flush=True)
    return stem, result


def audit(folder, save=False):
    metrics = {}
    """Read saved poses without re-running the solver."""
    results = json.loads((folder / "report.json").read_text())
    for stem, case in results.items():
        if not isinstance(case, dict):
            continue
        with np.load(folder / f"{stem}.npz", allow_pickle=False) as z:
            dt = z["t"][1]
            scale = round(DT / dt)
            contacts = z["contacts"]
            worst = contacts[contacts[:, 5].argmin()]
            stats = {"worst": worst.tolist()}
            if stem.startswith("press"):
                nodes = z["nodes"]
                x, y, h = nodes[0].T
                middle = (abs(x) < 0.075) & (abs(y) < 0.05) & (h > 0.06)
                roof = nodes[:, middle, 2].mean(axis=1) * 1000
                stats["roof_mm"] = [roof[i * scale : (i + 100) * scale].mean() for i in (300, 1000, 1800)]
                stats["compression_mm"] = stats["roof_mm"][0] - stats["roof_mm"][1]
                stats["recovery_mm"] = stats["roof_mm"][2] - stats["roof_mm"][1]
                stats["failures"] = list(case["failures"])
                if abs(case["hold_n"] - 6) > 0.1 and stem.endswith("us"):
                    stats["failures"].append("hold_load")
                if "plate_n" in z:
                    root = ET.parse(folder / f"{stem}.xml")
                    damping = float(root.find(".//joint[@name='stroke']").get("damping"))
                    mass = float(root.find(".//geom[@name='plate']").get("mass"))
                    hold = slice(1000 * scale, 1100 * scale)
                    normal = z["plate_n"][:, 2]
                    tangent = z["plate_t"][:, 2]
                    residual = z["force"] - damping * z["qvel"][:, 0] - normal - tangent - mass * z["ram_acc"]
                    stats.update(
                        normal_z_n=normal[hold].mean(),
                        tangent_z_n=tangent[hold].mean(),
                        balance_error_n=abs(residual[hold]).max(),
                    )
            else:
                # Follow each loaded contact material point to the next pose.
                names = list(z["geom_names"])
                pair = sorted([names.index("letter"), names.index("belt")])
                used = contacts[
                    (np.sort(contacts[:, 1:3], axis=1) == pair).all(axis=1)
                    & (contacts[:, 6] > 0)
                    & (contacts[:, 0] < len(z["t"]) - 1)
                ]
                index = used[:, 0].astype(int)
                body = list(z["body_names"]).index("letter")
                xyz = z["xpos"][:, body]
                matrices = np.empty((len(xyz), 9))
                for q, mat in zip(z["xquat"][:, body], matrices, strict=True):
                    mj.mju_quat2Mat(mat, q)
                rot = matrices.reshape(-1, 3, 3)
                local = np.einsum("ni,nij->nj", used[:, 7:] - xyz[index], rot[index])
                after = xyz[index + 1, 0] + (rot[index + 1, 0] * local).sum(axis=1)
                slip = np.abs(after - used[:, 7] - case["speed"] * dt)
                weight = np.bincount(index, weights=used[:, 6])
                stats["slip_mm"] = 1000 * np.sum(slip * used[:, 6] / weight[index])
                trials = [y for row in case["rows"] for y in row["trials"]]
                stats["proposed_y"] = trials
                stats["read_yaw"] = {}
                bodies = list(z["body_names"])
                quats = z["xquat"]
                drum = bodies.index("drum")
                w, x, y, zz = quats[:, drum].T
                axis_y = np.abs(2 * (y * zz - w * x))
                extent = 0.21 * axis_y + 0.03 * np.sqrt(np.maximum(0, 1 - axis_y**2))
                root = ET.parse(folder / f"{stem}.xml")
                belt = root.find(".//geom[@name='belt']")
                half = float(belt.get("size").split()[1])
                outside = np.abs(z["xpos"][:, drum, 1]) + extent
                stats["belt_mm"] = 2000 * half
                stats["reference_700_overhang_mm"] = max(0.0, outside.max() - 0.35) * 1000
                edge = outside - half
                if "rail_l" in names:
                    size = np.fromstring(root.find(".//geom[@name='letter']").get("size"), sep=" ")
                    stats["letter_clearance_mm"] = 1000 * (
                        0.352 - (np.abs(xyz[:, 1]) + np.abs(rot[:, 1, :]) @ size).max()
                    )
                    stats["letter_thickness_mm"] = 2000 * size[2]
                    stats["letter_rail_contacts"] = int(
                        np.count_nonzero(
                            (contacts[:, 1:3] == names.index("letter")).any(axis=1)
                            & np.isin(contacts[:, 1:3], [names.index("rail_l"), names.index("rail_r")]).any(axis=1)
                        )
                    )
                    stats["letter_min_travel_250ms_mm"] = 1000 * np.min(xyz[250 * scale :, 0] - xyz[: -250 * scale, 0])
                stats["drum_overhang_mm"] = 1000 * max(0.0, edge.max())
                stats["failures"] = case["failures"] + (["drum_overhang"] if edge.max() > 0 else [])
                drum_xyz = z["xpos"][:, drum]
                arrival = case["arrivals"].get("drum")
                stats["valid_drum_arrival"] = bool(arrival and arrival[3] > 0 and abs(arrival[2]) <= 0.35)
                if not stats["valid_drum_arrival"]:
                    stats["failures"].append("invalid_drum_arrival")
                if drum_xyz[:, 2].min() < 0:
                    stats["failures"].append("drum_fell")
                for fixture in ("floor", "rail_l", "rail_r"):
                    if fixture not in names:
                        continue
                    touch = contacts[(contacts[:, 1:3] == names.index(fixture)).any(axis=1)]
                    ix = touch[:, 0].astype(int)
                    forces = np.bincount(ix, weights=touch[:, 6], minlength=len(drum_xyz))
                    stats[fixture] = dict(
                        peak_n=float(forces.max()),
                        impulse_ns=forces.sum() * dt,
                        loaded_s=np.count_nonzero(forces > 0) * dt,
                        contact_s=len(np.unique(ix)) * dt,
                        depth_mm=-touch[:, 5].min(initial=0) * 1000,
                    )
                    if fixture.startswith("rail"):
                        active = np.zeros(len(forces), dtype=bool)
                        active[ix[(touch[:, 1:3] == names.index("drum")).any(axis=1) & (touch[:, 6] > 0)]] = True
                        span = round(0.25 / dt)
                        count = np.cumsum(np.r_[0, active])
                        stalled = (count[span:] - count[:-span] >= 0.9 * span) & (
                            drum_xyz[span - 1 :, 0] - drum_xyz[: len(active) - span + 1, 0] < 0.005
                        )
                        if stalled.any():
                            stats["failures"].append("drum_jam")
                for row in case["rows"]:
                    name = row["name"]
                    if name not in case["arrivals"]:
                        continue
                    frame = case["arrivals"][name][0]
                    if name == "bag":
                        nodes = z["nodes"]
                        reference = skin()[0]
                        u, _, vt = np.linalg.svd(reference.T @ (nodes[frame] - nodes[frame].mean(0)))
                        axis = (u @ vt)[0]
                    else:
                        matrix = np.empty(9)
                        mj.mju_quat2Mat(matrix, quats[frame, bodies.index(name)])
                        axis = matrix.reshape(3, 3)[:, 0]
                        if name == "drum":
                            # Axial heading is independent of spin about the cylinder.
                            axis = -matrix[5], matrix[2]
                    stats["read_yaw"][name] = math.atan2(axis[1], axis[0])
                stats["initial_y"] = [r["pos"][1] for r in case["rows"]]
                stats["read_y"] = [hit[2] for hit in case["arrivals"].values()]
            metrics[stem] = stats
    for stem, stats in metrics.items():
        if not stem.endswith("us"):
            continue
        if stem.startswith("press_soft"):
            other = stem.replace("soft", "rigid")
            if other not in metrics or abs(results[stem]["hold_n"] - results[other]["hold_n"]) > 0.1:
                stats["failures"].append("paired_load")
        if stem.endswith("_250us"):
            coarse = stem.replace("_250us", "_500us")
            if coarse not in metrics or abs(results[stem]["depth_mm"] - results[coarse]["depth_mm"]) > 0.2:
                stats["failures"].append("depth_convergence")
            if stem.startswith("press") and (
                coarse not in metrics or abs(stats["compression_mm"] - metrics[coarse]["compression_mm"]) > 1
            ):
                stats["failures"].append("compression_convergence")
    if not save:
        for stem, stats in metrics.items():
            print(stem, json.dumps(stats, allow_nan=False))
    return metrics


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("tag")
    parser.add_argument("seeds", type=int, nargs="*", default=[42, 47])
    parser.add_argument("--audit", action="store_true")
    parser.add_argument("--v2", action="store_true")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--grid-matrix", action="store_true")
    mode.add_argument("--solver-matrix", action="store_true")
    mode.add_argument("--engine", choices=("timers", "probe", "tolerance", "iterations", "tight-pb"))
    mode.add_argument("--profile", choices=("offline", "timed", "level", "witness"))
    mode.add_argument("--layers", action="store_true")
    mode.add_argument("--split", choices=("screen", "full"))
    mode.add_argument("--press", choices=("flat", "balance"))
    mode.add_argument("--boundary", choices=("floor", "rails", "overlap", "cells"))
    args = parser.parse_args()
    if args.grid_matrix:
        if not args.tag.isidentifier() or args.audit or args.v2:
            parser.error("use a fresh grid tag")
        grid_matrix(ROOT.parent / "grid_matrix" / args.tag)
        return
    if args.solver_matrix:
        if not args.tag.isidentifier() or args.audit or args.v2:
            parser.error("use a fresh matrix tag")
        solver_matrix(ROOT.parent / "solver_matrix" / args.tag)
        return
    if args.engine:
        if not args.tag.isidentifier() or args.v2 or args.audit:
            parser.error("use fresh engine tag")
        if args.engine == "tight-pb":
            tight_pb(ROOT / "engine" / args.tag)
            return
        engine_probe(ROOT / "engine" / args.tag, args.engine)
        return
    if args.profile:
        if args.v2 or args.audit or not args.tag.isidentifier():
            parser.error("use a fresh profile tag")
        profile(ROOT / "profile" / args.tag, args.profile)
        return
    if (args.layers or args.split or args.press or args.boundary) and not args.v2:
        parser.error("v2 mode required")
    if not args.tag.isidentifier() or len(set(args.seeds)) != len(args.seeds):
        parser.error("use a new identifier and distinct seeds")
    folder = ROOT / args.tag
    if args.v2:
        folder = ROOT / "v2" / args.tag
        if not args.audit:
            if args.layers:
                layer_trials(folder)
                return
            if args.split:
                split_trials(folder, args.split)
                return
            development(folder, args.press or args.boundary)
            return
    if args.audit:
        if args.v2 and not (folder / "report.json").exists():
            micro_review(folder)
            return
        audit(folder)
        return
    folder.mkdir(parents=True, exist_ok=False)
    results = {"mujoco": mj.__version__, "numpy": np.__version__}
    for seed, rigid in product([None, *args.seeds], (False, True)):
        stem, result = run(folder, seed, rigid)
        results[stem] = result
        (folder / "report.json").write_text(json.dumps(results, indent=2, allow_nan=False) + "\n")


def varied(seed, occluded):
    specs, rng, x = catalog(seed)
    order = list(specs)
    random.Random(f"order-{seed}").shuffle(order)
    if occluded:
        order.remove(specs[1])
        order.insert(order.index(specs[0]) + 1, specs[1])
    rows = []
    for name, shape, size, mass, side in order:
        if shape == "box":
            side = name != "letter" and random.Random(f"face-{seed}-{name}").choice((True, False))
            size = tuple(v * rng.uniform(0.9, 1.1) for v in size)
        yaw = rng.uniform(-math.pi, math.pi)
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        a, b, h = (*size, size[0]) if shape == "cylinder" else size
        if side and shape == "box":
            b, h = h, b
        margin = R if shape == "flex" else 0
        dx, dy = a * c + b * s + margin, b * c + a * s + margin
        trials = []
        if occluded and name == "letter":
            front = rows[-1]
            x = front["pos"][0] + rng.uniform(-0.01, 0.01)
            y = front["pos"][1] + front["half"][1] + dy + rng.uniform(0.0005, 0.002)
        else:
            if rows:
                x = max(r["pos"][0] + r["half"][0] for r in rows) + dx + rng.uniform(0.001, 0.13)
            if occluded and name == "box":
                y = -0.35 + dy + rng.uniform(0.0002, 0.002)
            else:
                for _ in range(100):
                    y = rng.uniform(-0.35, 0.35)
                    trials.append(y)
                    if abs(y) + dy <= 0.35:
                        break
                else:
                    raise ValueError(f"outside belt {trials}")
        rows.append(
            dict(
                name=name,
                shape=shape,
                size=size,
                mass=mass,
                roll=math.pi / 2 if side else 0,
                yaw=yaw,
                pos=(x, y, h + 0.002),
                half=(dx, dy),
                trials=trials,
            )
        )
    return rows, rng.uniform(0.32, 0.85)


def trial(seed, rigid, substeps):
    rows, speed = [], 0.0
    if seed in (42, 47):
        rows, speed = arrivals(seed)
    elif seed:
        rows, speed = varied(seed, seed == 101)
    root = ET.fromstring(build(rigid, rows))
    root.find("option").set("timestep", str(DT / substeps))
    for item in root.iter():
        if "solref" in item.attrib:
            item.set("solref", ".002 1")
    if not rows:
        root.find("actuator/position").set("forcerange", "-6 6")
    if seed in (101, 102):
        row = next(r for r in rows if r["name"] == "bag")
        size, bias = ((0.041, 0.029, 0.016), -0.028) if seed == 101 else ((0.066, 0.045, 0.023), 0.033)
        row.update(cargo_half=size, bias=bias)
        core = root.find(".//body[@name='cargo']")
        angle = row["yaw"]
        core.set("pos", vec(np.array(row["pos"]) + [bias * math.cos(angle), bias * math.sin(angle), -0.030 + size[2]]))
        core.find("geom").set("size", vec(size))
    return ET.tostring(root, encoding="unicode"), rows, speed


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def ledger(folder, stem, status, **fields):
    with (folder / "ledger.jsonl").open("a") as out:
        print(json.dumps(dict(stem=stem, status=status, **fields), allow_nan=False), file=out)


def sample(folder, stem, xml, rows, speed, substeps, occluded):
    if any(
        abs(r["pos"][1]) + r["half"][1] > 0.35 or r["pos"][0] >= 0.2 or abs(r["pos"][0]) + r["half"][0] > 3
        for r in rows
    ):
        raise ValueError("outside belt or past read plane")
    m, d = start(xml)
    if rows:
        target = np.array(next(r["pos"] for r in rows if r["name"] == "letter"))
        target[1] = -1
        gid = np.array([-1], dtype=np.int32)
        mj.mj_ray(m, d, target, np.array([0.0, 1.0, 0.0]), None, 1, -1, gid)
        if gid[0] >= 0 and m.geom(gid[0]).name == "rail_l":
            # The outer ray is obstructed by the rail. Verify parcel-to-parcel occlusion separately.
            target[1] = -0.351
            mj.mj_ray(m, d, target, np.array([0.0, 1.0, 0.0]), None, 1, -1, gid)
        if gid[0] != m.geom("box" if occluded else "letter").id:
            raise ValueError("unexpected occlusion")
    steps = (math.ceil(3.05 / (speed * DT)) if rows else 1900) * substeps
    now = time.perf_counter()
    z = record(m, d, steps, speed)
    seconds = time.perf_counter() - now
    used = sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file())
    if used + 1.02 * sum(a.nbytes for a in z.values()) + 2**22 > 2**31:
        raise ValueError("storage budget")
    path = folder / f"{stem}.npz"
    np.savez_compressed(path, **z)
    result = analyze(z, rows)
    if "cell_0_0" in z["geom_names"]:
        half = next(row for row in rows if row["name"] == "bag").get("cargo_half", (0.051, 0.036, 0.020))
        result.update(crossing(z, half, skin()[1]))
        if result["hit_frames"]:
            result["failures"].append("skin_crossing")
    result.update(
        rows=rows, speed=speed, seconds=seconds, rtf=steps * m.opt.timestep / seconds, bytes=path.stat().st_size
    )
    ledger(folder, stem, "done", npz_sha256=digest(path), failures=result["failures"])
    return result


def boundary(xml, mode):
    root = ET.fromstring(xml)
    w = root.find("worldbody")
    ET.SubElement(w, "geom", name="floor", type="box", pos="0 0 -.825", size="4 2 .025")
    if mode == "overlap":
        w.find("geom[@name='belt']").set("size", "3 .36 .02")
    if mode in ("rails", "overlap"):
        for side, y in (("l", -0.362), ("r", 0.362)):
            ET.SubElement(w, "geom", name="rail_" + side, type="box", pos=vec([0, y, 0.063]), size="3 .010 .06")
    return ET.tostring(root, encoding="unicode")


def development(folder, press=None):
    folder.mkdir(parents=True, exist_ok=False)
    cases = [(None, rigid, n) for n in (1, 2, 4) for rigid in (False, True)]
    if press in ("floor", "rails", "overlap", "cells"):
        cases = [(seed, False, 1) for seed in (47, 101)]
    elif not press:
        cases.extend((42, False, n) for n in (1, 2, 4))
        cases.extend((seed, False, 1) for seed in (47, 101, 102))
    plan = {}
    results = {"mujoco": mj.__version__, "numpy": np.__version__}
    ledger(
        folder,
        "development",
        "rules",
        source=digest(Path(__file__)),
        cases=cases,
        configuration=press or "dev",
        depth_mm=1,
        overhang_mm=0,
        hold_n=6,
        tolerance_n=0.1,
        depth_delta_mm=0.2,
        roof_delta_mm=1,
    )
    for seed, rigid, n in cases:
        stem = f"{seed or 'press'}_{'rigid' if rigid else 'soft'}_{1000 // n}us"
        xml, rows, speed = trial(seed, rigid, n)
        if press in ("floor", "rails", "overlap", "cells"):
            xml = boundary(xml, "overlap" if press == "cells" else press)
            if press == "cells":
                xml = partition(xml, 6, 4)
        if press == "flat":
            root = ET.fromstring(xml)
            root.find(".//body[@name='ram']").set("pos", "0 0 .09")
            root.find(".//joint[@name='stroke']").set("damping", "70")
            root.find(".//geom[@name='plate']").set("size", ".16 .095 .005")
            xml = ET.tostring(root, encoding="unicode")
        path = folder / f"{stem}.xml"
        path.write_text(xml)
        ledger(
            folder, stem, "planned", xml_sha256=digest(path), rows=rows, speed=speed, substeps=n, occluded=seed != 102
        )
        plan[stem] = (xml, rows, speed, n, seed != 102)
    for stem, params in plan.items():
        ledger(folder, stem, "started")
        try:
            results[stem] = sample(folder, stem, *params)
        except (ValueError, RuntimeError) as error:
            ledger(folder, stem, "failed", error=str(error))
        (folder / "report.json").write_text(json.dumps(results, indent=2, allow_nan=False))
        print(stem, results.get(stem, {}).get("depth_mm"), flush=True)
    metrics = audit(folder, save=True)
    for stem, stats in metrics.items():
        ledger(folder, stem, "audit", **stats)


def box_hits(triangles, half):
    # Separating axes for an axis-aligned box and each skin triangle.
    limit = np.asarray(half) - 1e-9
    broad = ((triangles.min(1) < limit) & (triangles.max(1) > -limit)).all(1)
    ids = np.flatnonzero(broad)
    tri = triangles[ids]
    edges = np.roll(tri, -1, axis=1) - tri
    axes = [np.cross(edges[:, 0], edges[:, 1])]
    for unit in np.eye(3):
        axes.extend(np.cross(edges, unit).transpose(1, 0, 2))
    for axis in axes:
        projected = np.einsum("nij,nj->ni", tri, axis)
        radius = np.abs(axis) @ limit
        broad[ids] &= (projected.min(1) <= radius) & (projected.max(1) >= -radius)
    return broad


def crossing(z, half, faces):
    body = list(z["body_names"]).index("cargo")
    mat = np.empty((len(z["t"]), 9))
    for q, a in zip(z["xquat"][:, body], mat, strict=True):
        mj.mju_quat2Mat(a, q)
    local = (z["nodes"] - z["xpos"][:, body, None]) @ mat.reshape(-1, 3, 3)
    masks = []
    for chunk in range(0, len(local), 128):
        triangles = local[chunk : chunk + 128, faces].reshape(-1, 3, 3)
        masks.append(box_hits(triangles, half).reshape(-1, len(faces)))
    mask = np.concatenate(masks)
    frames = np.flatnonzero(mask.any(1))
    return dict(
        hit_frames=len(frames),
        first=int(frames[0]) if len(frames) else None,
        faces631=np.flatnonzero(mask[round(0.631 / z["t"][1])]).tolist(),
    )


def partition(xml, nx, ny):
    if nx == ny == 1:
        return xml
    root = ET.fromstring(xml)
    cargo = root.find(".//body[@name='cargo']")
    box = cargo.find("geom")
    half = np.fromstring(box.get("size"), sep=" ")
    mass = float(box.get("mass"))
    inertia = mass * ((half**2).sum() - half**2) / 3
    ET.SubElement(cargo, "inertial", pos="0 0 0", mass=str(mass), diaginertia=vec(inertia))
    cargo.remove(box)
    size = half / [nx, ny, 1]
    for i, j in product(range(nx), range(ny)):
        pos = size * [2 * i + 1 - nx, 2 * j + 1 - ny, 0]
        ET.SubElement(
            cargo, "geom", name=f"cell_{i}_{j}", type="box", size=vec(size), pos=vec(pos), friction=box.get("friction")
        )
    return ET.tostring(root, encoding="unicode")


def micro(folder, stem, xml, speed, steps, measure):
    path = folder / f"{stem}.xml"
    path.write_text(xml)
    ledger(folder, stem, "planned", xml_sha256=digest(path), steps=steps, speed=speed)
    try:
        m, d = start(xml)
        now = time.perf_counter()
        z = record(m, d, steps, speed)
        elapsed = time.perf_counter() - now
        used = sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file())
        if used + 1.02 * sum(a.nbytes for a in z.values()) + 2**22 > 2**31:
            raise ValueError("storage budget")
        archive = path.with_suffix(".npz")
        np.savez_compressed(archive, **z)
        metrics = measure(z)
        metrics.update(depth_mm=-1000 * z["contacts"][:, 5].min(), rtf=steps * m.opt.timestep / elapsed)
        ledger(folder, stem, "done", npz_sha256=digest(archive), **metrics)
        print(stem, metrics, flush=True)
    except (ValueError, RuntimeError) as error:
        ledger(folder, stem, "failed", error=str(error))
        print(stem, error, flush=True)


def split_trials(folder, mode):
    folder.mkdir(parents=True, exist_ok=False)
    cases = [(1, 1, 1), (1, 1, 2), (3, 2, 1), (6, 4, 1)] if mode == "screen" else [(6, 4, 1)]
    ledger(folder, "split", "rules", cases=cases, source=digest(Path(__file__)), hit_frames=0, depth_mm=1)
    for nx, ny, n in cases:
        xml, _, speed = trial(47, False, n)
        steps = 800 * n if mode == "screen" else math.ceil(3.05 / (speed * DT)) * n
        micro(
            folder,
            f"47_{nx}x{ny}_{1000 // n}us",
            partition(xml, nx, ny),
            speed,
            steps,
            lambda z: crossing(z, [0.051, 0.036, 0.020], skin()[1]),
        )


def seam_audit(z, half, nx, ny):
    names = list(z["geom_names"])
    gids = [i for i, name in enumerate(names) if name == "cargo" or name.startswith("cell_")]
    contact = z["contacts"]
    selected = contact[np.isin(contact[:, 1:3], gids).any(axis=1)]
    index = selected[:, 0].astype(int)
    body = list(z["body_names"]).index("cargo")
    matrices = np.empty((len(z["t"]), 9))
    for q, a in zip(z["xquat"][:, body], matrices, strict=True):
        mj.mju_quat2Mat(a, q)
    local = np.einsum("ni,nij->nj", selected[:, 7:] - z["xpos"][index, body], matrices.reshape(-1, 3, 3)[index])
    near = np.zeros(len(index), dtype=bool)
    for axis, count in enumerate((nx, ny)):
        for seam in np.linspace(-half[axis], half[axis], count + 1)[1:-1]:
            near |= np.abs(local[:, axis] - seam) < 0.001
    load = np.bincount(index, weights=selected[:, 6])
    seam_load = np.bincount(index, weights=selected[:, 6] * near)
    return dict(
        total_peak_n=load.max(),
        near_peak_n=seam_load.max(),
        impulse_ns=load.sum() * z["t"][1],
        near_impulse_ns=seam_load.sum() * z["t"][1],
        peak_frame=int(load.argmax()),
    )


def layer_mesh(kind, outer, coarse=False):
    nx, ny = (4, 2) if coarse else (6, 4)
    if outer:
        _, faces = skin((nx, ny, 1))
        length, width = (0.315, 0.225) if kind == "PB" else (0.275, 0.2)
        points = [
            (
                (i / nx - 0.5) * (length - 0.001),
                (j / ny - 0.5) * (width - 0.001),
                -0.0095 if k == 0 else 0.0095 - 0.0002 * abs((6 * i / nx + 4 * j / ny + 1) % 2 - 1),
            )
            for i, j, k in product(range(nx + 1), range(ny + 1), range(2))
        ]
        return np.array(points), faces, 0.0005
    # Nominal external dimensions include the round edge on the inner mid-surface.
    length, width = (0.310, 0.222) if kind == "PB" else (0.165, 0.125)
    points = [
        ((i / nx - 0.5) * (length - 0.017), (j / ny - 0.5) * (width - 0.017), 0)
        for i, j in product(range(nx + 1), range(ny + 1))
    ]
    faces = []
    for i, j in product(range(nx), range(ny)):
        k = i * (ny + 1) + j
        faces.extend([[k, k + ny + 1, k + ny + 2], [k, k + ny + 2, k + 1]])
    return np.array(points), faces, 0.0085


def layer(root, kind, name, mass, rigid, coarse=False):
    world = root.find("worldbody")
    points, faces, radius = layer_mesh(kind, name == "outer", coarse)
    center = np.array([-0.35, 0.03, 0.011])
    if rigid:
        b = free(world, "inner_shell", center)
        inertia = mass * (np.sum(points**2) - np.sum(points**2, axis=0)) / len(points)
        # Coplanar point masses satisfy the perpendicular-axis identity exactly.
        inertia[2] = inertia[0] + inertia[1]
        ET.SubElement(b, "inertial", pos="0 0 0", mass=str(mass), diaginertia=" ".join(map(str, inertia)))
        bodies = "inner_shell"
    else:
        for i, p in enumerate(points):
            b = ET.SubElement(world, "body", pos=vec(center + p), name=f"{name}{i}")
            ET.SubElement(b, "inertial", pos="0 0 0", mass=str(mass / len(points)), diaginertia="1e-8 1e-8 1e-8")
            for axis in np.eye(3):
                ET.SubElement(b, "joint", type="slide", axis=vec(axis))
            ET.SubElement(b, "site", name=f"{name}_n{i}", size=".0001")
        bodies = " ".join(f"{name}{i}" for i in range(len(points)))
        edges = {tuple(sorted((a, b))) for tri in faces for a, b in zip(tri, tri[1:] + tri[:1], strict=True)}
        if name == "inner":
            stride = 3 if coarse else 5
            edges.update((i, i + 2 * stride) for i in range(len(points) - 2 * stride))
            edges.update((i, i + 2) for i in range(len(points)) if i % stride < stride - 2)
        for a, b in sorted(edges):
            length = np.linalg.norm(points[a] - points[b])
            slack = 0.003 if name == "outer" else 0.0
            t = ET.SubElement(
                root.find("tendon"),
                "spatial",
                stiffness="250" if name == "outer" else "900",
                damping=".16",
                springlength=vec([length * (1 - slack), length * (1 + slack)]),
            )
            for i in (a, b):
                ET.SubElement(t, "site", site=f"{name}_n{i}")
    f = ET.SubElement(
        root.find("deformable"),
        "flex",
        name=name,
        dim="2",
        body=bodies,
        radius=str(radius),
        vertex=vec((points if rigid else np.zeros_like(points)).ravel()),
        element=vec(np.ravel(faces)),
    )
    if not rigid:
        ET.SubElement(f, "edge", damping=".02")
    ET.SubElement(f, "contact", selfcollide="auto", friction=".38 .002 .0001", solref=".001 1")


def layer_xml(kind, rigid, coarse=False):
    root = ET.Element("mujoco")
    ET.SubElement(root, "option", timestep=".0005", integrator="implicitfast", cone="elliptic", fricmix="min")
    w = ET.SubElement(root, "worldbody")
    ET.SubElement(w, "geom", name="belt", type="box", pos="0 0 -.02", size="1 .35 .02", solref=".001 1")
    ET.SubElement(
        w, "geom", name="ridge", type="cylinder", pos="0 0 -.0465", size=".05 .32", quat="1 1 0 0", solref=".001 1"
    )
    ET.SubElement(root, "tendon")
    ET.SubElement(root, "deformable")
    layer(root, kind, "outer", 0.03, False, coarse)
    layer(root, kind, "inner", 0.15 if kind == "PB" else 0.11, rigid, coarse)
    return ET.tostring(root, encoding="unicode")


def layer_stats(z):
    count = z["nodes"].shape[1] // 3
    outer, inner = z["nodes"][:, : 2 * count], z["nodes"][:, 2 * count :]
    offset = inner.mean(1) - outer.mean(1)
    centered = inner - inner.mean(1)[:, None]
    singular = np.linalg.svd(centered, compute_uv=False)
    flexure = singular[:, -1] / math.sqrt(count)
    travel = inner.mean(1)
    hits = np.flatnonzero(travel[:, 0] >= 0.15)
    return dict(
        bend_rms_mm=flexure.max() * 1000,
        bend_end_mm=flexure[-1] * 1000,
        offset_mm=np.linalg.norm(offset - offset[0], axis=1).max() * 1000,
        arrival_s=z["t"][hits[0]] if len(hits) else None,
        end=travel[-1].tolist(),
    )


def layer_trials(folder):
    folder.mkdir(parents=True, exist_ok=False)
    cases = [("PB", False), ("PB", True), ("KP", True)]
    ledger(folder, "layers", "rules", source=digest(Path(__file__)), cases=cases, depth_mm=1)
    for kind, rigid in cases:
        stem = kind + ("_rigid" if rigid else "_soft")
        micro(folder, stem, layer_xml(kind, rigid), 0.5, 3000, layer_stats)


def micro_review(folder):
    for line in (folder / "ledger.jsonl").read_text().splitlines():
        entry = json.loads(line)
        stem = entry["stem"]
        if entry["status"] == "failed":
            print(stem, entry["error"])
        if entry["status"] != "done":
            continue
        path = folder / f"{stem}.npz"
        if digest(path) != entry["npz_sha256"]:
            raise ValueError("trace digest changed")
        with np.load(path, allow_pickle=False) as z:
            failures = []
            if stem.startswith("47_"):
                stats = crossing(z, [0.051, 0.036, 0.020], skin()[1])
                if stats["hit_frames"]:
                    failures.append("skin_crossing")
                stats.update(seam_audit(z, [0.051, 0.036, 0.020], 6, 4))
                # In these 47 fixtures only, the last free body is the unactuated 320 g box.
                if z["body_names"][-1] != "cargo":
                    raise ValueError("expected cargo last")
                dt = z["t"][1]
                dp = 0.32 * np.diff(z["qvel"][:, -4])
                vertical = dp / dt + 0.32 * 9.81
                stats.update(
                    vertical_peak_n=vertical.max(),
                    vertical_impulse_ns=vertical.sum() * dt,
                    momentum_delta_ns=dp.sum(),
                    peak_step_ns=dp.max(),
                )
            else:
                stats = layer_stats(z)
                if stats["arrival_s"] is None:
                    failures.append("missed_plane")
            stats["depth_mm"] = -1000 * z["contacts"][:, 5].min()
            if stats["depth_mm"] > 1:
                failures.append("depth_over_1mm")
            print(stem, json.dumps(dict(stats, failures=failures), allow_nan=False))


def level_xml(xml):
    root = ET.fromstring(xml)
    world = root.find("worldbody")
    ridge = world.find("geom[@name='ridge']")
    if ridge is None:
        raise ValueError("missing ridge")
    world.remove(ridge)
    return ET.tostring(root, encoding="unicode")


def unit_normal(triangle):
    n = np.cross(triangle[1] - triangle[0], triangle[2] - triangle[0])
    return n / np.linalg.norm(n)


def face_bound(outer, inner, reported):
    # A separating projection bounds the minimum distance, without assuming closest features.
    normal = unit_normal(outer)
    gap = max(0.0, (outer @ normal).min() - (inner @ normal).max(), (inner @ normal).min() - (outer @ normal).max())
    outside = np.maximum(0.0, np.maximum(reported - inner.max(0), inner.min(0) - reported))
    return dict(
        projected_gap_mm=1000 * gap,
        max_overlap_mm=max(0.0, 9 - 1000 * gap),
        reported_to_inner_aabb_mm=1000 * np.linalg.norm(outside),
    )


def transport(z, kind):
    """Offline only. These fixtures have 70 outer nodes, then 35 equal inner masses or a free inner shell."""
    t = z["t"]
    dt = t[1]
    q = z["qvel"]
    outer = q[:, :210].reshape(len(t), 70, 3).mean(1)
    inner = q[:, 210:213] if q.shape[1] == 216 else q[:, 210:].reshape(len(t), 35, 3).mean(1)
    mi = 0.15 if kind == "PB" else 0.11
    momentum = 0.03 * outer + mi * inner
    contact = z["contacts"]
    end = round(0.1 / dt)
    result = layer_stats(z)
    result["end_velocity"] = (momentum[-end:].mean(0) / (mi + 0.03)).tolist()
    result["failures"] = []
    if result["arrival_s"] is None:
        result["failures"].append("missed_plane")
    if contact[:, 5].min() < -0.001:
        result["failures"].append("depth_over_1mm")
    for k, key in enumerate(["flex_pair", *z["geom_names"]], -1):
        rows = contact[contact[:, 1] == k]
        if not len(rows):
            continue
        f = np.bincount(rows[:, 0].astype(int), weights=rows[:, 6], minlength=len(t))
        active = np.flatnonzero(f > 0)
        worst = rows[rows[:, 5].argmin()]
        result[key] = dict(
            peak_n=f.max(),
            peak_s=t[f.argmax()],
            tail_mean_n=f[-end:].mean(),
            worst=worst.tolist(),
            over_mm_steps=len(np.unique(rows[rows[:, 5] < -0.001, 0])),
        )
        if key == "flex_pair":
            # Even if the pair is misidentified, record both the reported and independently bounded depth.
            frame = int(worst[0])
            a, b = map(int, worst[3:5])
            outer_faces = layer_mesh(kind, True)[1]
            inner_faces = layer_mesh(kind, False)[1]
            if 0 <= a < len(outer_faces) and 0 <= b < len(inner_faces):
                result["if_outer_inner"] = face_bound(
                    z["nodes"][frame, outer_faces[a]], z["nodes"][frame, np.array(inner_faces[b]) + 70], worst[7:]
                )
        if len(active):
            result[key].update(start_s=t[active[0]], last_s=t[active[-1]])
            if key == "ridge":
                a = active[0]
                result.update(
                    first_momentum=momentum[a].tolist(),
                    end_momentum=momentum[-1].tolist(),
                    delta_px=momentum[-1, 0] - momentum[a, 0],
                )
    return result


def witness_check(z):
    c = z["contacts"]
    idx = int(c[:, 5].argmin())
    frame = int(c[idx, 0])
    ids = z["contact_flex"][idx]
    names = z["flex_names"]
    nodes = z["nodes"][frame]
    elements = z["flex_elem"].ravel()
    bodies = z["flex_vertbodyid"]

    def vertices(layer, elem):
        if not 0 <= elem < z["flex_elemnum"][layer]:
            raise ValueError("invalid compiled face index")
        offset = z["flex_elemdataadr"][layer] + 3 * elem
        return elements[offset : offset + 3] + z["flex_vertadr"][layer]

    outer = list(names).index("outer")
    indices = c[idx, 3:5].astype(int)
    same_faces = []
    shared = set()
    if np.all((indices >= 0) & (indices < z["flex_elemnum"][outer])):
        same_faces = [vertices(outer, k) for k in indices]
        shared = set(bodies[same_faces[0]]) & set(bodies[same_faces[1]])
    flex_pairs = (z["contact_flex"] >= 0).all(axis=1)
    same_layer = z["contact_flex"][:, 0] == z["contact_flex"][:, 1]
    vertex = (z["contact_vert"] >= 0).any(axis=1)
    result = dict(
        worst_row=idx,
        frame=frame,
        raw_index=int(z["contact_index"][idx]),
        layers=[str(names[i]) if i >= 0 else None for i in ids],
        outer_candidate=[v.tolist() for v in same_faces],
        shared_bodyids=sorted(int(i) for i in shared if i >= 0),
        same_layer_rows=int(np.sum(flex_pairs & same_layer)),
        vertex_rows=int(np.sum(flex_pairs & vertex)),
        inter_layer_faces=int(np.sum(flex_pairs & ~same_layer & ~vertex)),
        n=z["contact_frame"][idx, 0].tolist(),
        force_local=z["contact_force"][idx].tolist(),
        vertex_ids=z["contact_vert"][idx].tolist(),
        max_force_error=abs(z["contact_force"][:, 0] - c[:, 6]).max(),
    )
    if not flex_pairs[idx] or vertex[idx] or min(c[idx, 3:5]) < 0:
        return result
    faces = [vertices(layer, int(c[idx, side + 3])) for side, layer in enumerate(ids)]
    points = [nodes[v] for v in faces]
    result.update(
        faces=[v.tolist() for v in faces],
        bodyids=[bodies[v].tolist() for v in faces],
        plane_gaps_mm=[abs(float((c[idx, 7:] - p[0]) @ unit_normal(p))) * 1000 for p in points],
    )
    if result["layers"] == ["outer", "inner"]:
        result["actual_bound"] = face_bound(*points, c[idx, 7:])
    return result


def signature(data):
    return hashlib.sha256(data.qpos.tobytes() + data.qvel.tobytes()).hexdigest()


def benchmark(xml, steps, speed, bare, witness=False):
    model, data = start(xml)
    measurements = dict(initial=signature(data), dt=model.opt.timestep)
    cpu = time.thread_time_ns()
    start_ns = time.perf_counter_ns()
    trace = record(model, data, steps, speed, timing=measurements, bare=bare, witness=witness)
    wall = time.perf_counter_ns() - start_ns
    measurements.update(
        wall_ns=wall,
        cpu_ns=time.thread_time_ns() - cpu,
        final=signature(data),
        final_time=data.time,
        rtf=data.time * 1e9 / wall,
    )
    return trace, measurements


def frozen_input(group, stem):
    folder = ROOT / "v2" / group
    sealed = {
        "cells": "c9d63d2e653d932dfad0f48f5fc5b81a7ceaaf1803684b1d027a4e8ec85d8036",
        "layers_exact": "c2103b16dd707aef7ec5a90e0748c88e563a3b6b4799546571a9e6b59e7f6ff8",
    }
    content = (folder / "ledger.jsonl").read_bytes()
    if hashlib.sha256(content).hexdigest() != sealed[group]:
        raise ValueError("changed input ledger")
    entries = [json.loads(line) for line in content.splitlines()]
    checks = {"ledger_sha256": sealed[group]}
    for ext in ("xml", "npz"):
        path = folder / f"{stem}.{ext}"
        key = f"{ext}_sha256"
        expected = next(row[key] for row in entries if row["stem"] == stem and key in row)
        if digest(path) != expected:
            raise ValueError(f"changed input {path}")
        checks[key] = expected
    return folder, checks


def profile(folder, mode):
    folder.mkdir(parents=True, exist_ok=False)
    cases = [("layers_exact", "PB_soft")]
    if mode == "witness":
        cases = [("layers_exact", "KP_rigid")]
    elif mode == "timed":
        cases.extend(("cells", f"{i}_soft_1000us") for i in (47, 101))
    else:
        cases.extend(("layers_exact", s) for s in ("PB_rigid", "KP_rigid"))
    ledger(
        folder,
        mode,
        "rules",
        cases=cases,
        source=digest(Path(__file__)),
        command=sys.argv,
        python=sys.version,
        numpy=np.__version__,
        mujoco=mj.__version__,
        machine=platform.machine(),
        system=platform.platform(),
        clock=str(time.get_clock_info("perf_counter")),
        start_ns=time.time_ns(),
        nice=os.getpriority(os.PRIO_PROCESS, 0),
        threads={k: os.environ.get(k) for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "VECLIB_MAXIMUM_THREADS")},
    )
    for group, stem in cases:
        try:
            source, checks = frozen_input(group, stem)
            xml = (source / f"{stem}.xml").read_text()
            if mode == "level":
                xml = level_xml(xml)
            path = folder / f"{stem}.xml"
            path.write_text(xml)
            with np.load(source / f"{stem}.npz", allow_pickle=False) as original:
                t = original["t"]
                speed = original["speed"]
                if not np.all(speed == speed[0]) or not np.all(original["stroke"] == 0):
                    raise ValueError("non-constant drive")
                ledger(
                    folder,
                    stem,
                    "planned",
                    input_group=group,
                    source=checks,
                    xml_sha256=digest(path),
                    steps=len(t),
                    speed=speed[0],
                    dt=t[1],
                )
                if mode == "offline":
                    ledger(folder, stem, "diagnosed", **transport(original, stem[:2]))
                    continue
                if mode == "timed":
                    _, bare = benchmark(xml, len(t), speed[0], True)
                    ledger(folder, stem, "bare", **bare)
                z, stats = benchmark(xml, len(t), speed[0], False, mode == "witness")
                np.savetxt(
                    folder / f"{stem}.csv",
                    stats.pop("snapshots"),
                    delimiter=",",
                    fmt="%.17g",
                    header="frame,post_time,step_ns,contact_ns,ncon,nefc,solver_iterations",
                )
                used = sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file())
                if used + 1.02 * sum(a.nbytes for a in z.values()) + 2**22 > 2**31:
                    raise ValueError("storage budget")
                archive = folder / f"{stem}.npz"
                before = time.perf_counter_ns()
                np.savez_compressed(archive, **z)
                stats.update(write_ns=time.perf_counter_ns() - before, bytes=archive.stat().st_size)
                if mode == "timed":
                    stats["same_initial"] = stats["initial"] == bare["initial"]
                    stats["same_final"] = stats["final"] == bare["final"]
                if mode in ("timed", "witness"):
                    stats["changed"] = [key for key in original.files if not np.array_equal(original[key], z[key])]
                    if mode == "witness":
                        stats.update(witness_check(z))
                else:
                    stats.update(transport(z, stem[:2]))
                ledger(
                    folder,
                    stem,
                    "done",
                    npz_sha256=digest(archive),
                    **stats,
                    maxrss=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                    end_ns=time.time_ns(),
                )
                print(stem, stats["rtf"], stats.get("changed", stats.get("failures")), flush=True)
                del z
        except (ValueError, RuntimeError) as error:
            ledger(folder, stem, "failed", error=str(error))
            raise


def switch_ccd(m, choice):
    if choice == "tolerance":
        m.opt.ccd_tolerance = 1e-10
    elif choice == "iterations":
        m.opt.ccd_iterations = 140
    elif choice != "base":
        raise ValueError("unknown CCD probe")


def contact_window(m, d, frame, elapsed):
    c = d.contact
    targets = np.flatnonzero((c.flex == [0, 1]).all(1) & (c.elem == [126, 38]).all(1))
    hits = []
    for j in targets:
        load = np.zeros(6)
        mj.mj_contactForce(m, d, j, load)
        hits.append(
            dict(
                index=int(j), dist=c.dist[j], pos=c.pos[j].tolist(), force=load.tolist(), normal=c.frame[j, :3].tolist()
            )
        )
    return dict(frame=frame, step_ns=elapsed, ncon=d.ncon, peak_mm=-1000 * c.dist.min(initial=0), pair=hits)


def engine_times(xml, speed, steps, enabled):
    m, d = start(xml)
    prior = mj.get_mjcb_time()
    if prior is not None:
        raise RuntimeError("timer callback already installed")
    durations = d.timer.duration.copy()
    counts = d.timer.number.copy()
    try:
        if enabled:
            mj.set_mjcb_time(time.perf_counter)
        stats = {}
        record(m, d, steps, speed, bare=True, timing=stats)
    finally:
        if enabled:
            mj.set_mjcb_time(prior)
    stats.update(final=signature(d), steps=steps, enabled=enabled)
    if enabled:
        stats["us"] = {
            key.removeprefix("mjTIMER_"): [
                float((d.timer.duration[i] - durations[i]) * 1e6 / steps),
                int(d.timer.number[i] - counts[i]),
            ]
            for key, i in mj.mjtTimer.__members__.items()
            if key.startswith("mjTIMER_")
        }
    return stats


def engine_probe(folder, mode):
    folder.mkdir(parents=True, exist_ok=False)
    start_cpu = time.process_time()
    ledger(
        folder,
        mode,
        "rules",
        source=digest(Path(__file__)),
        mujoco=mj.__version__,
        numpy=np.__version__,
        command=sys.argv,
        cpu_start=start_cpu,
        clock=time.time_ns(),
        tolerance=1e-10,
        iterations=140,
    )
    cases = [("layers_exact", "KP_rigid")]
    if mode == "timers":
        cases.extend([("layers_exact", "PB_soft"), ("cells", "47_soft_1000us"), ("cells", "101_soft_1000us")])
    for group, stem in cases:
        source, checks = frozen_input(group, stem)
        xml = (source / f"{stem}.xml").read_text()
        ledger(folder, stem, "input", **checks)
        with np.load(source / f"{stem}.npz", allow_pickle=False) as z:
            speed = float(z["speed"][0])
            if mode == "timers":
                steps = min(len(z["t"]), 1800)
                for enabled in (False, True):
                    stats = engine_times(xml, speed, steps, enabled)
                    expected = hashlib.sha256(z["qpos"][steps].tobytes() + z["qvel"][steps].tobytes()).hexdigest()
                    ledger(folder, stem, "timer", **stats, same=stats["final"] == expected)
                    print(stem, enabled, stats["step_ns"] / steps / 1000, stats["final"] == expected, flush=True)
            elif mode == "probe":
                for choice in ("base", "tolerance", "iterations"):
                    m, d = start(xml)
                    probe = dict(qpos=z["qpos"], qvel=z["qvel"], choice=choice, window=[])
                    stats = {}
                    record(m, d, 1747, speed, timing=stats, bare=True, probe=probe)
                    ledger(
                        folder,
                        choice,
                        "prefix",
                        **stats,
                        state=probe["state"],
                        window=probe["window"],
                        tolerance=m.opt.ccd_tolerance,
                        iterations=m.opt.ccd_iterations,
                    )
                    print(choice, probe["window"][3], flush=True)
            else:
                root = ET.fromstring(xml)
                root.find("option").set("ccd_" + mode, "1e-10" if mode == "tolerance" else "140")
                micro(
                    folder,
                    stem,
                    ET.tostring(root, encoding="unicode"),
                    speed,
                    len(z["t"]),
                    lambda trace: transport(trace, "KP"),
                )
    ledger(folder, mode, "end", cpu_seconds=time.process_time() - start_cpu)


def tight_pb(folder):
    start_cpu = time.process_time()
    folder.mkdir(parents=True, exist_ok=False)
    stem = "PB_soft"
    source, checks = frozen_input("layers_exact", stem)
    root = ET.parse(source / f"{stem}.xml").getroot()
    root.find("option").set("ccd_tolerance", "1e-10")
    xml = ET.tostring(root, encoding="unicode")
    path = folder / f"{stem}.xml"
    path.write_text(xml)
    ledger(
        folder,
        stem,
        "planned",
        source=checks,
        command=sys.argv,
        code=digest(Path(__file__)),
        xml_sha256=digest(path),
        steps=3000,
        speed=0.5,
        mujoco=mj.__version__,
    )
    z, stats = benchmark(xml, 3000, 0.5, False)
    np.savetxt(
        folder / f"{stem}.csv",
        stats.pop("snapshots"),
        delimiter=",",
        fmt="%.17g",
        header="frame,post_time,step_ns,contact_ns,ncon,nefc,solver_iterations",
    )
    stats.update(transport(z, "PB"))
    with io.BytesIO() as buffer:
        np.savez_compressed(buffer, **z)
        used = sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file())
        if used + buffer.tell() + 2**20 > 2**31:
            ledger(folder, stem, "failed", error="storage budget", **stats)
            raise ValueError("storage budget")
        archive = folder / f"{stem}.npz"
        archive.write_bytes(buffer.getbuffer())
    ledger(folder, stem, "done", cpu_seconds=time.process_time() - start_cpu, npz_sha256=digest(archive), **stats)


def island_stats(d):
    if d.nisland > mj.mjNISLAND:
        raise ValueError("unobservable island")
    rows = []
    for island in range(d.nisland):
        count = int(d.solver_niter[island])
        if count:
            last = d.solver[island * mj.mjNSOLVER + count - 1]
            rows.append((island, count, last.gradient, last.improvement, last.neval))
        else:
            rows.append((island, 0, 0.0, 0.0, 0))
    return rows


def solver_xml(xml, case):
    root = ET.fromstring(xml)
    option = root.find("option")
    if "solver" in option.attrib or "jacobian" in option.attrib or option.get("ccd_tolerance") != "1e-10":
        raise ValueError("requires unmodified PB reference options")
    if case == "base":
        return xml
    if case == "cg":
        option.set("solver", "CG")
    elif case == "dense":
        option.set("jacobian", "dense")
    else:
        raise ValueError("unknown solver case")
    return ET.tostring(root, encoding="unicode")


SOLVER_LIMITS = dict(depth_mm=1.0, arrival_s=0.005, bend_mm=0.1, node_mm=2.0, peak_fraction=0.1, momentum_ns=0.01)


def packet_metrics(z):
    nodes = z["nodes"]
    count = nodes.shape[1] // 3
    moments = z["qvel"].reshape(len(nodes), 3 * count, 3)
    momentum = 0.03 * moments[:, : 2 * count].mean(1) + 0.15 * moments[:, 2 * count :].mean(1)
    c = z["contacts"]
    totals = np.bincount(c[:, 0].astype(int), weights=c[:, 6], minlength=len(nodes))
    centered = nodes[:, 2 * count :] - nodes[:, 2 * count :].mean(1)[:, None]
    bends = np.linalg.svd(centered, compute_uv=False)[:, -1] * 1000 / math.sqrt(count)
    stats = layer_stats(z)
    stats.update(
        peak_n=totals.max(),
        peak_frame=int(totals.argmax()),
        depth_mm=-1000 * c[:, 5].min(),
        bend_frame=int(bends.argmax()),
        worst=c[c[:, 5].argmin()].tolist(),
        contact_count=len(c),
    )
    return stats, momentum


def reduce_witness(z):
    # Row order and all identities survive. Hash complete unrounded bases and local wrenches per frame.
    bases = z.pop("contact_frame")
    loads = z.pop("contact_force")
    c = z["contacts"]
    offsets = np.searchsorted(c[:, 0], np.arange(len(z["t"]) + 1))
    keep = []
    hashes = []
    for i, (a, b) in enumerate(zip(offsets[:-1], offsets[1:], strict=True)):
        h = hashlib.sha256(bases[a:b].tobytes())
        h.update(loads[a:b].tobytes())
        hashes.append(h.hexdigest())
        if b > a:
            keep.extend((a + c[a:b, 5].argmin(), a + c[a:b, 6].argmax()))
            if i == 2411:
                keep.extend(range(a, b))
    ids = np.unique(np.array(keep, dtype=int))
    z.update(kept_rows=ids, kept_frame=bases[ids], kept_force=loads[ids], frame_sha256=np.array(hashes))
    world = np.einsum("ni,nij->nj", loads[:, :3], bases)
    z["external_n"] = np.stack(
        [np.bincount(c[:, 0].astype(int), weights=(c[:, 1] >= 0) * axis, minlength=len(z["t"])) for axis in world.T],
        axis=1,
    )


def solver_run(xml, reference, case):
    model, data = start(xml)
    if (model.opt.timestep, model.opt.iterations, model.opt.tolerance, model.opt.ccd_tolerance) != (
        0.0005,
        100,
        1e-8,
        1e-10,
    ):
        raise ValueError("unexpected compiled limits")
    if not (np.array_equal(data.qpos, reference["qpos"][0]) and np.array_equal(data.qvel, reference["qvel"][0])):
        raise ValueError("unexpected initial state")
    timing = dict(convergence=[], initial=signature(data), sparse=bool(mj.mj_isSparse(model)), nv=model.nv)
    begin = time.perf_counter_ns()
    z = record(model, data, 3000, 0.5, timing=timing, witness=True)
    timing.update(wall_ns=time.perf_counter_ns() - begin, final=signature(data))
    rows = np.array([(k, *row) for k, frame in enumerate(timing.pop("convergence")) for row in frame])
    z["islands"] = rows
    z["timing"] = np.array(timing.pop("snapshots"))
    if not all(np.array_equal(z[k], reference[k]) for k in ("t", "speed", "stroke")):
        raise ValueError("drive or clock mismatch")
    caps = rows[:, 2] >= model.opt.iterations
    gradient = rows[:, 3] < model.opt.tolerance
    improvement = (rows[:, 4] > 0) & (rows[:, 4] < model.opt.tolerance)
    unknown = (rows[:, 2] > 0) & ~caps & ~gradient & ~improvement
    stats, p = packet_metrics(z)
    old, old_p = packet_metrics(reference)
    deviations = np.linalg.norm(z["nodes"] - reference["nodes"], axis=2) * 1000
    errors = dict(
        depth_mm=stats["depth_mm"],
        node_mm=deviations.max(),
        bend_mm=abs(stats["bend_rms_mm"] - old["bend_rms_mm"]),
        peak_fraction=abs(stats["peak_n"] / old["peak_n"] - 1),
        momentum_ns=np.linalg.norm(p - old_p, axis=1).max(),
        arrival_s=None if stats["arrival_s"] is None else abs(stats["arrival_s"] - old["arrival_s"]),
    )
    failures = [k for k, v in errors.items() if v is None or not math.isfinite(v) or v > SOLVER_LIMITS[k]]
    if caps.any():
        failures.append("iteration_cap")
    if unknown.any() and case == "cg":
        failures.append("unconfirmed_cg_stop")
    if case == "base" and any(not np.array_equal(z[k], reference[k]) for k in reference):
        failures.append("baseline_drift")
    stats.update(
        errors=errors,
        failures=failures,
        cap_frames=len(np.unique(rows[caps, 0])),
        unclear_frames=len(np.unique(rows[unknown, 0])),
        max_iterations=rows[:, 2].max(),
        mean_iterations=z["timing"][:, -1].mean(),
        **timing,
    )
    reduce_witness(z)
    return z, stats


def solver_matrix(folder):
    folder.mkdir(parents=True, exist_ok=False)
    source = ROOT / "engine" / "tight_pb" / "PB_soft.xml"
    if (
        digest(source) != "42211aaedeca0f83ebfd0b590b0f47e239a737b824cd3de97e9765eaf69de072"
        or digest(source.with_suffix(".npz")) != "ff7e50e2bc8b6657b706bff24d65cbf8fe5331eba084a4a9ef8a4cc3ad5c10b2"
    ):
        raise ValueError("changed PB source")
    with np.load(source.with_suffix(".npz"), allow_pickle=False) as src:
        reference = dict(src)
    plan = {case: solver_xml(source.read_text(), case) for case in ("base", "cg", "dense")}
    ledger(
        folder,
        "matrix",
        "rules",
        cases=list(plan),
        limits=SOLVER_LIMITS,
        command=sys.argv,
        source=digest(Path(__file__)),
        reference=digest(source.with_suffix(".npz")),
        xml=digest(source),
        mujoco=mj.__version__,
        numpy=np.__version__,
        python=sys.version,
        nice=os.getpriority(os.PRIO_PROCESS, 0),
        platform=platform.platform(),
        cap_reject=True,
        unknown_cg_reject=True,
    )
    for case, xml in plan.items():
        path = folder / f"{case}.xml"
        path.write_text(xml)
        ledger(folder, case, "planned", xml_sha256=digest(path), steps=3000, speed=0.5)
    for case, xml in plan.items():
        ledger(folder, case, "started", start_ns=time.time_ns())
        try:
            _, bare = benchmark(xml, 3000, 0.5, True)
            ledger(folder, case, "bare", **bare)
            z, stats = solver_run(xml, reference, case)
            if bare["final"] != stats["final"]:
                stats["failures"].append("bare_mismatch")
            path = folder / f"{case}.npz"
            before = time.perf_counter_ns()
            with io.BytesIO() as buf:
                np.savez_compressed(buf, **z)
                used = sum(p.stat().st_size for p in folder.iterdir())
                if used + buf.tell() + 2**20 > 250 * 2**20:
                    raise ValueError("archive cap")
                path.write_bytes(buf.getbuffer())
            del z
            ledger(
                folder,
                case,
                "done",
                **stats,
                write_ns=time.perf_counter_ns() - before,
                npz_sha256=digest(path),
                size=path.stat().st_size,
                maxrss=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
            )
            print(case, stats["failures"], flush=True)
        except (ValueError, RuntimeError) as exc:
            ledger(folder, case, "failed", error=str(exc))
            print(case, exc, flush=True)


def grid_xml(coarse, micros):
    if micros not in (500, 1000):
        raise ValueError("unregistered timestep")
    root = ET.fromstring(layer_xml("PB", False, coarse))
    opt = root.find("option")
    opt.set("ccd_tolerance", "1e-10")
    if micros == 1000:
        opt.set("timestep", ".001")
    return ET.tostring(root, encoding="unicode")


def common_ids(coarse):
    nx, ny = (5, 3) if coarse else (7, 5)
    ids = [i * ny + j for i, j in product((0, nx // 2, nx - 1), (0, ny // 2, ny - 1))]
    return [2 * k + s for k in ids for s in (0, 1)] + [2 * nx * ny + k for k in ids]


def grid_metrics(z, reference, coarse, stride):
    stats, p = packet_metrics(z)
    old, old_p = packet_metrics(reference)
    x = z["nodes"][:, common_ids(coarse)]
    y = reference["nodes"][::stride, common_ids(False)]
    if not np.array_equal(x[0], y[0]) or not np.array_equal(z["t"], reference["t"][::stride]):
        raise ValueError("common point or clock mismatch")
    delta = 1000 * np.linalg.norm((x - x[0]) - (y - y[0]), axis=2)

    def ends(data):
        a, b, c = np.split(data["nodes"][1499 * round(0.001 / data["t"][1])], 3)
        inner = c.mean(0)
        return np.array([inner, (a.mean(0) + b.mean(0) + 10 * inner) / 12])

    errors = dict(
        depth_mm=stats["depth_mm"],
        node_mm=delta.max(),
        bend_mm=abs(stats["bend_rms_mm"] - old["bend_rms_mm"]),
        peak_fraction=abs(stats["peak_n"] / old["peak_n"] - 1),
        momentum_ns=np.linalg.norm(p - old_p[::stride], axis=1).max(),
        arrival_s=None if stats["arrival_s"] is None else abs(stats["arrival_s"] - old["arrival_s"]),
        end_mm=1000 * np.linalg.norm(ends(z) - ends(reference), axis=1).max(),
    )
    failures = [k for k, v in errors.items() if v is None or not math.isfinite(v) or v > GRID_LIMITS[k]]
    rows = z["islands"]
    caps = rows[:, 2] >= 100
    unclear = (rows[:, 2] > 0) & ~caps & (rows[:, 3] >= 1e-8) & ~((rows[:, 4] > 0) & (rows[:, 4] < 1e-8))
    if caps.any():
        failures.append("iteration_cap")
    return dict(
        **stats,
        errors=errors,
        failures=failures,
        max_iter=rows[:, 2].max(),
        cap_frames=len(np.unique(rows[caps, 0])),
        unclear_frames=len(np.unique(rows[unclear, 0])),
    )


GRID_LIMITS = dict(**SOLVER_LIMITS, end_mm=5.0)


def grid_matrix(folder):
    base = ROOT.parent / "solver_matrix/pb01/base.npz"
    if (
        digest(base) != "1f8fedcf48a84f4ef971b63d3bc260ebbebfeae1ae2859bd7a30b6573090d5d1"
        or grid_xml(False, 500) != base.with_suffix(".xml").read_text()
    ):
        raise ValueError("changed reference")
    folder.mkdir(parents=True, exist_ok=False)
    with np.load(base, allow_pickle=False) as src:
        reference = {k: src[k] for k in ("nodes", "t", "qvel", "contacts")}
    ledger(
        folder,
        "grid",
        "rules",
        limits=GRID_LIMITS,
        base=digest(base),
        base_xml=digest(base.with_suffix(".xml")),
        source=digest(Path(__file__)),
        command=sys.argv,
        mujoco=mj.__version__,
        numpy=np.__version__,
        python=sys.version,
        platform=platform.platform(),
        nice=os.getpriority(os.PRIO_PROCESS, 0),
        stop="warning, broken clock, overlap, nonfinite state or archive cap",
        reject="iteration cap; independent off-face >1mm",
        fine_ids=common_ids(False),
    )
    plan = [("fine1000", False, 1000), ("coarse500", True, 500), ("coarse1000", True, 1000)]
    for case, coarse, us in plan:
        path = folder / f"{case}.xml"
        path.write_text(grid_xml(coarse, us))
        ledger(folder, case, "planned", xml_sha256=digest(path), ids=common_ids(coarse), steps=1500000 // us, speed=0.5)
    for case, coarse, us in plan:
        ledger(folder, case, "started", start_ns=time.time_ns())
        m, d = start((folder / f"{case}.xml").read_text())
        timing = dict(convergence=[])
        try:
            before = time.perf_counter_ns()
            z = record(m, d, 1500000 // us, 0.5, timing=timing, witness=True)
            wall = time.perf_counter_ns() - before
            if not np.isfinite(z["qpos"]).all() or not np.isfinite(z["qvel"]).all():
                raise ValueError("nonfinite trajectory")
            z["islands"] = np.array([(k, *r) for k, rows in enumerate(timing.pop("convergence")) for r in rows])
            z["timing"] = np.array(timing.pop("snapshots"))
            z["warnings"] = d.warning.number.copy()
            stats = grid_metrics(z, reference, coarse, us // 500)
            path = folder / f"{case}.npz"
            before = time.perf_counter_ns()
            with io.BytesIO() as buf:
                np.savez_compressed(buf, **z)
                if sum(p.stat().st_size for p in folder.iterdir()) + buf.tell() + 2**20 > 250 * 2**20:
                    raise ValueError("archive cap")
                path.write_bytes(buf.getbuffer())
            del z
            ledger(
                folder,
                case,
                "done",
                **stats,
                **timing,
                wall_ns=wall,
                write_ns=time.perf_counter_ns() - before,
                size=path.stat().st_size,
                npz_sha256=digest(path),
                warnings=d.warning.number.tolist(),
                nv=m.nv,
                sparse=bool(mj.mj_isSparse(m)),
                disableflags=m.opt.disableflags,
                solref=m.flex_solref.tolist(),
                last_B=np.unique(d.efc_KBIP[:, 1]).tolist(),
                maxrss=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
            )
            print(case, stats["failures"], flush=True)
        except Exception as exc:
            ledger(folder, case, "failed", error=str(exc), warnings=d.warning.number.tolist())
            raise


if __name__ == "__main__":
    main()
