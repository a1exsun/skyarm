"""Read raw measurements only. SI inputs, mm and degrees in reports."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

DT = 0.001
READ = 0.2


def register(reference, nodes):
    """Least-squares proper rotation, row-vector world to material coordinates."""
    centered = nodes - nodes.mean(axis=1, keepdims=True)
    u, _, vt = np.linalg.svd(centered.transpose(0, 2, 1) @ (reference - reference.mean(axis=0)))
    u[:, :, 2] *= np.linalg.det(u @ vt)[:, None]
    rot = u @ vt
    return centered @ rot + reference.mean(axis=0), rot


def deformation(nodes, cargo, anchor):
    ref = nodes[anchor]
    aligned, rot = register(ref, nodes)
    delta = (aligned - ref) * 1000
    core = np.einsum("ti,tij->tj", cargo - nodes.mean(axis=1), rot)
    rms = np.sqrt(np.sum(delta**2, axis=2).mean(axis=1))
    return rms, np.linalg.norm(core - core[anchor], axis=1) * 1000, delta


def rotation(q):
    if not np.allclose(np.linalg.norm(q, axis=1), 1, atol=1e-6, rtol=0):
        raise ValueError("invalid quaternion")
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


def extent(r, size):
    if len(size) == 3:
        return abs(r) @ size
    axis = abs(r[:, :, 2])
    return size[0] * np.sqrt(np.maximum(0, 1 - axis**2)) + size[1] * axis


def crossing(x):
    hits = np.flatnonzero((x[:-1] < READ) & (x[1:] >= READ))
    return int(hits[0] + 1) if len(hits) and x[0] < READ else None


def validate(d, dt=DT):
    n = len(d["t"])
    if not n or not np.allclose(d["t"], np.arange(n) * dt, atol=1e-8, rtol=0):
        raise ValueError("clock")
    for k in ("xpos", "xquat", "qpos", "qvel", "nodes", "force", "stroke", "speed"):
        if len(d[k]) != n or not np.isfinite(d[k]).all():
            raise ValueError(k)
    c = d["contacts"]
    if c.ndim != 2 or c.shape[1] != 10 or not np.isfinite(c).all() or np.any(c[:, 6] < -1e-7):
        raise ValueError("contacts")
    if (c[:, :5] != np.floor(c[:, :5])).any() or (c[:, 0] < 0).any() or (c[:, 0] >= n).any():
        raise ValueError("bad contact index")
    if (c[:, 1:3] < -1).any() or (c[:, 1:3] >= len(d["geom_names"])).any():
        raise ValueError("geom id")


def pair(d, a, b):
    c = d["contacts"]
    ids = list(d["geom_names"])
    i, j = [ids.index(s) if s != "bag" else -1 for s in (a, b)]
    return c[((c[:, 1] == i) & (c[:, 2] == j)) | ((c[:, 2] == i) & (c[:, 1] == j))]


def press(d):
    t = d["t"]
    if len(t) < 1900:
        raise ValueError("short press")
    nodes = d["nodes"]
    core = d["xpos"][:, list(d["body_names"]).index("cargo")]
    rms, relative, delta = deformation(nodes, core, 399)
    inside = (abs(nodes[0, :, :2]) < [0.080, 0.057]).all(axis=1) & (nodes[0, :, 2] > nodes[0, :, 2].mean() + 0.02)
    if not inside.any():
        raise ValueError("missing center patch")
    dent = -delta[:, inside, 2].mean(axis=1)
    c = pair(d, "bag", "plate")
    force = np.bincount(c[:, 0].astype(int), weights=c[:, 6], minlength=len(t))
    command = np.clip(np.minimum(t - 0.4, 1.4 - t) * 0.24, 0, 0.07)
    actual = 0.12 - d["xpos"][:, list(d["body_names"]).index("ram"), 2]
    if not np.allclose(d["stroke"], command, atol=1e-9) or not np.allclose(
        d["force"], np.clip(800 * (command - actual), -12, 12), atol=1e-6
    ):
        raise ValueError("inconsistent drive")
    if np.max(abs(d["force"])) > 12.00001 or not force.any():
        raise ValueError("invalid load")
    rows = []
    for start, stop in [(300, 400), (600, 700), (900, 1100), (1200, 1300), (1800, 1900)]:
        s = slice(start, stop)
        rows.append(
            dict(
                start_ms=start,
                stop_ms=stop,
                rms=rms[s].mean(),
                dent=dent[s].mean(),
                center_drop=1000 * (nodes[399, :, 2].mean() - nodes[s, :, 2].mean()),
                core=relative[s].mean(),
                ram=d["force"][s].mean(),
                contact=force[s].mean(),
                command=1000 * d["stroke"][s].mean(),
                actual=1000 * actual[s].mean(),
                patch_mean=np.linalg.norm(delta[s][:, inside], axis=2).mean(),
                vertical=1000 * (nodes[399, inside, 2].mean() - nodes[s][:, inside, 2].mean()),
            )
        )
    roof = [
        dict(
            vertex=i,
            x_mm=nodes[0, i, 0] * 1000,
            y_mm=nodes[0, i, 1] * 1000,
            hold_z=delta[900:1100, i, 2].mean(),
            released_z=delta[1800:1900, i, 2].mean(),
        )
        for i in np.flatnonzero(nodes[0, :, 2] > 0.06)
    ]
    return (
        rows,
        roof,
        dict(
            max_rms=rms.max(),
            max_core=relative.max(),
            min_z=1000 * (nodes[:, :, 2].min() - 0.003),
            peak_ram=abs(d["force"]).max(),
            peak_contact=force.max(),
            plate_overlap=-1000 * c[:, 5].min(),
            residual_contact=force[1800:].max(),
            max_speed=np.linalg.norm(np.diff(nodes, axis=0), axis=2).max() / DT,
        ),
    )


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def obstructed(target, center, rot, half):
    """From target towards -y, clipped at one metre behind belt centre."""
    p = (target - center) @ rot
    direction = -rot[1]
    lo, hi = 0.0, target[1] + 1
    for x, v, h in zip(p, direction, half, strict=True):
        if abs(v) < 1e-10:
            if abs(x) > h:
                return False
        else:
            a, b = sorted(((-h - x) / v, (h - x) / v))
            lo, hi = max(lo, a), min(hi, b)
    return bool(lo <= hi)


def contact_slip(d, name, p, r, stop, dt=DT):
    c = pair(d, name, "belt")
    c = c[(c[:, 0] <= stop) & (c[:, 6] > 0)]
    if not len(c):
        return None
    i = c[:, 0].astype(int)
    local = np.einsum("ti,tij->tj", c[:, 7:] - p[i], r[i])
    v = np.gradient(p, dt, axis=0)[i] + np.einsum("tij,tj->ti", np.gradient(r, dt, axis=0)[i], local)
    v[:, 0] -= d["speed"][i]
    w = np.bincount(i, weights=c[:, 6])
    slip = np.bincount(i, weights=c[:, 6] * np.linalg.norm(v[:, :2], axis=1))
    return 1000 * dt * (slip[w > 0] / w[w > 0]).sum()


def arrival(hit, sub, force, weight, edge, bottom, z, half_width=0.35):
    if np.any(z < 0):
        return "dropped"
    if np.any(edge > half_width):
        return "overhang"
    half = 10 * sub
    if hit is None or hit < half or hit + half >= len(force):
        return "untracked"
    window = slice(hit - half, hit + half + 1)
    if force[hit] <= 0:
        return "bounce" if np.any(force[hit + 1 :] > 0) else "lost"
    if np.max(abs(bottom[window])) > 0.001 or np.min(z[window]) <= 0:
        return "height"
    if min(force[hit - half : hit].mean(), force[hit + 1 : hit + half + 1].mean()) < 0.1 * weight:
        return "weak"
    return "normal"


def feed(d, xml, dt=DT, detailed=False):
    half_width = float(xml.find(".//geom[@name='belt']").get("size").split()[1])
    names = list(d["body_names"])
    nodes = d["nodes"]
    p = {"bag": nodes.mean(axis=1)}
    _, fit = register(nodes[0], nodes)
    # Use seam rows at opposite ends to track the material x-axis.
    axis = nodes[0, -1] - nodes[0, 0]
    axis[2] = 0
    # Principal in-plane axis, with the sign fixed by mesh ordering.
    _, basis = np.linalg.eigh(np.cov(nodes[0, :, :2].T))
    axis[:2] = basis[:, -1] * np.sign(axis[:2] @ basis[:, -1])
    direction = {"bag": fit @ axis}
    edge = {"bag": abs(nodes[:, :, 1]).max(axis=1) + 0.003}
    rot = {}
    sizes = {}
    for name in ("box", "letter", "upright", "large", "drum"):
        j = names.index(name)
        p[name] = d["xpos"][:, j]
        r = rot[name] = rotation(d["xquat"][:, j])
        size = sizes[name] = np.fromstring(xml.find(f".//geom[@name='{name}']").get("size"), sep=" ")
        edge[name] = abs(p[name][:, 1]) + extent(r, size)[:, 1]
        direction[name] = r[:, :, 2 if name == "drum" else 0]
    result = []
    for name, pos in p.items():
        hit = crossing(pos[:, 0])
        end = len(pos) - 1 if hit is None else hit
        ground = pair(d, name, "belt")
        active = ground[ground[:, 6] > 0, 0]
        entry = int(active.min()) if active.size else None
        row = dict(
            item=name,
            entry_ms=entry if dt == DT or entry is None else entry * dt * 1000,
            over_frames=int(np.sum(edge[name] > half_width)),
            over_read_mm=1000 * (edge[name][end] - half_width) if hit is not None else None,
            min_y_mm=1000 * pos[:, 1].min(),
            max_y_mm=1000 * pos[:, 1].max(),
            read_ms=hit if dt == DT or hit is None else hit * dt * 1000,
            belt=d["speed"][0],
            over_mm=1000 * (edge[name].max() - half_width),
            lag_mm=1000 * ((d["speed"][:end] * dt).sum() - pos[end, 0] + pos[0, 0]),
            slip_mm=contact_slip(d, name, pos, rot[name], end, dt) if name in rot else None,
            spin_rad=None,
        )
        if detailed:
            sub = round(DT / dt)
            force = np.bincount(ground[:, 0].astype(int), weights=ground[:, 6], minlength=len(pos))
            if name == "bag":
                bottom = nodes[:, :, 2].min(axis=1) - 0.003
                mass = 0.48
                outside = (nodes[:, :, 1].min(axis=1) > half_width + 0.003) | (
                    nodes[:, :, 1].max(axis=1) < -half_width - 0.003
                )
            else:
                support = extent(rot[name], sizes[name])
                bottom = pos[:, 2] - support[:, 2]
                mass = float(xml.find(f".//geom[@name='{name}']").get("mass"))
                outside = abs(pos[:, 1]) - support[:, 1] > half_width
            reason = arrival(hit, sub, force, 9.81 * mass, edge[name], bottom, pos[:, 2], half_width)
            if outside.any():
                reason = "dropped"
            if hit is not None and hit >= 10 * sub and hit + 10 * sub < len(pos):
                if not pos[hit - 10 * sub, 0] < READ <= pos[hit + 10 * sub, 0] and reason == "normal":
                    reason = "untracked"
            row.update(
                arrival=reason,
                half_width_mm=1000 * half_width,
                over_700_mm=1000 * (edge[name].max() - 0.35),
                support_before_N=force[hit - 10 * sub : hit].mean() if hit is not None and hit >= 10 * sub else None,
                support_after_N=force[hit + 1 : hit + 1 + 10 * sub].mean()
                if hit is not None and hit + 10 * sub < len(pos)
                else None,
                last_support_ms=active.max() / sub if active.size else None,
                z_min_mm=1000 * pos[:, 2].min(),
                read_z_mm=1000 * pos[hit, 2] if hit is not None else None,
                read_force_N=force[hit] if hit is not None else None,
            )
        if name == "drum":
            r = rot[name]
            row["spin_rad"] = np.abs(np.sum(np.diff(r[: end + 1, :, 0], axis=0) * r[:end, :, 1], axis=1)).sum()
        for phase, i in [("entry", entry), ("read", hit)]:
            if i is None:
                continue
            v = direction[name][i]
            row.update(
                {
                    phase + "_x": pos[i, 0] * 1000,
                    phase + "_y": pos[i, 1] * 1000,
                    phase + "_yaw": np.degrees(np.arctan2(v[1], v[0])),
                    phase + "_roll": np.degrees(np.arctan2(rot[name][i, 2, 1], rot[name][i, 2, 2]))
                    if name not in ("drum", "bag")
                    else None,
                    phase + "_tilt": np.degrees(np.arcsin(np.clip(v[2], -1, 1))),
                    phase + "_blocked": obstructed(pos[i], p["box"][i], rot["box"][i], sizes["box"])
                    if name == "letter"
                    else None,
                }
            )
        result.append(row)
    return result


def contacts(d):
    names = [*d["geom_names"], "bag"]
    c = d["contacts"]
    pairs = np.sort(c[:, 1:3].astype(int), axis=1)
    keys, index = np.unique(pairs, axis=0, return_inverse=True)
    result = []
    for j, (a, b) in enumerate(keys):
        rows = c[index == j]
        worst = rows[rows[:, 5].argmin()]
        result.append(
            dict(
                a=names[a],
                b=names[b],
                frames=len(np.unique(rows[:, 0])),
                worst_ms=int(worst[0]),
                depth_mm=-1000 * worst[5],
                peak_N=rows[:, 6].max(),
            )
        )
    return result


def stability(d, xml, dt=DT):
    nodes = d["nodes"]
    faces = np.fromstring(xml.find(".//flex").get("element"), sep=" ", dtype=int).reshape(-1, 3)
    a, b, c = (nodes[:, faces[:, i]] for i in range(3))
    normal = np.cross(b - a, c - a)
    area = np.linalg.norm(normal, axis=2)
    volume = np.einsum("tij,tij->t", normal, a) / 6
    if (volume <= 0).any() or (area <= 0).any():
        raise ValueError("collapsed shell")
    cargo = d["xpos"][:, list(d["body_names"]).index("cargo")]
    rms, core, _ = deformation(nodes, cargo, 0)
    return dict(
        min_volume_ratio=volume.min() / volume[0],
        min_face_ratio=(area / area[0]).min(),
        max_node_mps=np.linalg.norm(np.diff(nodes, axis=0), axis=2).max() / dt,
        max_step_core_mm=np.max(np.abs(np.diff(core))),
        core_from_release_mm=core.max(),
        rms_from_release_mm=rms.max(),
    )


def legacy(args):
    args.output.mkdir(parents=True, exist_ok=True)
    tables = {"roof": [], "press": [], "loads": [], "feed": [], "contacts": [], "stability": []}
    hashes = {"report.json": digest(args.root / "report.json")}
    settings = json.loads((args.root / "report.json").read_text())
    tables["proposals"] = []
    for case in ("press", "42", "47"):
        for suffix in ("soft", "rigid"):
            tag = f"{case}_{suffix}"
            path = args.root / f"{tag}.npz"
            xml = path.with_suffix(".xml")
            for file in (path, xml):
                hashes[file.name] = digest(file)
            with np.load(path, allow_pickle=False) as raw:
                d = dict(raw)
            validate(d)
            tree = ET.parse(xml)
            tables["stability"].append(dict(run=tag, **stability(d, tree)))
            names = list(d["body_names"])
            common = [names.index(k) for k in sorted(names) if k not in ("shell", "world") and not k.startswith("v")]
            start = dict(nodes=d["nodes"][0], speed=d["speed"], xyz=d["xpos"][0, common], quat=d["xquat"][0, common])
            if suffix == "soft":
                if "shell" in names or not np.allclose(
                    d["nodes"],
                    d["xpos"][:, [names.index(f"v{i}") for i in range(d["nodes"].shape[1])]],
                    atol=1e-9,
                    rtol=0,
                ):
                    raise ValueError("untracked soft vertices")
                if tables["stability"][-1]["rms_from_release_mm"] < 1e-6:
                    raise ValueError("rigid motion only")
                reference = start
                command = d["stroke"]
            elif not all(
                np.allclose(start[k], v, atol=1e-9, rtol=0) for k, v in reference.items()
            ) or not np.array_equal(d["stroke"], command):
                raise ValueError("unmatched inputs")
            if suffix == "rigid" and tables["stability"][-1]["rms_from_release_mm"] > 1e-6:
                raise ValueError("control deformed")
            for row in settings[tag]["rows"]:
                for j, y in enumerate(row["trials"]):
                    tables["proposals"].append(
                        dict(
                            run=tag, item=row["name"], proposal=j, y_mm=1000 * y, within=abs(y) + row["half"][1] <= 0.35
                        )
                    )
            tables["contacts"].extend(dict(run=tag, **row) for row in contacts(d))
            if case == "press":
                rows, roof, summary = press(d)
                tables["roof"].extend(dict(run=tag, **row) for row in roof)
                tables["press"].extend(dict(run=tag, **row) for row in rows)
                tables["loads"].append(dict(run=tag, **summary))
            else:
                tables["feed"].extend(dict(run=tag, **row) for row in feed(d, tree))
    for name, rows in tables.items():
        with (args.output / f"{name}.csv").open("w") as f:
            writer = csv.DictWriter(
                f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)), lineterminator="\n"
            )
            writer.writeheader()
            for row in rows:
                writer.writerow(
                    {k: round(float(v), 7) if isinstance(v, float | np.floating) else v for k, v in row.items()}
                )
    (args.output / "inputs.json").write_text(json.dumps(hashes, indent=2) + "\n")


def check_motion(d, xml, dt):
    """Check free joints and Cartesian sliders against post-step velocity."""
    q, v = d["qpos"], d["qvel"]
    names = list(d["body_names"])
    a = b = 0
    worst = 0.0
    for body in xml.findall("./worldbody/body"):
        j = names.index(body.get("name"))
        if body.find("freejoint") is not None:
            n = 3
            R = rotation(q[:, a + 3 : a + 7])
            spin = v[1:, b + 3 : b + 6] * dt
            angle = np.linalg.norm(spin, axis=1)
            dq = np.column_stack((np.cos(angle / 2), spin * np.sinc(angle[:, None] / (2 * np.pi)) / 2))
            worst = max(
                worst,
                abs(R[:-1] @ rotation(dq) - R[1:]).max(),
                abs(R - rotation(d["xquat"][:, j])).max(),
                abs(q[:, a : a + 3] - d["xpos"][:, j]).max(),
            )
            da, db = 7, 6
        else:
            axes = np.array([np.fromstring(k.get("axis"), sep=" ") for k in body.findall("joint")])
            n = da = db = len(axes)
            pos = np.fromstring(body.get("pos"), sep=" ")
            worst = max(worst, abs(pos + q[:, a : a + n] @ axes - d["xpos"][:, j]).max())
        worst = max(worst, abs(np.diff(q[:, a : a + n], axis=0) - dt * v[1:, b : b + n]).max())
        a += da
        b += db
    if a != q.shape[1] or b != v.shape[1] or worst > 1e-7:
        raise ValueError(f"motion mismatch {worst}")
    return float(worst)


def matched(x, y):
    return max(abs(x - 6), abs(y - 6), abs(x - y)) <= 0.1 + 1e-12


def load_test(d, sub, limit, tree):
    nodes = d["nodes"]
    if len(nodes) != 1900 * sub:
        raise ValueError("duration")
    frames = np.arange(len(nodes)) // sub
    control = np.clip(np.minimum(frames - 400, 1400 - frames) * 0.00024, 0, 0.07)
    ram = tree.find(".//body[@name='ram']")
    stroke = float(ram.get("pos").split()[2]) - d["xpos"][:, list(d["body_names"]).index("ram"), 2]
    if not np.allclose(d["stroke"], control, rtol=0, atol=1e-9) or not np.allclose(
        d["force"], np.clip(800 * (control - stroke), -limit, limit), rtol=0, atol=1e-6
    ):
        raise ValueError("drive mismatch")
    c = pair(d, "plate", "bag")
    force = np.bincount(c[:, 0].astype(int), weights=c[:, 6], minlength=len(nodes))
    mask = (abs(nodes[0, :, :2]) < [0.075, 0.05]).all(axis=1) & (nodes[0, :, 2] > 0.06)
    if mask.sum() != 6:
        raise ValueError("patch")
    height = nodes[:, mask, 2].mean(axis=1) * 1000
    baseline = height[300 * sub : 400 * sub].mean()
    cargo = d["xpos"][:, list(d["body_names"]).index("cargo")]
    rms, rel, delta = deformation(nodes, cargo, 400 * sub - 1)
    data = {}
    for name, start in [("hold", 1000), ("released", 1800)]:
        s = slice(start * sub, (start + 100) * sub)
        data[name] = dict(
            normal_N=force[s].mean(),
            drive_N=d["force"][s].mean(),
            drop_mm=baseline - height[s].mean(),
            rms_mm=rms[s].mean(),
            patch_mm=np.linalg.norm(delta[s][:, mask], axis=2).mean(),
            core_mm=rel[s].mean(),
        )
        if "plate_n" in d:
            normal = d["plate_n"][s, 2]
            tangent = d["plate_t"][s, 2]
            damping = float(ram.find("joint").get("damping"))
            residual = d["force"][s] - normal - tangent - damping * d["qvel"][s, 0] - 0.18 * d["ram_acc"][s]
            data[name].update(
                normal_z=normal.mean(),
                tangent_z=tangent.mean(),
                net_z=(normal + tangent).mean(),
                balance_max_N=abs(residual).max(),
            )
    return data


def inspect_run(path):
    tree = ET.parse(path.with_suffix(".xml"))
    dt = float(tree.find("option").get("timestep"))
    sub = round(DT / dt)
    if sub not in (1, 2, 4) or not np.isclose(sub * dt, DT, atol=1e-12, rtol=0):
        raise ValueError("step")
    with np.load(path, allow_pickle=False) as z:
        d = dict(z)
    validate(d, dt)
    names = list(d["body_names"])
    soft = "shell" not in names
    if soft and not np.allclose(
        d["nodes"], d["xpos"][:, [names.index(f"v{i}") for i in range(d["nodes"].shape[1])]], rtol=0, atol=1e-9
    ):
        raise ValueError("node mismatch")
    common = [names.index(k) for k in sorted(names) if k not in ("shell", "world") and not k.startswith("v")]
    layout = np.concatenate(
        [d["nodes"][0].ravel(), d["xpos"][0, common].ravel(), rotation(d["xquat"][0, common]).ravel()]
    )
    key = hashlib.sha256(np.rint(layout * 1e8).astype("<i8").tobytes()).hexdigest()
    result = dict(substeps=sub, soft=soft, layout=key, motion_error=check_motion(d, tree, dt), **stability(d, tree, dt))
    if soft != (result["rms_from_release_mm"] > 1e-6):
        raise ValueError("invalid deformation control")
    c = d["contacts"]
    worst = c[c[:, 5].argmin()]
    result.update(depth_mm=-1000 * worst[5], worst_ms=worst[0] / sub, depth_ok=bool(worst[5] >= -0.001))
    if "ram" in names:
        limit = float(tree.find("./actuator/position").get("forcerange").split()[1])
        result.update(limit=limit, **load_test(d, sub, limit, tree))
    else:
        rows = feed(d, tree, dt, True)
        result.update(
            items=rows,
            environment_contacts=[
                row for row in contacts(d) if set([row["a"], row["b"]]) & {"floor", "rail_l", "rail_r"}
            ],
            edge_ok=all(x["over_frames"] == 0 for x in rows),
            arrival_ok=all(
                x["entry_ms"] is not None and x["read_ms"] is not None and x["entry_ms"] < x["read_ms"] for x in rows
            ),
        )
    return result


def attempts(events):
    plans = {}
    terminal = {}
    started = set()
    for row in events:
        stem = row["stem"]
        if row["status"] == "audit" and stem in terminal:
            continue
        if not stem or stem != Path(stem).name or stem in terminal:
            raise ValueError("duplicate or unsafe attempt")
        if row["status"] == "planned":
            if stem in plans or started:
                raise ValueError("duplicate plan")
            plans[stem] = row
        elif row["status"] == "started":
            if stem not in plans or stem in started:
                raise ValueError("missing or duplicate start")
            started.add(stem)
        elif row["status"] == "done":
            if stem not in started:
                raise ValueError("missing plan")
            terminal[stem] = row
        elif row.get("error"):
            terminal[stem] = row
        else:
            raise ValueError("unknown status")
    return plans, terminal


def diversity(runs):
    unique = {}
    for run in runs:
        if "items" in run and run["substeps"] == 1 and run["arrival_ok"]:
            unique.setdefault(run["layout"], {x["item"]: x for x in run["items"]})
    result = {"layouts": len(unique)}
    for phase in ("entry", "read"):
        rows = list(unique.values())
        key = phase + "_blocked"
        orders = []
        for row in rows:
            names = sorted(
                set(row) - {"letter"}, key=lambda k: -row[k]["entry_x"] if phase == "entry" else row[k]["read_ms"]
            )
            orders.append(names)
        spans = {}
        for name in sorted(rows[0] if rows else []):
            y = [r[name][phase + "_y"] for r in rows]
            a = np.array([r[name][phase + "_yaw"] for r in rows])
            spans[name] = [float(np.ptp(y)), float(np.max(abs((a - a[:, None] + 90) % 180 - 90)))]
        result[phase] = dict(
            orders=orders,
            changed=len({tuple(x) for x in orders}) >= 2,
            both_views={r["letter"][key] for r in rows} == {True, False},
            span_mm_deg=spans,
            varied=bool(spans) and all(min(s) > 1 for s in spans.values()),
        )
    return result


def comparisons(runs):
    results = {}
    for step in (1000, 500, 250):
        soft, rigid = [runs.get(f"press_{kind}_{step}us") for kind in ("soft", "rigid")]
        if soft and rigid:
            a, b = [r["hold"]["normal_N"] for r in (soft, rigid)]
            results[f"load_{step}us"] = dict(
                same=soft["layout"] == rigid["layout"], gap_N=abs(a - b), aligned=bool(matched(a, b))
            )
    for case in ("press_soft", "press_rigid", "42_soft"):
        a, b = [runs.get(f"{case}_{step}us") for step in (500, 250)]
        if a and b:
            gap = abs(a["depth_mm"] - b["depth_mm"])
            row = dict(same=a["layout"] == b["layout"], gap_mm=gap, depth_ok=bool(gap <= 0.2))
            if "hold" in a:
                drop = abs(a["hold"]["drop_mm"] - b["hold"]["drop_mm"])
                row.update(drop_gap_mm=drop, drop_ok=bool(drop <= 1))
            results[case] = row
    return results


def audit_folder(root, mode):
    pilot = mode == "pilot"
    hashes = {}
    retries = []
    runs = {}
    if pilot:
        expected = {"press_soft", "42_soft", "47_soft"}
        plans = terminal = {}
    else:
        ledger = root / "ledger.jsonl"
        hashes[ledger.name] = digest(ledger)
        rules, *events = map(json.loads, ledger.read_text().splitlines())
        if rules["status"] != "rules" or [
            rules[k] for k in ("depth_mm", "overhang_mm", "hold_n", "tolerance_n", "depth_delta_mm", "roof_delta_mm")
        ] != [1, 0, 6, 0.1, 0.2, 1]:
            raise ValueError("rule drift")
        schedule = {
            f"{kind}_{step}us" for kind in ("press_soft", "press_rigid", "42_soft") for step in (1000, 500, 250)
        }
        schedule.update(f"{seed}_soft_1000us" for seed in (47, 101, 102))
        if mode in ("balance", "flat"):
            schedule = {s for s in schedule if s.startswith("press")}
        if mode in ("floor", "rails", "rails_inside", "overlap", "cells"):
            schedule = {"47_soft_1000us", "101_soft_1000us"}
        retries = [e for e in events if e["status"] == "audit_retry" and e["stem"] == mode]
        plans, terminal = attempts(e for e in events if e not in retries)
        if plans.keys() | terminal.keys() != schedule:
            raise ValueError("missing or extra attempt")
        expected = {s for s, r in terminal.items() if r["status"] == "done"}
    if {p.stem for p in root.glob("*.npz")} != expected:
        raise ValueError("package inventory mismatch")
    for stem in sorted(plans.keys() - expected):
        path = root / f"{stem}.xml"
        hashes[path.name] = digest(path)
        if hashes[path.name] != plans[stem]["xml_sha256"]:
            raise ValueError("failed plan XML mismatch")
    for stem in sorted(expected):
        for ext in ("xml", "npz"):
            path = root / f"{stem}.{ext}"
            hashes[path.name] = digest(path)
            if not pilot and hashes[path.name] != (plans if ext == "xml" else terminal)[stem][ext + "_sha256"]:
                raise ValueError(f"hash mismatch {path.name}")
        run = runs[stem] = inspect_run(root / f"{stem}.npz")
        if not pilot:
            plan = plans[stem]
            if any(r["half_width_mm"] != (360 if mode in ("overlap", "cells") else 350) for r in run.get("items", [])):
                raise ValueError("unexpected belt width")
            if (
                run["soft"] != ("_soft_" in stem)
                or not stem.endswith(f"_{1000 // run['substeps']}us")
                or run.get("limit", 6) != 6
            ):
                raise ValueError("configuration drift")
            if run["substeps"] != plan["substeps"] or any(x["belt"] != plan["speed"] for x in run.get("items", [])):
                raise ValueError("plan drift")
            run["rejected_y"] = sum(max(0, len(r.get("trials", [])) - 1) for r in plan["rows"])
    return dict(
        audit_retries=retries,
        comparisons=comparisons(runs),
        hashes=hashes,
        runs=runs,
        diversity=diversity(runs.values()),
        incomplete=sorted(plans.keys() - terminal.keys()),
        failures=[r for r in terminal.values() if r["status"] != "done"],
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--audit", choices=["pilot", "formal", "balance", "flat", "floor", "rails", "rails_inside", "overlap", "cells"]
    )
    args = parser.parse_args()
    if not args.audit:
        legacy(args)
        return
    report = audit_folder(args.root, args.audit)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / f"{args.audit}.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
