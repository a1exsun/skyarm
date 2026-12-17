"""Read raw 1 ms measurements only. SI inputs, mm and degrees in reports."""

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


def validate(d):
    n = len(d["t"])
    if not n or not np.allclose(d["t"], np.arange(n) * DT, atol=1e-8, rtol=0):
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


def contact_slip(d, name, p, r, stop):
    c = pair(d, name, "belt")
    c = c[(c[:, 0] <= stop) & (c[:, 6] > 0)]
    if not len(c):
        return None
    i = c[:, 0].astype(int)
    local = np.einsum("ti,tij->tj", c[:, 7:] - p[i], r[i])
    v = np.gradient(p, DT, axis=0)[i] + np.einsum("tij,tj->ti", np.gradient(r, DT, axis=0)[i], local)
    v[:, 0] -= d["speed"][i]
    w = np.bincount(i, weights=c[:, 6])
    slip = np.bincount(i, weights=c[:, 6] * np.linalg.norm(v[:, :2], axis=1))
    return 1000 * DT * (slip[w > 0] / w[w > 0]).sum()


def feed(d, xml):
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
            entry_ms=entry,
            over_frames=int(np.sum(edge[name] > 0.35)),
            over_read_mm=1000 * (edge[name][end] - 0.35) if hit is not None else None,
            min_y_mm=1000 * pos[:, 1].min(),
            max_y_mm=1000 * pos[:, 1].max(),
            read_ms=hit,
            belt=d["speed"][0],
            over_mm=1000 * (edge[name].max() - 0.35),
            lag_mm=1000 * ((d["speed"][:end] * DT).sum() - pos[end, 0] + pos[0, 0]),
            slip_mm=contact_slip(d, name, pos, rot[name], end) if name in rot else None,
            spin_rad=None,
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


def stability(d, xml):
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
        max_node_mps=np.linalg.norm(np.diff(nodes, axis=0), axis=2).max() / DT,
        max_step_core_mm=np.max(np.abs(np.diff(core))),
        core_from_release_mm=core.max(),
        rms_from_release_mm=rms.max(),
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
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


if __name__ == "__main__":
    main()
