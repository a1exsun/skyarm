"""Read-only s01 scoring, including both PB layers and the true stock finger polygons."""

import hashlib
import json
from pathlib import Path

import numpy as np

from sim.pb_live import crossed, face_distance

OUT = Path(__file__).resolve().parent / "out/nero_soft_grip/s01"


def rotations(quat):
    w, x, y, z = quat.T
    return np.column_stack(
        (
            1 - 2 * (y * y + z * z),
            2 * (x * y - z * w),
            2 * (x * z + y * w),
            2 * (x * y + z * w),
            1 - 2 * (x * x + z * z),
            2 * (y * z - x * w),
            2 * (x * z - y * w),
            2 * (y * z + x * w),
            1 - 2 * (x * x + y * y),
        )
    ).reshape(-1, 3, 3)


def pad(p, n):
    width = np.interp(-p[:, 1], [0, 0.005501196, 0.010022178], [0.01, 0.011686926, 0.012714881])
    return (
        (abs(p[:, 0]) <= width + 1e-5)
        & (p[:, 1] >= -0.010033)
        & (p[:, 1] <= 1e-5)
        & (abs(p[:, 2]) <= 1e-5)
        & (n[:, 2] <= -np.cos(np.deg2rad(5)))
    )


def read(folder, row):
    file = folder / row["file"]
    with file.open("rb") as f:
        if hashlib.file_digest(f, "sha256").hexdigest() != row["sha256"]:
            raise ValueError("changed block")
    return np.load(file, allow_pickle=False)


def fingers(model):
    result = {}
    for g, b in enumerate(model["dual_geom_bodyid"]):
        name = model["dual_name_body"][b]
        if "gripper_link" not in name or not model["dual_geom_contype"][g]:
            continue
        mesh = model["dual_geom_dataid"][g]
        j = model["mesh_vertadr"][mesh]
        v = model["mesh_vert"][j : j + model["mesh_vertnum"][mesh]]
        local = v @ rotations(model["dual_geom_quat"][g : g + 1])[0].T + model["dual_geom_pos"][g]
        result[int(g)] = (int(b), name, local)
    if len(result) != 4:
        raise ValueError("finger count")
    return result


def block(z, parts, faces, radii):
    nodes = z["flexvert_xpos"]
    n = len(nodes)
    t = np.repeat(np.arange(n), z["ncon"])
    dist = z["contact_dist"]
    geom, flex = z["contact_geom"], z["contact_flex"]
    pos, elem, vert = z["contact_pos"], z["contact_elem"], z["contact_vert"]
    force = z["contact_force"]
    frame = z["contact_frame"].reshape(-1, 3, 3)
    outer, inner = nodes[:, :70], nodes[:, 70:]
    row = dict(
        outer_z=outer[:, :, 2].min(1) - radii[0],
        inner_z=inner[:, :, 2].min(1) - radii[1],
        center=inner.mean(1),
        skin=outer.mean(1),
        crossed=crossed(nodes, *faces),
        warnings=z["warnings"].max(1),
        iterations=z["solver_niter"].max(1),
        peak_arm=abs(z["actuator_force"].reshape(n, 2, 8)[:, :, :7]).max((1, 2)),
        peak_grip=abs(z["actuator_force"][:, [7, 15]]).max(1),
    )
    penetration = np.zeros(n)
    np.maximum.at(penetration, t, -dist)
    row["penetration"] = penetration
    residual = np.zeros(len(t))
    for side in (0, 1):
        for layer, tri in enumerate(faces):
            mask = flex[:, side] == layer
            ids = np.flatnonzero(mask & (elem[:, side] >= 0))
            if len(ids):
                delta = face_distance(nodes[t[ids, None], tri[elem[ids, side]]], pos[ids])
                residual[ids] = np.maximum(residual[ids], abs(delta - abs(radii[layer] + dist[ids] / 2)))
            ids = np.flatnonzero(mask & (elem[:, side] < 0))
            if len(ids):
                index = vert[ids, side]
                if np.any(index < 0):
                    raise ValueError("missing vertex")
                delta = np.linalg.norm(nodes[t[ids], index + 70 * layer] - pos[ids], axis=1)
                residual[ids] = np.maximum(residual[ids], abs(delta - abs(radii[layer] + dist[ids] / 2)))
    row["residual"] = np.zeros(n)
    np.maximum.at(row["residual"], t, residual)
    row["off_face"] = np.bincount(t[residual > 0.001], minlength=n)
    external = (geom >= 0).any(1)
    belt = (geom == 0).any(1) & (flex >= 0).any(1)
    legal = belt.copy()
    row["belt"] = np.bincount(t[belt], weights=force[belt, 0], minlength=n)
    x, q = z["xpos"], z["xquat"]
    row["clearance"] = np.full(n, np.inf)
    for g, (b, name, v) in parts.items():
        r = rotations(q[:, b])
        low = x[:, b, 2] + (r[:, 2] @ v.T).min(1)
        row["clearance"] = np.minimum(row["clearance"], low)
        ids = np.flatnonzero((geom == g).any(1) & (flex >= 0).any(1))
        k = t[ids]
        normal = frame[ids, 0] * np.where(geom[ids, 0] == g, 1.0, -1.0)[:, None]
        witness = pos[ids] - normal * dist[ids, None] / 2
        p = np.einsum("nji,nj->ni", r[k], witness - x[k, b])
        direction = np.einsum("nji,nj->ni", r[k], normal)
        row[name] = np.bincount(k, weights=force[ids, 0], minlength=n)
        if name.endswith("1"):
            good = ids[pad(p, direction) & (flex[ids] == 0).any(1)]
            legal[good] = True
            row[name + "_valid"] = np.bincount(t[good], weights=force[good, 0], minlength=n)
    row["unexpected"] = np.bincount(t[external & ~legal], minlength=n)
    joints = z["qpos"][:, -18:].reshape(n, 2, 9)
    row["gap"] = joints[:, :, 7] - joints[:, :, 8]
    row["tracking"] = abs(joints[:, :, :7] - z["goal"].reshape(n, 2, 8)[:, :, :7]).max((1, 2))
    return row


def score(label):
    folder = OUT / label
    meta, *ledger = map(json.loads, (folder / "ledger.jsonl").read_text().splitlines())
    with read(folder, meta) as f:
        model = dict(f)
    parts = fingers(model)
    faces = list(np.split(model["flex_elem"].reshape(-1, 3), [136]))
    faces[1] = faces[1] + 70
    end = None
    rows = []
    for info in ledger:
        with read(folder, info) as z:
            if info["first"] != 250 * len(rows) or (end is not None and not np.array_equal(end, z["state"][0])):
                raise ValueError("discontinuous")
            end = z["state"][-1]
            rows.append(block(z, parts, faces, model["flex_radius"]))
    d = {key: np.concatenate([r[key] for r in rows]) for key in rows[0]}
    steps = np.arange(len(d["belt"]))
    hold = (steps >= 18000) & (steps < 19000)
    if len(steps) != 37000:
        raise ValueError("incomplete")
    lift = d["center"][:, 2] - d["center"][0, 2]
    support = d["belt"] > 0
    skin = d["outer_z"] > 0
    core = d["inner_z"] > 0
    bad = dict(
        warning=d["warnings"] > 0,
        limit=d["iterations"] >= model["option_iterations"],
        over=(d["peak_arm"] > 100) | (d["peak_grip"] > 10),
        collision=d["unexpected"] > 0,
        clearance=d["clearance"] < 0.01,
        penetration=d["penetration"] > 0.001,
        off_face=d["residual"] > 0.001,
        crossed=d["crossed"],
        unsupported=hold & (~skin | ~core | support),
        short=hold & (lift < 0.015),
        empty_skin=hold & skin & ~core,
        release=(steps >= 36000) & ~support,
    )

    def first(mask):
        return int(steps[mask][0]) if mask.any() else None

    for side in ("left", "right"):
        key = side + "_gripper_link"
        bad[side] = hold & (d[key + "1_valid"] <= 0)
        bad[side + "_top"] = d[key + "2"] > 0
    for name, values in d.items():
        if not np.isfinite(values).all():
            raise ValueError(name)
    signals = {k: v for k, v in d.items() if k not in ("center", "skin")}
    return dict(
        first={k: first(v) for k, v in bad.items()},
        loaded={k: first(v & (steps >= 14000)) for k, v in bad.items()},
        counts={k: int(v.sum()) for k, v in bad.items()},
        hold_lift_mm=[float(f(lift[hold]) * 1000) for f in (np.min, np.max)],
        hold_free=int((hold & skin & core & ~support).sum()),
        drag_mm=float(1000 * np.linalg.norm(d["center"][23000:, :2] - d["center"][23000, :2], axis=1).max()),
        relative_mm=float(1000 * np.linalg.norm(d["center"] - d["skin"], axis=1).max()),
        ranges={
            k: [float(v.min()), float(v.max()), float(v[hold].min()), float(v[hold].max())] for k, v in signals.items()
        },
    )


if __name__ == "__main__":
    for label in ("press", "zero"):
        print(label, json.dumps(score(label), allow_nan=False), flush=True)
