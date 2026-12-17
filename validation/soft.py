"""Independent offline PB lift and upstream stop diagnostics. SI inputs."""

import hashlib
import json
from pathlib import Path

import numpy as np

from validation.enclosure import crossed, point_face
from validation.nero import digest, rotations, world_wrench

OUT = Path(__file__).resolve().parents[1] / "sim/out"
SOFT = OUT / "nero_soft_grip/s01"
FEED = OUT / "feed_transfer/f01"


def check(ok):
    if not ok:
        raise ValueError("invalid evidence")


def first(mask):
    ids = np.flatnonzero(mask)
    return int(ids[0]) if len(ids) else None


def index(folder):
    model, *rows = map(json.loads, (folder / "ledger.jsonl").read_text().splitlines())
    check(model["file"] == "model.npz" and len(rows) == 148)
    for i, row in enumerate(rows):
        k = i * 250
        check(row["file"] == f"{k:05d}.npz" and row["first"] == k and row["count"] == 250)
        check((folder / row["file"]).stat().st_size == row["bytes"])
    return model, rows


def read(folder, row):
    file = folder / row["file"]
    check(file.stat().st_size == row["bytes"] and digest(file) == row["sha256"])
    with np.load(file, allow_pickle=False) as z:
        return dict(z)


def pads(m):
    result = {}
    for g, b in enumerate(m["dual_geom_bodyid"]):
        name = str(m["dual_name_body"][b])
        if "gripper_link" not in name or not m["dual_geom_contype"][g]:
            continue
        mesh = m["dual_geom_dataid"][g]
        a = m["mesh_vertadr"][mesh]
        v = m["mesh_vert"][a : a + m["mesh_vertnum"][mesh]]
        local = v @ rotations(m["dual_geom_quat"][[g]])[0].T + m["dual_geom_pos"][g]
        result[g] = (b, name, local)
    check(len(result) == 4)
    return result


def on_pad(p, axis):
    width = np.interp(-p[:, 1], [0, 0.005501196, 0.010022178], [0.01, 0.011686926, 0.012714881])
    return (
        (abs(p[:, 0]) <= width + 1e-5)
        & (abs(p[:, 2]) <= 1e-5)
        & (p[:, 1] >= -0.010033)
        & (p[:, 1] <= 1e-5)
        & (axis[:, 2] <= -np.cos(np.deg2rad(5)))
    )


def residual(z, t, faces, radii):
    delta = np.zeros(len(t))
    nodes = z["flexvert_xpos"]
    for side in range(2):
        for layer, face in enumerate(faces):
            ids = np.flatnonzero(z["contact_flex"][:, side] == layer)
            for a in range(0, len(ids), 16384):
                ix = ids[a : a + 16384]
                elem = z["contact_elem"][ix, side]
                hit = elem >= 0
                p = z["contact_pos"][ix]
                v = z["contact_vert"][ix[~hit], side]
                check((v >= 0).all() and (v < (35 if layer else 70)).all())
                d = np.empty(len(ix))
                if hit.any():
                    d[hit] = point_face(nodes[t[ix[hit], None], face[elem[hit]]], p[hit])
                d[~hit] = np.linalg.norm(nodes[t[ix[~hit]], v + 70 * layer] - p[~hit], axis=1)
                delta[ix] = np.maximum(delta[ix], abs(d - abs(radii[layer] + z["contact_dist"][ix] / 2)))
    check(np.isfinite(delta).all())
    return delta


def block(z, m, hands, faces):
    nodes = z["flexvert_xpos"]
    n = len(nodes)
    t = np.repeat(np.arange(n), z["ncon"])
    g = z["contact_geom"]
    flex = z["contact_flex"]
    dist = z["contact_dist"]
    radius = m["flex_radius"]
    outer, inner = nodes[:, :70], nodes[:, 70:]
    cross = np.zeros(n, bool)
    cross[crossed(outer, inner, faces[0], faces[1] - 70)] = True
    error = residual(z, t, faces, radius)

    def peak(vals):
        a = np.zeros(n)
        np.maximum.at(a, t, vals)
        return a

    def total(mask, w=None):
        return np.bincount(t[mask], weights=w, minlength=n)

    frame = z["contact_frame"].reshape(-1, 3, 3)
    force = z["contact_force"]
    belt = (g == 0).any(1) & (flex == 0).any(1)
    vertical = world_wrench(frame[belt], force[belt], (g[belt, 0] == 0).astype(int))[0][:, 2]
    legal = belt.copy()
    clearance = np.full(n, np.inf)
    normal = np.zeros((n, 2))
    up = np.zeros((n, 2))
    tip = np.zeros((n, 2))
    above = np.zeros((n, 2))
    first_bad = []
    for geom, (body, name, v) in hands.items():
        r = rotations(z["xquat"][:, body])
        origin = z["xpos"][:, body]
        low = origin[:, 2] + (r[:, 2] @ v.T).min(1)
        clearance = np.minimum(clearance, low)
        if not name.endswith("1"):
            continue
        side = int(name.startswith("right"))
        tip[:, side] = low
        above[:, side] = low - outer[:, :, 2].max(1) - radius[0]
        ix = np.flatnonzero((g == geom).any(1) & (flex == 0).any(1))
        if not len(ix):
            continue
        k = t[ix]
        sign = (g[ix, 0] == geom).astype(int)
        axis = frame[ix, 0] * (2 * sign - 1)[:, None]
        p = z["contact_pos"][ix] - axis * dist[ix, None] / 2 - origin[k]
        local = np.einsum("nji,nj->ni", r[k], p)
        direction = np.einsum("nji,nj->ni", r[k], axis)
        ok = on_pad(local, direction)
        if not ok.all():
            j = first(~ok)
            first_bad.append(
                dict(
                    step=int(k[j]),
                    name=name,
                    local_mm=(1000 * local[j]).tolist(),
                    axis=direction[j].tolist(),
                    N=force[ix[j], 0],
                )
            )
        legal[ix[ok]] = True
        f = world_wrench(frame[ix], force[ix], sign)[0]
        np.add.at(normal[:, side], k[ok], force[ix[ok], 0])
        np.add.at(up[:, side], k[ok], f[ok, 2])
    limit = m["dual_actuator_forcerange"]
    out = dict(
        clearance=clearance,
        above=above,
        tip=tip,
        normal=normal,
        up=up,
        belt=total(belt, vertical),
        touch=total(belt),
        shell=outer.mean(1),
        core=inner.mean(1),
        low=np.column_stack((outer[:, :, 2].min(1), inner[:, :, 2].min(1))) - radius,
        cross=cross,
        depth=peak(-dist),
        error=peak(error),
        off=total(error > 0.001),
        unexpected=total((g >= 0).any(1) & ~legal),
        warn=z["warnings"].any(1),
        cap=z["solver_niter"].max(1) >= m["option_iterations"],
        excess=((z["actuator_force"] < limit[:, 0]) | (z["actuator_force"] > limit[:, 1])).any(1),
    )
    for kind, mask in (("illegal", (g >= 0).any(1) & ~legal), ("offset", error > 0.001), ("deep", dist < -0.001)):
        j = first(mask)
        if j is not None:
            first_bad.append(
                dict(
                    step=int(t[j]),
                    name=kind,
                    geom=g[j].tolist(),
                    flex=flex[j].tolist(),
                    face=z["contact_elem"][j].tolist(),
                    world_mm=(1000 * z["contact_pos"][j]).tolist(),
                    N=force[j, 0],
                    error_mm=1000 * error[j],
                    depth_mm=-1000 * dist[j],
                )
            )
    return out, first_bad


def hold(low, core, pressure, touch):
    return (low > 0).all(1) & (core >= 0.015) & (pressure > 0).all(1) & (touch == 0)


def summarize(d):
    h = slice(18000, 19000)
    rise = d["core"][:, 2] - d["core"][0, 2]
    low = d["low"]
    both = (d["normal"] > 0).all(1)
    ok = hold(low, rise, d["normal"], d["touch"])
    ok &= d["unexpected"] == 0
    flags = {key: d[key] > 0 for key in ("cross", "unexpected", "off", "cap", "warn", "excess")}
    flags.update(
        depth=d["depth"] > 0.001,
        clearance=d["clearance"] < 0.01,
        hold=(np.arange(len(ok)) >= 18000) & (np.arange(len(ok)) < 19000) & ~ok,
    )
    diff = d["core"] - d["shell"]
    result = dict(
        first={k: first(v) for k, v in flags.items()},
        counts={k: int(v.sum()) for k, v in flags.items()},
        after_load={k: first(v & (np.arange(len(ok)) >= 14000)) for k, v in flags.items()},
        min_clearance_mm=1000 * d["clearance"].min(),
        off_rows=int(d["off"].sum()),
        error_mm=1000 * d["error"].max(),
        depth_mm=1000 * d["depth"].max(),
        peak_rise_mm=1000 * rise.max(),
        hold_ok=int(ok[h].sum()),
        end_belt_steps=int(
            ((d["belt"][-1000:] > 0) & (d["unexpected"][-1000:] == 0) & ~d["normal"][-1000:].any(1)).sum()
        ),
        relative_mm=1000 * np.linalg.norm(diff - diff[0], axis=1).max(),
        first_grip=[first(v > 0) for v in d["normal"].T],
        last_grip=[int(np.flatnonzero(v > 0)[-1]) if (v > 0).any() else None for v in d["normal"].T],
        snapshots={
            str(i): dict(
                tips_mm=(1000 * d["tip"][i]).tolist(),
                above_mm=(1000 * d["above"][i]).tolist(),
                low_mm=(low[i] * 1000).tolist(),
                centers_mm=(1000 * np.stack((d["shell"][i], d["core"][i]))).tolist(),
                normal_N=d["normal"][i].tolist(),
                belt_N=d["belt"][i],
            )
            for i in sorted({14000, 15999, 18000, 18999, 22999, 36999} | {first(v) for v in flags.values() if v.any()})
        },
        stages={},
    )
    for a, b in (
        (0, 14000),
        (14000, 16000),
        (16000, 18000),
        (18000, 19000),
        (19000, 21000),
        (21000, 23000),
        (23000, 37000),
    ):
        w = slice(a, b)
        result["stages"][str(a)] = dict(
            both=int(both[w].sum()),
            free=int(((low[w] > 0).all(1) & (d["touch"][w] == 0)).sum()),
            skin_only=int(((low[w, 0] > 0) & (low[w, 1] <= 0)).sum()),
            belt_steps=int((d["belt"][w] > 0).sum()),
            belt_N=d["belt"][w].mean(),
            pressure_N=d["normal"][w].mean(0).tolist(),
            up_N=d["up"][w].mean(0).tolist(),
            above_steps=(d["above"][w] > 0).sum(0).tolist(),
            low_mm=(1000 * low[w].min(0)).tolist(),
            core_mm=(1000 * np.array([rise[w].min(), rise[w].max()])).tolist(),
            skin_mm=1000 * (d["shell"][w, 2].max() - d["shell"][0, 2]),
        )
    return result


def audit(folder):
    check(
        digest(folder / "ledger.jsonl")
        == {
            "press": "f15a3f068b17849289ff78d5e13478acd736c77e6854cc65c537a7b01abc624a",
            "zero": "18173d9e51933a5adf073e417015b60aea6da9c71fc040098f5182a6cfebd3a6",
        }[folder.name]
    )
    meta, rows = index(folder)
    m = read(folder, meta)
    hands = pads(m)
    faces = np.split(m["flex_elem"].reshape(-1, 3), [136])
    faces[1] = faces[1] + 70
    previous = None
    prefix = hashlib.sha256()
    goals = hashlib.sha256()
    all_rows = []
    bad = []
    for row in rows:
        k = row["first"]
        z = read(folder, row)
        check(len(z["ncon"]) == 250 and z["ncon"].sum() == row["contacts"])
        check(abs(z["final_t"] - (k + 250) * 0.0005) < 1e-9)
        if previous is not None:
            for before, key in zip(previous, ("state", "qpos", "qvel"), strict=True):
                check(np.array_equal(before, z[key][0]))
        previous = z["state"][-1], z["final_qpos"], z["final_qvel"]
        goals.update(z["goal"].tobytes())
        if k < 14000:
            for key in sorted(z):
                prefix.update(z[key].tobytes())
        data, fail = block(z, m, hands, faces)
        all_rows.append(data)
        for item in fail:
            item["step"] += k
            bad.append(item)
        if k % 5000 == 0:
            print(folder.name, k, flush=True)
    d = {key: np.concatenate([a[key] for a in all_rows]) for key in all_rows[0]}
    return dict(
        model=meta["sha256"],
        ledger=digest(folder / "ledger.jsonl"),
        prefix=prefix.hexdigest(),
        goals=goals.hexdigest(),
        first_bad=list({v["name"]: v for v in reversed(sorted(bad, key=lambda x: x["step"]))}.values()),
        **summarize(d),
    )


def lift():
    plan = json.loads((SOFT / "plan.json").read_text())
    check(digest(SOFT / "scene.xml") == plan["sources"]["scene.xml"])
    result = {name: audit(SOFT / name) for name in ("press", "zero")}
    result["equal"] = {key: result["press"][key] == result["zero"][key] for key in ("prefix", "model", "goals")}
    return result
