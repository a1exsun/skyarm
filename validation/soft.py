"""Independent offline PB lift and upstream stop diagnostics. SI inputs."""

import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree as ET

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
    all_pressure = np.zeros_like(normal)
    all_up = np.zeros_like(up)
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
        np.add.at(all_pressure[:, side], k, force[ix, 0])
        np.add.at(all_up[:, side], k, f[:, 2])
        np.add.at(normal[:, side], k[ok], force[ix[ok], 0])
        np.add.at(up[:, side], k[ok], f[ok, 2])
    limit = m["dual_actuator_forcerange"]
    out = dict(
        clearance=clearance,
        above=above,
        tip=tip,
        normal=normal,
        all_pressure=all_pressure,
        all_up=all_up,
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
    active = d["all_pressure"] > 0
    events = {first(v) for v in flags.values() if v.any()}
    for v in active.T:
        if v.any():
            events.update(map(int, np.flatnonzero(v)[[0, -1]]))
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
                all_N=d["all_pressure"][i].tolist(),
                up_N=d["all_up"][i].tolist(),
                normal_N=d["normal"][i].tolist(),
                belt_N=d["belt"][i],
            )
            for i in sorted({14000, 15999, 18000, 18999, 22999, 36999} | events)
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
            any_pad_steps=active[w].sum(0).tolist(),
            raw_N=d["all_pressure"][w].mean(0).tolist(),
            raw_up_N=d["all_up"][w].mean(0).tolist(),
            tip_change_mm=(1000 * (d["tip"][b - 1] - d["tip"][a])).tolist(),
            core_change_mm=(1000 * (d["core"][b - 1] - d["core"][a])).tolist(),
            skin_change_mm=(1000 * (d["shell"][b - 1] - d["shell"][a])).tolist(),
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
    check(np.array_equal(m["flex_radius"], [0.0005, 0.0085]) and np.array_equal(m["flex_elemnum"], [136, 48]))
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


def span(r, size):
    if len(size) == 3:
        return abs(r) @ size
    axis = abs(r[:, :, 2])
    return axis * size[1] + np.sqrt(np.maximum(0, 1 - axis**2)) * size[0]


def chords(pos, r, size):
    """Intersect a world y line with local box slabs or finite cylinder."""
    x, z = np.meshgrid(np.arange(-280, 19) * 0.005, [0.005, 0.035, 0.09, 0.16, 0.225])
    p = (np.stack((x, np.zeros_like(x), z), 2) - pos) @ r
    v = r[1]
    lo, hi = np.full_like(x, -np.inf), np.full_like(x, np.inf)
    for i in [2] if len(size) == 2 else range(3):
        a = size[-1] if i == 2 else size[i]
        if abs(v[i]) < 1e-12:
            lo[abs(p[:, :, i]) > a] = np.inf
        else:
            mid = -p[:, :, i] / v[i]
            lo = np.maximum(lo, mid - a / abs(v[i]))
            hi = np.minimum(hi, mid + a / abs(v[i]))
    if len(size) == 2:
        a = v[:2] @ v[:2]
        b = p[:, :, :2] @ v[:2]
        c = (p[:, :, :2] ** 2).sum(2) - size[0] ** 2
        if a < 1e-20:
            lo[c > 0] = np.inf
        else:
            disc = b * b - a * c
            delta = np.sqrt(np.maximum(0, disc))
            lo = np.maximum(lo, (-b - delta) / a)
            hi = np.minimum(hi, (-b + delta) / a)
            lo[disc < 0] = np.inf
    return np.where((lo <= hi)[:, None], np.stack((0.359 + lo, 0.359 - hi), 1), np.inf)


def echoes(channels, observed):
    near = np.min(channels, axis=0)
    owner = np.argmin(channels, axis=0)
    seen = observed >= 0
    good = np.isclose(near, np.where(seen, observed, np.inf), rtol=0, atol=1e-7)
    take = seen & good
    mixed = take.all(1) & (owner[:, 0] != owner[:, 1])
    return int((~good).sum()), int(mixed.sum()), len(np.unique(owner[take]))


def arrival(folder):
    report = json.loads((folder / "report.json").read_text())
    for file in ("scene.xml", "trace.npz", "public.npz", "receipts.json"):
        check(digest(folder / file) == report["hashes"][file])
    with np.load(folder / "trace.npz", allow_pickle=False) as z:
        d = dict(z)
    with np.load(folder / "public.npz", allow_pickle=False) as z:
        obs = dict(z)
    receipts = json.loads((folder / "receipts.json").read_text())
    n = len(d["t"])
    steps = obs["geometry_step"]
    check(np.allclose(d["t"], np.arange(n) * 0.002, atol=1e-10, rtol=0) and abs(d["final_t"] - n * 0.002) < 1e-10)
    check(np.array_equal(steps, np.arange(0, n, 10)) and len(steps) == len(receipts))
    check(np.array_equal(obs["speed"], d["speed"][steps]))
    check(report["zero"] + 381 == n and not d["speed"][report["zero"] + 1 :].any())
    check(np.array_equal([v["speed"] for v in receipts[:-1]], d["speed"][steps[:-1] + 1]))
    check(receipts[-1]["status"] == report["status"])
    stop = [int(k) for k, row in zip(steps, receipts, strict=True) if row["status"] == "stopped"]
    start = stop[0] if stop else report["zero"]
    g = d["contact_geom"]
    t = d["contact_step"]
    belt = report["belt"]
    check(belt == 0 and report["receiver"] == 1 and t.min() >= 0 and t.max() < n)
    items = []
    channels = []
    tree = ET.parse(folder / "scene.xml")
    belt_xml = tree.find("worldbody/geom[@name='feed_belt']")
    check(np.array_equal(np.fromstring(belt_xml.get("size"), sep=" "), [10.045, 0.36, 0.02]))
    check(np.array_equal(np.fromstring(belt_xml.get("pos"), sep=" "), [-9.955, 0, -0.02]))
    bodies = tree.findall("worldbody/body")
    for i, body in enumerate(bodies):
        size = np.fromstring(body.find("geom").get("size"), sep=" ")
        geom = report["geoms"].index(body.get("name"))
        q = np.vstack([d["qpos"], d["final_qpos"]])[:, 7 * i : 7 * i + 7]
        v = np.vstack([d["qvel"], d["final_qvel"]])[:, 6 * i : 6 * i + 3]
        r = rotations(q[:, 3:])
        extent = span(r, size)
        x, y = q[:, 0], q[:, 1]
        front = x + extent[:, 0]
        margin = np.minimum.reduce((0.09 - front, 0.36 - abs(y) - extent[:, 1], x - extent[:, 0] + 20))
        hits = (g == geom).any(1) & (g == belt).any(1)
        force = world_wrench(
            d["contact_frame"][hits].reshape(-1, 3, 3), d["contact_force"][hits], (g[hits, 1] == geom).astype(int)
        )[0]
        load = np.bincount(t[hits], weights=force[:, 2], minlength=n)
        initial = first(load > 0)
        check(initial is not None)
        check(np.allclose(q[:-1, :3], d["xpos"][:, i + 1], rtol=0, atol=1e-10))
        items.append(
            dict(
                name=body.get("name"),
                start_N=load[start],
                start_margin_mm=1000 * margin[start],
                start_mm=1000 * x[start],
                end_mm=1000 * x[-1],
                front_mm=1000 * front.max(),
                margin_mm=1000 * margin.min(),
                post_margin_mm=1000 * margin[start:].min(),
                first_support=initial,
                gaps=int((load[initial:] <= 0).sum()),
                post_gaps=int((load[start:] <= 0).sum()),
                post_min_N=load[start:].min(),
                post_mm=1000 * np.ptp(x[start:]),
                end_speed_mm_s=1000 * np.linalg.norm(v[-126:], axis=1).max(),
                drift_y_mm=1000 * abs(y - y[0]).max(),
            )
        )
        if len(bodies) > 1:
            channels.append([chords(q[k, :3], r[k], size) for k in steps])
    trace = [echoes(c, obs["distances"][j]) for j, c in enumerate(zip(*channels, strict=True))]
    errors = [
        abs(row["center"] - d["qpos"][k, 0])
        for row, k in zip(receipts, steps, strict=True)
        if row["center"] is not None and row["status"] in ("tracking", "braking", "settling", "stopped")
    ]
    foreign = ~(g == belt).any(1)
    target = 0 if folder.name in ("00", "03") else -300
    return dict(
        report=digest(folder / "report.json"),
        items=items,
        zero=report["zero"],
        first=stop[0] if stop else None,
        last=receipts[-1]["status"],
        stopped=len(stop),
        revoked=bool(stop and len(stop) != int((steps >= start).sum())),
        bad_stop=bool(stop and (int(folder.name) >= 6 or len(items) > 1 or abs(items[0]["start_mm"] - target) > 20)),
        error_mm=1000 * max(errors) if errors else None,
        foreign=int(foreign.sum()),
        receiver=int((g == 1).any(1).sum()),
        depth_mm=-1000 * d["contact_dist"].min(),
        warnings=int(d["warnings"].max()),
        cap=int((d["niter"] >= report["limit"]).sum()),
        rays=dict(
            disagree=sum(a for a, b, c in trace),
            mixed=sum(b for a, b, c in trace),
            multiple=sum(c > 1 for a, b, c in trace),
            frames=len(trace),
        )
        if trace
        else None,
    )


def feed():
    return {f"{i:02}": arrival(FEED / f"{i:02}") for i in range(12)}
