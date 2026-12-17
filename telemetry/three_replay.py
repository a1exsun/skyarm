"""Offline J02 audit. The custodian supplies a fresh independent model and prior pins."""

import hashlib
import io
import json
import math
from pathlib import Path

import numpy as np

LANES = "ABCDQ"
RAW = ("events.json", "report.json", "runner.json")
STATE = "qpos qvel ctrl qacc_warmstart".split()
OUTPUT = "xpos xquat actuator_force sensordata".split()
CONTACT = "step index geom flex elem vert dist pos frame force friction solref solimp".split()
FIELDS = STATE + OUTPUT + "t ns feed speed goal carry niter warnings".split()
STAGES = dict(
    check=500,
    index=2000,
    lock=500,
    approach=1500,
    near=1000,
    close=750,
    raise_=625,
    hold=0,
    transfer=800,
    lower=875,
    release=750,
    settle=250,
    leave=1000,
    retreat=1500,
    convey=1250,
    stop=250,
)


def need(ok, why):
    if not ok:
        raise ValueError(why)


def same(a, b, why):
    a, b = np.asarray(a), np.asarray(b)
    need(a.shape == b.shape and a.dtype == b.dtype and a.tobytes() == b.tobytes(), why)


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def unique(rows):
    need(len(dict(rows)) == len(rows), "duplicate key")
    return dict(rows)


def load(folder, pins, name):
    p = folder / name
    need(p.parent == folder and p.resolve() == p and p.is_file() and p.stat().st_size <= 200 * 1024**2, "file")
    raw = p.read_bytes()
    need(sha(raw) == pins[name], name)
    if not name.endswith(".npz"):
        return raw
    with np.load(io.BytesIO(raw), allow_pickle=False) as f:
        need(len(f.files) == len(set(f.files)), "duplicate array")
        out = dict(f)
    need(all(np.isfinite(a).all() for a in out.values() if a.dtype.kind != "U"), "nonfinite")
    return out


def schedule(report, events):
    n = report["steps"]
    need(type(n) is int and 0 < n <= 115000, "length")
    start = 0
    for block in report["blocks"]:
        end = min(start + 500, n)
        need(start < end and block == [start, end, f"trace_{start:06d}.npz"], "block sequence")
        start = end
    need(start == n, "missing tail")
    shots = [obs["step"] for obs in report["exposures"]]
    need(len(shots) == 3 and all(0 <= k < n and k % 10 == 0 for k in shots), "shots")
    first, base, motion = [k + 1 for k in shots]
    need(first <= 3581 and first < base < motion and motion == base + 3000, "capture sequence")
    phases = {"feed": [0, first], "wait": [first, base]}
    j = base
    for key, count in STAGES.items():
        phases[key.rstrip("_")] = [j, j + count]
        j += count
    need(j == n and phases == report["phases"], "phases")
    permits = [e for e in events if e["kind"] in ("index_permit", "motion_permit")]
    need([e["kind"] for e in permits] == ["index_permit", "motion_permit"], "permissions")
    for i, e in enumerate(permits, 1):
        obs = report["exposures"][i]
        need(
            e["step"] == shots[i] + 1
            and e["id"] == report["command"]["id"]
            and e["frame"] == 2 * i + 1
            and 0 <= e["ns"] - obs["captured_ns"] < 5_000_000_000,
            "first permit",
        )
    return phases


def clock(ns, run, events, shots):
    need(ns.dtype == np.int64 and (np.diff(ns) > 0).all() and ns[-1] <= run["end_ns"], "step clock")
    beats = [e["ns"] for e in events if e["kind"] == "state" and e["ns"] <= events[-1]["ns"]]
    need(
        beats
        and 0 <= run["epoch_ns"] - beats[0] < 2_000_000_000
        and events[-1]["kind"] == "terminal"
        and ns[-1] <= events[-1]["ns"] <= run["end_ns"]
        and (np.diff([*beats, events[-1]["ns"]]) < 2_000_000_000).all(),
        "heartbeat",
    )
    lag = ns - run["epoch_ns"] - np.arange(len(ns)) * 2_000_000
    need(lag.min() >= 0 and lag.max() <= 500_000_000, "pace")
    slow = np.flatnonzero(lag > 250_000_000)
    need(not np.any(slow[125:] - slow[:-125] == 125), "sustained lag")
    for row in [run["peak"], *run["stages"]]:
        k = row["step"]
        need(0 <= k < len(ns) and run["epoch_ns"] + k * 2_000_000 <= row["ns"] <= ns[k], "pace sample")
    peak = run["peak"]
    need(peak["ns"] - run["epoch_ns"] - peak["step"] * 2_000_000 == peak["lag_ns"], "peak")
    for obs in shots:
        k = obs["step"]
        need(ns[k] <= obs["captured_ns"] < ns[k + 1], "exposure clock")
    for e in events:
        if e["kind"] in ("index_permit", "motion_permit"):
            k = e["step"]
            # The operator samples ns before asking permission on this very tick.
            need(ns[k] <= e["ns"] < ns[k + 1], "permit clock")
    return int(lag.max())


def smooth(u):
    return u**3 * (10 - 15 * u + 6 * u * u)


def controls(z, k, j, p, lane, home, side):
    row = z["ctrl"][k]
    goal = z["goal"][k]
    need(row.shape == (17,) and goal.shape == (16,) and side in (0, 8), "controls")
    base = p["check"][0]
    target = (2 - lane) * 0.60
    rack = target * smooth(np.clip((j - base + 1 - 500) / 2000, 0, 1))
    need(abs(row[16] - rack) < 1e-14, "rack")
    if j < p["approach"][0]:
        same(row[:16], home, "premature arm")
        need(not goal.any() and z["carry"][k] == 0, "premature goal")
    else:
        idle = slice(8 - side, 16 - side)
        same(row[idle], home[idle], "idle arm")
        need(not goal[idle].any() and goal[side + 7] == row[side + 7], "finger")
        if j == p["approach"][0]:
            need(goal.any() and not np.array_equal(row[:16], home), "first arm")
    if j >= p["feed"][1]:
        need(z["feed"][k] == 0, "moving feed")
    speed = np.zeros(5)
    if p["convey"][0] <= j < p["stop"][0]:
        t = (j - p["convey"][0] + 1) * 0.002
        speed[lane] = 0.15 * smooth(np.clip(min(t, 2.5 - t) / 0.5, 0, 1))
    need(z["speed"][k].shape == (5,) and (abs(speed - z["speed"][k]) < 1e-14).all(), "belt")


def rays(mj, m, d, feed):
    def ray(x, y, z, sign):
        return mj.mj_ray(m, d, np.array([x, y, z]), np.array([0.0, sign, 0.0]), None, True, -1, None)

    if feed:
        a = np.array(
            [
                [[ray(x, s * 0.359, z, -s) for x in np.arange(-280, 19) * 0.005] for s in (-1, 1)]
                for z in (0.005, 0.035, 0.09, 0.16, 0.225)
            ]
        )
        return np.where((a >= 0) & (a <= 0.718), a, -1.0)
    return np.array(
        [
            [ray(x, d.sensordata[0] + y - 0.275, 0.008, 1) for x in np.arange(48) * 0.025 + 0.1225]
            for y in (np.arange(5) - 2) * 0.6
        ]
    )


def stopped(a, ref, receipt, anchor):
    need(
        receipt.keys() == anchor.keys() and np.max(abs(np.asarray(receipt["bounds"]) - anchor["bounds"])) <= 1e-9,
        "receipt bounds",
    )
    need(np.any(a >= 0) and np.max(abs(a - ref)) <= 1e-9, "curtain drift")
    hit = np.flatnonzero(a[0, 0] >= 0)
    bounds = [
        hit[0] * 0.005 - 1.4025,
        hit[-1] * 0.005 - 1.3975,
        (a[0, 0, hit] - 0.359).min(),
        (0.359 - a[0, 1, hit]).max(),
    ]
    need(
        receipt["status"] == "stopped"
        and receipt["speed"] == 0
        and abs(receipt["velocity"]) <= 0.01
        and abs(receipt["center"] - (bounds[0] + bounds[1]) / 2) < 1e-7
        and abs(receipt["center"]) <= 0.02
        and receipt["target"] == 0
        and np.max(abs(np.array(receipt["bounds"]) - bounds)) <= 1e-9,
        "stop",
    )
    for name, value in anchor.items():
        if name != "bounds":
            need(receipt[name] == value, "receipt drift")


def inspect_contact(mj, m, d, z, index, i, j, receivers, feed, side, loads):
    c = d.contact[i]
    wrench = np.zeros(6)
    mj.mj_contactForce(m, d, i, wrench)
    for key in CONTACT:
        value = {"step": j, "index": i, "force": wrench}.get(key)
        same(z["contact_" + key][index], getattr(c, key) if value is None else value, f"{j} contact {key}")
    need((c.geom >= 0).all() and 14 in c.geom, "foreign collision")
    sign = 1 if c.geom[1] == 14 else -1
    other = int(c.geom[0 if sign == 1 else 1])
    axes = c.frame.reshape(3, 3) * sign
    force, torque = wrench.reshape(2, 3) @ axes
    loads["force"][j] += force
    loads["moment"][j] += torque + np.cross(c.pos - d.xpos[2], force)
    loads["depth"][j] = max(loads["depth"][j], -c.dist)
    if other in receivers or other == feed:
        loads["support"][j, receivers.index(other) if other != feed else 5] += force[2]
        return
    loads["touch"][j] = True
    b = m.geom_bodyid[other]
    f = b - (21 if side else 11)
    rot = d.xmat[b].reshape(3, 3)
    x, y, h = (c.pos - axes[0] * c.dist / 2 - d.xpos[b]) @ rot
    width = np.interp(-y, [0, 0.005501196, 0.010022178], [0.01, 0.011686926, 0.012714881])
    if (
        f not in (0, 1)
        or abs(h) >= 1e-5
        or abs(x) > width + 1e-5
        or not -0.010033 <= y <= 1e-5
        or (axes[0] @ rot)[2] > -np.cos(np.deg2rad(5))
    ):
        loads["bad"].append([j, i, other])
    else:
        loads["push"][j, f] += wrench[0]
        loads["lift"][j] += force[2]


def support(load, touch, settle):
    counts = (load[:, :5] > 0).sum(0)
    lanes = np.flatnonzero(counts)
    need(len(lanes) == 1, "missing or multiple loaded lanes")
    lane = int(lanes[0])
    delivery = load[:, lane]
    alone = (delivery > 0) & ~touch & ~np.delete(load, lane, axis=1).any(1)
    landing = int(np.flatnonzero(delivery > 0)[0])
    return lane, dict(
        positive_steps=counts.tolist(),
        landing=landing,
        gaps=(np.flatnonzero(delivery[landing:] <= 0) + landing).tolist(),
        settle=int(alone[settle : settle + 250].sum()),
        stop=int(alone[-250:].sum()),
        post_faults=int((~alone[settle:]).sum()),
        min_load_N=float(delivery[settle:].min()),
    )


def metrics(a, p, inertia):
    settle = p["settle"][0]
    lane, out = support(a["support"], a["touch"], settle)
    lift, end = p["raise"][0], p["lower"][1]
    convey = p["convey"][0]
    q, v, r = a["q"], a["v"], a["r"]
    pos = q[:, 1:4]
    extent = abs(r) @ np.full(3, 0.03)
    bottom = pos[:, 2] - extent[:, 2]
    last = int(np.flatnonzero(a["touch"])[-1])
    air = slice(lift, out["landing"])
    flying = a["support"][air, 5] <= 0
    need(flying.any() and not a["support"][out["landing"] :, 5].any(), "flight")
    local = a["local"][lift:end]
    slip = 1000 * np.linalg.norm(local - local[0], axis=1)
    rail = q[:, [15, 16, 24, 25]] * [1, -1, 1, -1] * 1000
    dp = 0.18 * (np.diff(v[:, 1:4], axis=0) + [0.0, 0.0, 0.002 * 9.81]) - 0.002 * a["force"]
    dh = np.diff(np.einsum("tij,tj->ti", r, v[:, 4:7] * inertia), axis=0) - 0.002 * a["moment"]
    dest = (2 - lane) * 0.6
    room = np.minimum.reduce(
        [
            pos[:, 0] - extent[:, 0] - 0.11,
            1.31 - pos[:, 0] - extent[:, 0],
            0.27 - abs(pos[:, 1] - q[:, 0] + dest) - extent[:, 1],
        ]
    )
    sent = np.flatnonzero(a["speed"].any(1))
    enc = a["enc"]
    locked = (abs(enc[:, 0] - dest) <= 0.001) & (abs(enc[:, 1]) <= 0.002)
    parked = (abs(enc[:, 2::2]).max(1) < 0.015) & (abs(enc[:, 3::2]).max(1) < 0.025)
    base = p["approach"][0]
    busy = a["busy"]
    need(
        parked[p["feed"][1] - 1 : base].all() and (abs(enc[p["feed"][1] - 1 : p["index"][0], 0]) <= 0.001).all(),
        "unsafe sweep",
    )
    permit = bool(
        len(sent)
        and parked[sent - 1].all()
        and busy[sent - 1, lane].all()
        and (busy[sent - 1].sum(1) == 1).all()
        and (a["speed"][sent, lane] > 0).all()
        and busy[p["stop"][0] - 1 :, lane].all()
        and (busy[p["stop"][0] - 1 :].sum(1) == 1).all()
    )
    return out | dict(
        permit=permit,
        locked=bool(locked[base - 125 :].all()),
        empty=not busy[:base].any(),
        moved_mm=float(1000 * (pos[-1, 0] - pos[convey, 0])),
        end_speed_mm_s=float(1000 * np.linalg.norm(v[-251:, 1:4], axis=1).max()),
        belt_mm=(a["speed"].sum(0) * 2).tolist(),
        margin_mm=float(1000 * room[settle:].min()),
        rail_mm=[float(rail.min()), float(rail.max())],
        rail_faults=np.argwhere((rail < 0) | (rail > 50)).tolist(),
        full=dict(max_mm=float(slip.max()), faults=(np.flatnonzero(slip > 1) + lift).tolist()),
        dp=float(np.linalg.norm(dp, axis=1).max()),
        dh=float(np.linalg.norm(dh, axis=1).max()),
        min_vertical_N=float(a["lift"][air][flying].min()),
        airborne_loss=int((a["push"][air][flying] <= 0).any(1).sum()),
        invalid=len(a["bad"]),
        bad=a["bad"],
        depth_faults=np.flatnonzero(a["depth"] > 0.001).tolist(),
        iteration_faults=np.flatnonzero(a["iterations"] >= 100).tolist(),
        lock_faults=(np.flatnonzero(~locked[base - 125 :]) + base - 125).tolist(),
        margin_faults=(np.flatnonzero(room[settle:] < 0) + settle).tolist(),
        load_faults=(np.flatnonzero(~((a["support"][settle:, lane] > 0) & ~a["touch"][settle:])) + settle).tolist(),
        last_mm=float(1000 * bottom[last]),
        depth_mm=float(1000 * a["depth"].max()),
        warnings=int(a["warnings"].max()),
        iterations=int(a["iterations"].max()),
    )


def integrate(model, report, p, read, home):
    import mujoco as mj

    need(mj.__version__ == report["mujoco"] == mj.mj_versionString() and model.opt.timestep == 0.002, "engine")
    need(
        model.body("feed_000").id == model.geom_bodyid[14] == 2
        and model.geom("feed_000").id == 14
        and model.body_mass[2] == 0.18
        and model.nu == 17
        and model.nq == 26
        and not model.nflex,
        "assembly",
    )
    receivers = [model.geom("receive_" + s).id for s in LANES]
    feed = model.geom("feed_belt").id
    need(receivers == report["receivers"] and feed == 0, "belts")
    data = mj.MjData(model)
    model.flg_surfacevel = 1
    n = report["steps"]
    side = report["side"]
    lane = LANES.index(report["command"]["lane"])
    a = {
        name: np.zeros((n, width))
        for name, width in dict(force=3, moment=3, push=2, local=3, support=6, speed=5, enc=30).items()
    }
    a.update(
        bad=[],
        ns=np.empty(n, np.int64),
        q=np.empty((n + 1, 26)),
        v=np.empty((n + 1, 25)),
        r=np.empty((n + 1, 3, 3)),
        busy=np.zeros((n, 5), bool),
        touch=np.zeros(n, bool),
    )
    for key in ("depth", "lift", "iterations", "warnings"):
        a[key] = np.zeros(n)
    shots = {o["step"]: o for o in report["exposures"]}
    first, base = p["feed"][1] - 1, p["approach"][0]
    receipts = json.loads(read("receipts.json"), object_pairs_hook=unique)
    need(len(receipts) == (base - 1) // 10 + 1, "receipt count")
    brake = first - 580
    need(brake > 50, "feed timing")
    for start, end, name in report["blocks"]:
        z = read(name)
        need(set(z) == set(FIELDS + ["ranges", "distances"] + ["contact_" + s for s in CONTACT]), "schema")
        need(all(len(z[f]) == end - start for f in FIELDS) and z["ns"].dtype == np.int64, "rows")
        offset = nr = nd = 0
        for k, j in enumerate(range(start, end)):
            controls(z, k, j, p, lane, home, side)
            expected = (
                0.2
                * smooth(min(1.0, max(0.0, (j * 0.002 - 0.1) / 0.4)))
                * (1 - smooth(min(1.0, max(0.0, (j - brake) * 0.002 / 0.4))))
            )
            need(z["feed"][k] == expected, "feed speed")
            if j and j % 10 == 1 and j < base:
                need(receipts[j // 10]["speed"] == expected, "feed receipt")
            a["ns"][j] = z["ns"][k]
            a["q"][j], a["v"][j] = data.qpos, data.qvel
            same(z["t"][k], data.time, f"{j} time")
            for f in ("qpos", "qvel", "qacc_warmstart"):
                same(z[f][k], getattr(data, f), f"{j} {f}")
            data.ctrl[:] = z["ctrl"][k]
            model.geom_surfacevel[feed, 0] = z["feed"][k]
            model.geom_surfacevel[receivers, 0] = z["speed"][k]
            mj.mj_step(model, data)
            for f in ["ctrl", *OUTPUT]:
                same(z[f][k], getattr(data, f), f"{j} {f}")
            same(z["niter"][k], data.solver_niter.max(), "iterations")
            same(z["warnings"][k], data.warning.number, "warnings")
            a["warnings"][j] = data.warning.number.max()
            a["iterations"][j] = data.solver_niter.max()
            a["speed"][j] = model.geom_surfacevel[receivers, 0]
            a["enc"][j] = data.sensordata
            a["r"][j] = data.xmat[2].reshape(3, 3)
            wrist = 20 if side else 10
            a["local"][j] = data.xmat[wrist].reshape(3, 3).T @ (data.xpos[2] - data.xpos[wrist])
            for i in range(data.ncon):
                inspect_contact(mj, model, data, z, offset, i, j, receivers, feed, side, a)
                offset += 1
            if j % 25 == 0:
                ranges = rays(mj, model, data, False)
                same(z["ranges"][nr], ranges, "receiver rays")
                need(ranges.min() >= 0 and ranges.max() <= 0.556, "reflector")
                nr += 1
            a["busy"][j] = ranges.min(1) < 0.554
            if j < base and j % 10 == 0:
                distances = rays(mj, model, data, True)
                same(z["distances"][nd], distances, "curtain")
                nd += 1
                receipt = receipts[j // 10]
                if j == first:
                    ref = distances
                if j >= first:
                    stopped(distances, ref, receipt, receipts[first // 10])
                if j in shots:
                    need(receipt == shots[j]["receipt"], "shot receipt")
                    a.setdefault("times", {})[j] = float(data.time)
        need(all(len(z["contact_" + f]) == offset for f in CONTACT), "extra contact")
        need(len(z["distances"]) == nd and len(z["ranges"]) == nr, "extra sample")
    final = read("final.npz")
    want = {f: getattr(data, f) for f in STATE} | dict(
        t=data.time, surfacevel=model.geom_surfacevel, warnings=data.warning.number
    )
    need(final.keys() == want.keys(), "terminal fields")
    for f, v in want.items():
        same(final[f], v, "final " + f)
    a["q"][-1], a["v"][-1] = data.qpos, data.qvel
    mj.mju_quat2Mat(a["r"][-1].reshape(9), data.qpos[4:8])
    need((a["support"][first:base, 5] > 0).all(), "unsupported wait")
    return a


def decoded(image):
    import zxingcpp

    found = []
    for b in zxingcpp.read_barcodes(image, return_errors=True):
        need(b.valid and b.format == zxingcpp.BarcodeFormat.QRCode, "unverified code")
        p = b.position
        found.append(
            dict(
                text=b.text,
                format=b.format.name,
                corners=[[v.x, v.y] for v in (p.top_left, p.top_right, p.bottom_right, p.bottom_left)],
            )
        )
    return found


def papers(model, manifest, key, originals):
    import mujoco as mj

    need(
        sha(json.dumps(manifest, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()) == key,
        "fixture digest",
    )
    need(manifest and originals and len(manifest["geometry"]["vertices"]) == len(originals), "missing original")
    need(len(originals) in (1, 2) and [sha(b) for b in originals] == manifest["raw_sha256"], "original papers")
    geometry = manifest["geometry"]
    same(model.qpos0[1:8], np.array([*geometry["position"], *geometry["quaternion"]], float), "fixture pose")
    need(model.ngeom == 63 + len(originals), "paper count")
    out = []
    for i, raw in enumerate(originals):
        name = f"feed_000_paper_{i}"
        g = model.geom(name).id
        texture = model.tex(name).id
        material = model.geom_matid[g]
        need(
            model.geom_bodyid[g] == 2
            and material >= 0
            and model.mat_texid[material, mj.mjtTextureRole.mjTEXROLE_RGB] == texture,
            "paper binding",
        )
        adr = model.tex_adr[texture]
        need(len(raw) == 512 * 512 * 3 and model.tex_data[adr : adr + len(raw)].tobytes() == raw, "texture")
        mesh = model.geom_dataid[g]
        need(
            model.mesh_vertnum[mesh] == 4
            and model.tex_width[texture] == model.tex_height[texture] == 512
            and model.tex_nchannel[texture] == 3,
            "artwork layout",
        )
        uv = model.mesh_texcoordadr[mesh]
        need(np.array_equal(model.mesh_texcoord[uv : uv + 4], [[0, 0], [1, 0], [1, 1], [0, 1]]), "texture coordinates")
        start = model.mesh_vertadr[mesh]
        rot = np.empty(9)
        mj.mju_quat2Mat(rot, model.geom_quat[g])
        quad = model.mesh_vert[start : start + 4] @ rot.reshape(3, 3).T + model.geom_pos[g]
        need(np.max(abs(quad - geometry["vertices"][i])) <= 1e-8, "paper geometry")
        codes = decoded(np.frombuffer(raw, np.uint8).reshape(512, 512, 3))
        need(len(codes) <= 1, "paper ambiguity")
        out.append((quad, codes[0]["text"] if codes else None))
    return out


def owns(quad, xyz):
    u, v = quad[1] - quad[0], quad[3] - quad[0]
    normal = np.cross(u, v)
    need(np.linalg.norm(normal) > 0 and xyz.shape == (4, 3) and len(np.unique(xyz, axis=0)) == 4, "corner geometry")
    delta = xyz - quad[0]
    return np.max(abs(delta @ normal)) <= 0.001 * np.linalg.norm(normal) and all(
        ((delta @ axis >= 0) & (delta @ axis <= axis @ axis)).all() for axis in (u, v)
    )


def optics(model, read, a, report, stock):
    expected = sorted(text for _, text in stock if text is not None)
    need(expected == report["public_reads"], "paper text")
    hashes = []
    fixed = []
    for i, obs in enumerate(report["exposures"]):
        j = obs["step"]
        center = a["q"][j, 1:4]
        rot = a["r"][j]
        result = obs["result"]
        pose = result["pose"]
        need(np.linalg.norm(center[:2] - [pose["x"], pose["y"]]) <= 0.002, "pose center")
        axis = rot[:, np.argmin(abs(rot[2]))]
        yaw = math.degrees(math.atan2(axis[1], axis[0]))
        need(
            abs((yaw - pose["yaw"] + 45) % 90 - 45) <= 2
            and max(abs(pose[f] - 0.06) for f in ("height", "width", "length")) <= 0.005,
            "pose",
        )
        for lens, cam in enumerate(("feed_top", result["lens"])):
            shot = i * 2 + lens + 1
            frame = read(f"frame{shot}.npz")
            need(frame["camera"].item() == cam and frame["shot"].item() == shot, "camera")
            same(frame["t"], a["times"][j], "time layer")
            camera = model.camera(cam)
            focal = 400 / math.tan(math.radians(float(camera.fovy[0])) / 2)
            same(frame["focal"], focal, "focal")
            rgb, depth = frame["rgb"], frame["depth"]
            need(
                rgb.shape == (800, 1280, 3)
                and rgb.dtype == np.uint8
                and depth.shape == (800, 1280)
                and depth.dtype == np.float32
                and depth.min() > 0,
                "image",
            )
            same(frame["gray"], np.rint(rgb @ [0.299, 0.587, 0.114]).astype(np.uint8), "gray")
            hashes.append(sha(rgb.tobytes()))
            pair = (hashes[-1], sha(depth.tobytes()), cam)
            if not i:
                fixed.append(pair)
            if i == 1:
                need(pair == fixed[lens], "static retake")
            need(camera.bodyid[0] == 0 and np.array_equal(camera.quat, [1, 0, 0, 0]), "camera extrinsics")

            def local(points, depth=depth, focal=focal, camera=camera, center=center, rot=rot):
                u, v = np.array(points).T
                need(((u >= 0) & (u < 1280) & (v >= 0) & (v < 800)).all(), "pixel")
                z = depth[v, u].astype(float)
                return (
                    np.column_stack(((u - 639.5) * z / focal, (399.5 - v) * z / focal, -z)) + camera.pos - center
                ) @ rot

            if not lens:
                point = local([report["command"]["point"]])[0]
                need(abs(abs(point).max() - 0.03) <= 0.001 and (rot @ point)[2] > 0.028, "click depth")
            codes = decoded(frame["gray"])
            recorded = (result if lens else result["wide"])["read"]["codes"]
            need(codes == [{k: c[k] for k in ("text", "format", "corners")} for c in recorded], "independent decode")
            if lens:
                need(sorted(c["text"] for c in codes) == expected, "missing narrow read")
            for c in codes:
                xyz = local(c["corners"])
                need([text for quad, text in stock if owns(quad, xyz)] == [c["text"]], "corner ownership")
    return hashes


def supervised(run, fixture):
    need(run.get("mode") == "interact", "interaction mode")
    need(type(run.get("fixture")) is int and run["fixture"] == fixture, "runner fixture")


def project(folder, pins, model, home, fixture, key, manifest, originals):
    """Return (raw, physical) for separate nero_three.verify. No ledger or scoring here."""
    folder = Path(folder)
    need(folder.resolve() == folder and folder.is_dir(), "trial root")

    def read(name):
        return load(folder, pins, name)

    raw = {f: read(f) for f in RAW}
    events, r, run = [json.loads(raw[f], object_pairs_hook=unique) for f in RAW]
    need(
        run["report_sha256"] == sha(raw["report.json"]) and run["steps"] == r["steps"] and r["fixture"] == fixture,
        "trial",
    )
    supervised(run, fixture)
    need(
        r["session"] == run["session"] == events[0]["session"]
        and r["source"] == run["source"] == "unverified"
        and run["dt_ns"] == 2_000_000,
        "session",
    )
    p = schedule(r, events)
    names = {
        "model.npz",
        "initial.xml",
        "rack.xml",
        "receipts.json",
        "events.json",
        *(b[2] for b in r["blocks"]),
        *(f"frame{i}.npz" for i in range(1, 7)),
        "final.npz",
    }
    need({f.name for f in folder.iterdir()} == names | set(RAW), "inventory")
    sources = {
        "nero_operator.py",
        "j02_gateway.py",
        "nero_printed_trial.py",
        "nero_printed.py",
        "nero_integrated_trial.py",
        "nero_integrated.py",
        "nero_index.py",
        "feed_transfer.py",
        "feed_transfer_trial.py",
        "feed_trial.py",
        "nero_transfer.py",
        "feed_read.py",
        "top_read.py",
        "nero_print.py",
    }
    need(names | sources == r["sha256"].keys() and all(pins[f] == h for f, h in r["sha256"].items()), "external pins")
    for f in ("initial.xml", "rack.xml"):
        read(f)
    fields = read("model.npz")
    required = {
        k
        for k in dir(model)
        if k.startswith(("body_", "jnt_", "dof_", "actuator_", "eq_", "geom_", "exclude_"))
        and not k.endswith(("rgba", "user", "plugin"))
        and isinstance(getattr(model, k), np.ndarray)
    }
    required.update(("qpos0", "sensor_type", "sensor_objid"))
    for kind, n in (("body", model.nbody), ("joint", model.njnt), ("actuator", model.nu), ("equality", model.neq)):
        same(fields.pop("name_" + kind), [getattr(model, kind)(i).name for i in range(n)], kind)
    need(required == fields.keys(), "model inventory")
    stock = papers(model, manifest, key, originals)
    need(home.shape == (16,) and np.isfinite(home).all(), "independent home")
    a = integrate(model, r, p, read, home)
    for k, v in fields.items():
        same(v, getattr(model, k), k)
    peak = clock(a["ns"], run, events, r["exposures"])
    out = metrics(a, p, model.body_inertia[2])
    hashes = optics(model, read, a, r, stock)
    return raw, out | dict(
        files={f: sha(b) for f, b in raw.items()},
        fixture=fixture,
        fixture_sha256=key,
        rgb_sha256=hashes,
        peak_pre_step_ns=peak,
        checks=dict.fromkeys("trace clock controls curtain frames depth pose ownership".split(), True),
    )
