"""Offline pick, arrival and PB audits. No runtime imports."""

import json
from pathlib import Path

import numpy as np

from validation.nero import DT, MANIFEST, assess, compiled, contacts, digest, rotations, same, stock, world_wrench

OUT = Path("sim/out")
PICK = OUT / "nero_pick/p01"
PB = OUT / "pb_live/live02"


def require(ok):
    if not ok:
        raise ValueError("inconsistent archive")


def public(keys, receipt):
    require(
        set(keys) == {"rgb", "depth", "focal"}
        and set(receipt) == {"status", "distances", "velocity", "target", "speed", "center"}
    )


def trigger(k, shot, event):
    require(k % 5 == 0 and event["geometry_step"] == k and event["trigger_step"] == event["delivery_step"] == k + 1)
    same([shot["geometry_t"], shot["t"]], [k * DT, (k + 1) * DT], "exposure")


def observe(path, r, d):
    shots = []
    for i, event in enumerate(r["events"], 1):
        k = r["stop_sample"] + 375 if i == 1 else len(d["t"]) - 1
        shot = json.loads((path / f"shot{i}.json").read_text())
        trigger(k, shot, event)
        receipt = shot["receipt"]
        frame = path / f"shot{i}.npz"
        require(i == event["shot"] == shot["shot"] and digest(frame) == shot["sha256"] == event["sha256"])
        same(receipt["distances"], d["distances"][k // 5], "curtain")
        require(receipt["speed"] == d["speed"][k] == 0)
        choice = event["selection"]
        with np.load(frame, allow_pickle=False) as z:
            public(z.files, receipt)
            if choice["click"] is None:
                require(choice["reasons"] == ["non_unique"] and not choice["confirmed"])
                shots.append(dict(step=k, status=receipt["status"], reasons=choice["reasons"], sha=shot["sha256"]))
                continue
            x, y = choice["click"]
            require(
                z["rgb"].shape == (800, 1280, 3) and z["depth"].shape == (800, 1280) and 0 <= x < 1280 and 0 <= y < 800
            )
            height = 1.4 - float(z["depth"][y, x])
        p = choice["pose"]
        shots.append(
            dict(
                step=k,
                status=receipt["status"],
                reasons=choice["reasons"],
                confirmed=choice["confirmed"],
                click_height_mm=height * 1000,
                edge_mm=p["edge_m"] * 1000,
                sha=shot["sha256"],
            )
        )
    return shots


def lift(d, r):
    cut = r["first_control"]
    n = len(d["t"])
    phases = "ready hover reach close raise hold lower release retreat park home rest".split()
    expected = np.repeat(phases, [1500, 1000, 750, 750, 1000, 5000, 1000, 750, 750, 1000, 1500, 250])
    side = r["side"]
    right = ("left", "right").index(side)
    body = 10 * right
    arm = slice(8 * right, 8 * right + 8)
    other = slice(8 * (1 - right), 8 * (1 - right) + 8)
    require(np.array_equal(d["phase"][cut:], expected) and not d["ctrl"][:, other].any())
    labels = [r["geoms"][str(i)] for i in range(50)]
    labels[0] = "feed_belt"
    steps = d["contact_step"]
    pairs = d["contact_geom"]
    require(set(map(tuple, np.unique(pairs, axis=0))) == {(0, 1), (1, 23 + 24 * right), (1, 25 + 24 * right)})
    frame = d["contact_frame"].reshape(-1, 3, 3)
    fingers = np.stack([rotations(d["xquat"][:, i]) for i in (10 + body, 11 + body)], axis=1)
    a, rows, f, tau = contacts(
        n, steps, pairs, d["contact_dist"], frame, d["contact_force"], labels, side, fingers, cut + 5000
    )
    require(rows.all())
    touch = pairs[:, 0] == 1
    t = steps[touch]
    j = (pairs[touch, 1] - 23 - 24 * right) // 2
    offset = (
        d["contact_pos"][touch] + frame[touch, 0] * d["contact_dist"][touch, None] / 2 - d["xpos"][t, 10 + body + j]
    )
    local = np.einsum("nji,nj->ni", fingers[t, j], offset)
    x, y, z = local.T
    width = np.interp(-y, [0, 0.005501196, 0.010022178], [0.01, 0.011686926, 0.012714881])
    require((abs(z) < 1e-5).all() and (abs(x) <= width + 1e-5).all() and y.min() >= -0.010033 and y.max() <= 1e-5)
    pos = d["qpos"][:, :3]
    same(pos, d["xpos"][:, 1], "box")
    rot = rotations(d["qpos"][:, 3:7])
    bottom = pos[:, 2] - 0.03 * abs(rot[:, 2]).sum(1)
    wrist = rotations(d["xquat"][:, 9 + body])
    relative = np.einsum("nji,nj->ni", wrist, pos - d["xpos"][:, 9 + body])
    velocity = np.vstack((d["qvel"], d["final_qvel"]))
    fullrot = np.concatenate((rot, rotations(d["final_qpos"][None, 3:7])))
    h = 0.000108 * np.einsum("tij,tj->ti", fullrot, velocity[:, 3:6])
    linear = 0.18 * np.diff(velocity[:, :3], axis=0)
    linear[:, 2] += DT * 0.18 * 9.81
    angular = np.diff(h, axis=0)
    np.add.at(linear, steps, -DT * f)
    np.add.at(angular, steps, -DT * (tau + np.cross(d["contact_pos"] - pos[steps], f)))
    start = cut + 5000
    stop = start + 5000
    hold = slice(start, stop)
    belt = np.bincount(steps[~touch], minlength=n) > 0
    require(not a["external"][:cut].any())
    result = assess(
        5000, bottom[cut:], pos[cut:], relative[cut:], velocity[cut:n, :3], **{k: v[cut:] for k, v in a.items()}
    )
    loaded = slice(cut + 3999, stop + 1000)
    q = np.vstack((d["qpos"], d["final_qpos"]))
    ctrl = d["ctrl"][:, arm]
    predicted = (ctrl - q[:-1, 7 + 9 * right : 15 + 9 * right]) * [80, 80, 80, 40, 40, 40, 40, 1000] - velocity[
        :-1, 6 + 9 * right : 14 + 9 * right
    ] * [
        5,
        5,
        5,
        5,
        3,
        3,
        3,
        10,
    ]
    limits = np.array([100] * 7 + [10])
    same(predicted.clip(-limits, limits), d["actuator_force"][:, arm], "stock drive")
    width = r["events"][0]["selection"]["pose"]["width"]
    err = abs(q[1:, 14 + 9 * right] - q[1:, 15 + 9 * right] - width)[loaded]
    result.update(
        slip_peak_frame=result["slip_peak_frame"] + cut,
        hold_steps=int(((a["grip"][hold] > 0).all(1) & ~belt[hold]).sum()),
        z_face_error_um=abs(z).max() * 1e6,
        compensated_error_rad=abs(ctrl[:, :7] - q[1:, 7 + 9 * right : 14 + 9 * right]).max(),
        initial_support_N=a["table"][cut - 1],
        terminal_support_N=a["table"][-250:].mean(),
        weakest_N=-d["actuator_force"][loaded, 7 + 8 * right].max(),
        width_error_mm=1000 * err.max(),
        last_touch=int(t.max()),
        release_mm=1000 * bottom[t.max()],
        dp_Ns=np.linalg.norm(linear, axis=1).max(),
        dh_Nms=np.linalg.norm(angular, axis=1).max(),
        terminal_speed_mm_s=1000 * np.linalg.norm(velocity[-251:, :3], axis=1).max(),
        peak_torque_Nm=abs(d["actuator_force"][:, arm][:, :7]).max(axis=0).tolist(),
        first_blank=int(
            d["sample_step"][np.flatnonzero((d["distances"] < 0).all((1, 2)) & (d["sample_step"] >= cut))[0]]
        ),
    )
    if result["width_error_mm"] > 12 or result["weakest_N"] < 2:
        result["failures"].append("loaded_alarm")
    if result["dp_Ns"] > 1e-6 or result["dh_Nms"] > 1e-5:
        result["failures"].append("balance")
    return result


PINS = {
    "cube/report.json": "2629c1f89ccccb53d01202c18922f8c83658a5ee77f70feace1d180269cb4adc",
    "cube/shot1.json": "6853fcd7ad80698c6264c9c8dd1fc3efdf314f944d2dcdcc0673664772a15bcf",
    "cube/shot2.json": "48443ba9763fc8c01e945ebeb67fed98ab03ba91a211556da3f983d54d53e4c6",
    "edge/report.json": "d1756390681285d44fb01fb5877f76d6ecabfd9a02720ff5b291050365b3cc89",
    "edge/shot1.json": "fd889bc97d99575d72a57542ab9cb24607e6992f3addae0ad01fc49fbca59137",
    "fresh/report.json": "e5dd43d7e8cd0eeb7e4d97bc9ef2456ca6e496f8dbf197aae79612ce2c39c277",
    "fresh/shot1.json": "b8e14df45fae33331584cdc8c3cc6fc51a8e8e03ccbeb020d7d8e7feb84dd80e",
    "offset/report.json": "5baa07bc66b9019c91651dfe6817f941708223d50477293238ae893ce8b7dc8f",
    "offset/shot1.json": "ee1462859a1165bf7175b6b8014ccbb6f6fcfa3855c0337b776a8a865ac1c198",
    "plan.json": "d8767ac9d4b2fafe161158cb2ace1d0d85d072fcc8a188b0e59bd03210488905",
}


def pick():
    for file, expected in PINS.items():
        require(digest(PICK / file) == expected)
    stock()
    plan = json.loads((PICK / "plan.json").read_text())
    require(plan["stock"] == digest(MANIFEST))
    out = {}
    for name in ("cube", "offset", "edge", "fresh"):
        path = PICK / name
        r = json.loads((path / "report.json").read_text())
        require(
            digest(path / "trace.npz") == r["trace"] and digest(path / "scene.xml") == r["xml"] == plan["scenes"][name]
        )
        require(plan["drives"][name] == r["drive"])
        with np.load(path / "trace.npz", allow_pickle=False) as z:
            d = dict(z)
        n = r["steps"]
        same(d["t"], np.arange(n) * DT, "clock")
        same(d["final_t"], n * DT, "end")
        same(d["sample_step"], np.arange(0, n, 5), "samples")
        zero = r["stop_sample"]
        cut = zero + 376
        ticks = np.arange(n)

        def ramp(u):
            y = np.clip(u / 250, 0, 1)
            return y**3 * (10 - 15 * y + 6 * y * y)

        same(d["speed"], r["drive"]["cruise"] * ramp(ticks) * (1 - ramp(ticks - r["brake_sample"])), "belt")
        require(zero - r["brake_sample"] == 250 and not d["speed"][zero:].any() and d["speed"][zero - 1] > 0)
        require(not d["ctrl"][:cut].any() and (d["phase"][:cut] == "feed").all())
        require(
            (n == cut and r["first_control"] is None and len(r["events"]) == 1)
            or (n > cut and r["first_control"] == cut and len(r["events"]) == 2)
        )
        same(np.unique(d["contact_friction"][:, 0]), [0.52], "mu")
        same(np.unique(d["contact_solref"], axis=0), [[0.004, 1]], "solref")
        require(all(np.isfinite(a).all() for a in d.values() if a.dtype.kind == "f"))
        same(d["qpos"][0, 7:], np.zeros(18), "home")
        same(d["qvel"][0], np.zeros(24), "initial velocity")
        same(
            np.diff(np.vstack((d["qpos"], d["final_qpos"]))[:, :3], axis=0),
            DT * np.vstack((d["qvel"][1:], d["final_qvel"]))[:, :3],
            "translation",
        )
        p = r["events"][0]["selection"]["pose"]
        radii = np.hypot(p["x"], p["y"] - np.array([0.45, -0.45]))
        elbow = (radii**2 + 0.0047**2 - 0.31**2 - 0.27001**2) / (2 * 0.31 * 0.27001)
        out[name] = dict(
            report=digest(path / "report.json"),
            trace=r["trace"],
            receipt=r["status"],
            reach=r["reach"],
            shots=observe(path, r, d),
            stop=zero,
            steps=n,
            warnings=int(d["warnings"].max()),
            bend_cos=elbow.tolist(),
            lift=lift(d, r) if n > cut else None,
        )
    return out


def bits(a, b):
    return (
        a.shape == b.shape
        and a.dtype == b.dtype
        and all(a[i : i + 64].tobytes() == b[i : i + 64].tobytes() for i in range(0, len(a), 64))
    )


def live():
    ledger = PB / "ledger.jsonl"
    require(digest(ledger) == "74db7672355e1c390e44808cc0a8639baf13db2735104968ca28b8893ab9826d")
    log = [json.loads(line) for line in ledger.read_text().splitlines()]
    require(
        (PB / "base.xml").read_bytes().replace(b'timestep=".0005"', b'timestep=".00025"')
        == (PB / "fine.xml").read_bytes()
    )
    out = dict(ledger=digest(ledger))
    reference = {}
    for i, name in enumerate(("base", "timed", "fine", "five", "pool")):
        us, count, _, _ = log[0]["plan"][name]
        path = PB / (name + ".npz")
        done = log[7 + 2 * i]
        require(digest(path) == done["digest"] and digest(path.with_suffix(".xml")) == log[i + 1]["xml"])
        with np.load(path, allow_pickle=False) as z:
            state, nodes, stats, hashes, support = (z[k] for k in ("state", "nodes", "stats", "hashes", "support"))
        n = (1500000 if count == 1 else 500000) // us
        same(state[:, 0], np.arange(n + 1) * us * 1e-6, "clock")
        require(nodes.shape == (n, 105 * count, 3) and stats.shape == (n, 9) and hashes.shape == (n, 32))
        for start in range(0, n, 100):
            sl = slice(start, start + 100)
            same(nodes[sl] - nodes[0], state[sl, 1 : 1 + 315 * count].reshape(-1, count * 105, 3), "node timing")
        duration = stats[:, 0].sum() * 1e-9
        same(duration, done["step_s"], "wall time")
        gaps = [int((a[np.argmax(a > 0) :] <= 0).sum()) for a in support.T]
        row = dict(
            step_s=duration,
            wall_s=done["wall"],
            first_half_s=stats[: 500000 // us, 0].sum() * 1e-9,
            contacts=int(stats[:, 1].sum()),
            cross=int(stats[:, 7].sum()),
            warnings=int(stats[:, 8].max()),
            five_islands=int((stats[:, 3] == 5).sum()),
            gap_steps=gaps,
            iter_peak=int(stats[:, 4].max()),
            depth_mm=1000 * stats[:, 5].max(),
            peak_N=stats[:, 6].max(),
            sha=done["digest"],
        )
        arrays = dict(state=state, nodes=nodes, hashes=hashes, support=support, stats=stats[:, 1:])
        if name in ("base", "five"):
            reference = arrays
        elif name in ("timed", "pool"):
            row["identical"] = {k: bits(reference[k], v) for k, v in arrays.items()}
        else:
            ids = [5 * i + j for i in (0, 3, 6) for j in (0, 2, 4)]
            common = [2 * i + j for i in ids for j in (0, 1)] + [70 + i for i in ids]
            same(state[0], reference["state"][0], "initial")
            delta = nodes[::2] - reference["nodes"]
            same(delta[0], np.zeros((105, 3)), "material points")
            v = (state[::2, 316:631] - reference["state"][:, 316:631]).reshape(-1, 105, 3)
            dp = 0.03 * v[:, :70].mean(1) + 0.15 * v[:, 70:].mean(1)
            row.update(
                same_state_boundaries=sum(bits(a, b) for a, b in zip(state[::2], reference["state"], strict=True)),
                node_mm=1000 * np.linalg.norm(delta, axis=2).max(),
                sample_mm=1000 * np.linalg.norm(delta[:, common], axis=2).max(),
                momentum_Ns=np.linalg.norm(dp[:-1], axis=1).max(),
                same_hash_steps=int((hashes[::2] == reference["hashes"]).all(1).sum()),
                final_q_mm=1000
                * np.linalg.norm((state[-1, 1:316] - reference["state"][-1, 1:316]).reshape(-1, 3), axis=1).max(),
            )
        out[name] = row
    return out


FROZEN = {
    "nero_pick/p02/cube/report.json": "58a82cb373ec35097483453e869340e8a1e4f808c5ece46d520d127ce492df01",
    "nero_pick/p02/cube/shot1.json": "6853fcd7ad80698c6264c9c8dd1fc3efdf314f944d2dcdcc0673664772a15bcf",
    "nero_pick/p02/cube/shot2.json": "48443ba9763fc8c01e945ebeb67fed98ab03ba91a211556da3f983d54d53e4c6",
    "nero_pick/p02/edge/report.json": "4b58ece571cadb360860529eda7b0f3e375650303222bb9f74ffdaaed4097381",
    "nero_pick/p02/edge/shot1.json": "fd889bc97d99575d72a57542ab9cb24607e6992f3addae0ad01fc49fbca59137",
    "nero_pick/p02/fresh/report.json": "9eb2af5bb7cca5161094aff4129b2dc736ebd3a1a567f1730ea4296ff4d58baf",
    "nero_pick/p02/fresh/shot1.json": "b8e14df45fae33331584cdc8c3cc6fc51a8e8e03ccbeb020d7d8e7feb84dd80e",
    "nero_pick/p02/fresh/shot2.json": "ec38825338a44cc6ebe35e72abccef81c7d0d0c35e5fa283ad0745d1d36444c0",
    "nero_pick/p02/offset/report.json": "4be734533a800b840cfe8632c7b26bb1bf623da47ea2b9d3a7fbd12d3c524a6c",
    "nero_pick/p02/offset/shot1.json": "ee1462859a1165bf7175b6b8014ccbb6f6fcfa3855c0337b776a8a865ac1c198",
    "nero_pick/p02/offset/shot2.json": "dd1eac07ef89b4cf5441882383b47994140b5c893e52d3f44b66bcbc6ac814ab",
    "nero_pick/p02/pair/report.json": "1ac04ffa053ea95eddc8dda2020d65a8deba90db482139cae92e9bc100af1f73",
    "nero_pick/p02/pair/shot1.json": "4ef2d258061a4a8d70297992acabc65f153005afea38f17f22217e4f180b928f",
    "nero_pick/p02/plan.json": "e892c6fe865d75ea8c821638f3983ea378a7cdb7f4f4fada1ccfc0860a38293a",
    "feed_arrival/a03/cube/receipts.json": "cea835e7897d70e419fae6c6f1dbe4750bbe8c406a337243ed843541be6912c7",
    "feed_arrival/a03/cube/report.json": "6a4c479dfc00fcf4abd2bd046da52481197a885722e000c94ffaaaf8658d9ece",
    "feed_arrival/a03/edge/receipts.json": "505c12f48740939673d2f4e6f361d85e7e901a8ff1e3481408c757bb828b8c3f",
    "feed_arrival/a03/edge/report.json": "68c2516b6a89df40c693edb9638cb378a9a08a92b7a804c6eda979c1e1efb792",
    "feed_arrival/a03/large/receipts.json": "350867185c08688c699e7828e1fa81216d86e321e0e97b9c0276bad2225864f2",
    "feed_arrival/a03/large/report.json": "181b9cae4d65b2cd64c9aae8530fc12ad866a3d5abdee55209d0f6efa5810660",
    "feed_arrival/a03/legacy/receipts.json": "c85b8552e9f30265390bac81c01ca852e7ec6123c534302e8762e30bb2df4bdc",
    "feed_arrival/a03/legacy/report.json": "c4a974817061df20c45f5948f6b741d633f9af256037faaaac4aff08e96cbeae",
    "feed_arrival/a03/offset/receipts.json": "20062d6cca19380544e53d16cf8a089209c1639a6f8e95a750218b35fec6e0dc",
    "feed_arrival/a03/offset/report.json": "b02b619473ce2941c8d177be860379f54f53d48ae4cef56549211264aff61ce2",
    "feed_arrival/a03/pair/receipts.json": "4e6a910f1f4f3d6b24542ba21b5a7e9b10d62e82ac95fad5c871e01b5aa3c574",
    "feed_arrival/a03/pair/report.json": "86586f86393671dc98db1fe62e20742cf66c1148430a816fe0cde7f34c2bc434",
    "feed_arrival/a03/plan.json": "a913f743995cd41c7a3a971c0f031c62285eafdd50a889af026d2697e9fe5cef",
    "feed_arrival/a03/roll/receipts.json": "058def296d97c49d6067e7f465e8eb58e35fcad118a9609a3cb9afd2ab3f14c6",
    "feed_arrival/a03/roll/report.json": "506cd38385b369893ac9d35175acc2f0095614f98357988d34b1367baf02bf29",
    "feed_arrival/a03/side/receipts.json": "c85b8552e9f30265390bac81c01ca852e7ec6123c534302e8762e30bb2df4bdc",
    "feed_arrival/a03/side/report.json": "ee39fa3db71894e53237b1d845f21e2682f1d0c4beb72cd73cc3c1497d18e426",
}


def section(center, turn):
    """Intersect horizontal lines at z=5 mm with the three local box slabs."""
    delta = np.zeros((231, 3))
    delta[:, 0] = np.arange(-110, 121) * 0.005
    delta[:, 2] = 0.005
    local = (delta - center) @ turn
    axis = turn[1]
    parallel = abs(axis) < 1e-12
    valid = (abs(local[:, parallel]) <= 0.03).all(1)
    a = (-0.03 - local[:, ~parallel]) / axis[~parallel]
    b = (0.03 - local[:, ~parallel]) / axis[~parallel]
    lo = np.minimum(a, b).max(1)
    hi = np.maximum(a, b).min(1)
    return np.where(valid & (hi >= lo), np.stack([0.359 + lo, 0.359 - hi]), -1)


def shadow(d, cut, side):
    right = int(side == "right")
    idx = np.flatnonzero((d["sample_step"] >= cut) & (d["status"] != "stopped"))[0]
    rows = []
    for i in range(idx - 3, idx + 3):
        k = int(d["sample_step"][i])
        xyz = d["qpos"][k, :3]
        box, wrist = rotations(d["xquat"][k, [1, 9 + 10 * right]])
        beams = d["distances"][i]
        same(section(xyz, box), beams, "visible section")
        hit = np.flatnonzero(beams[0] >= 0)
        rows.append(
            dict(
                step=k,
                gate=str(d["status"][i]),
                columns=hit[[0, -1]].tolist() if len(hit) else [],
                apparent_x_mm=5 * (hit[[0, -1]].mean() - 110) if len(hit) else None,
                xyz_mm=(1000 * xyz).tolist(),
                bottom_mm=1000 * xyz[2] - 30 * abs(box[2]).sum(),
                box_deg=np.degrees(np.arccos(np.clip(abs(box[2]).max(), 0, 1))),
                tool_deg=np.degrees(np.arccos(np.clip(-wrist[2, 0], -1, 1))),
                slide_deg=np.degrees(np.arcsin(abs(wrist[2, 2]))),
            )
        )
    return rows


def arrival(d, r, name):
    n = r["steps"]
    count = 2 if name == "pair" else 1
    same(d["t"], np.arange(n) * DT, "clock")
    same(d["final_t"], n * DT, "terminal")
    same(d["sample_step"], np.arange(0, n, 5), "samples")
    stop = r["stop_sample"]
    require(d["speed"][stop - 1] > 0 and not d["speed"][stop:].any())
    require(d["status"][(stop + 375) // 5] == "stopped")
    require(not d["ctrl"][: stop + 376].any())
    data = []
    for j in range(count):
        xyz = np.vstack((d["qpos"][:, 7 * j : 7 * j + 3], d["final_qpos"][7 * j : 7 * j + 3]))
        v = np.vstack((d["qvel"][:, 6 * j : 6 * j + 3], d["final_qvel"][6 * j : 6 * j + 3]))
        same(d["xpos"][:, j + 1], xyz[:-1], "box timing")
        same(np.diff(xyz, axis=0), v[1:] * DT, "velocity")
        pair = d["contact_geom"]
        rows = (np.sort(pair, axis=1) == [0, j + 1]).all(1)
        force, _ = world_wrench(
            d["contact_frame"][rows].reshape(-1, 3, 3), d["contact_force"][rows], (pair[rows, 1] == j + 1).astype(int)
        )
        support = np.bincount(d["contact_step"][rows], weights=force[:, 2], minlength=n)
        data.append(
            dict(
                end_support_min_N=support[-250:].min(),
                stop_support_N=support[stop + 375],
                zero_x_mm=1000 * xyz[stop, 0],
                shot_x_mm=1000 * xyz[stop + 375, 0],
                end_mm=(1000 * xyz[-1]).tolist(),
                dy_mm=1000 * (xyz[-1, 1] - xyz[0, 1]),
                end_speed_mm_s=1000 * np.linalg.norm(v[-1]),
            )
        )
    if name == "roll":
        rot = rotations(np.vstack((d["qpos"][:, 3:7], d["final_qpos"][3:7])))
        y = abs(rot[:, 1, 2])
        data[0].update(
            turns=DT * d["qvel"][:, 5].sum() / (2 * np.pi),
            outer_mm=(1000 * abs(xyz[:, 1]) + 210 * y + 30 * np.sqrt(np.maximum(0, 1 - y * y))).max(),
        )
    return dict(trace=r["trace"], zero=stop, end=n, positions=data, warnings=int(d["warnings"].max()))


def compensate(m, target, right):
    """Sum moments of downstream link weights with the two finger slides at zero."""
    base = 2 + 10 * right
    fixed = rotations(m["body_quat"][base : base + 10])
    origins = [np.zeros((len(target), 3))]
    turns = [np.broadcast_to(fixed[0], (len(target), 3, 3))]
    com = []
    for i in range(1, 10):
        parent = min(i - 1, 7)
        origins.append(origins[parent] + turns[parent] @ m["body_pos"][base + i])
        frame = turns[parent] @ fixed[i]
        if i <= 7:
            half = target[:, i - 1] / 2
            zero = np.zeros_like(half)
            frame = frame @ rotations(np.column_stack((np.cos(half), zero, zero, np.sin(half))))
        turns.append(frame)
        com.append(origins[i] + frame @ m["body_ipos"][base + i])
    mass = m["body_mass"][base + 1 : base + 10]
    weighted = np.stack(com, axis=1) * mass[None, :, None]
    arm = slice(right * 8, right * 8 + 7)
    desired = target.copy()
    for i in range(7):
        lever = weighted[:, i:].sum(1) - origins[i + 1] * mass[i:].sum()
        moment = np.cross(lever, [0, 0, 9.81])
        desired[:, i] += (moment * turns[i + 1][:, :, 2]).sum(1) / m["actuator_gainprm"][arm, 0][i]
    return desired.clip(*m["actuator_ctrlrange"][arm].T)


def second():
    stock()
    for file, expected in FROZEN.items():
        require(digest(OUT / file) == expected)
    result = {}
    for root in ("feed_arrival/a03", "nero_pick/p02"):
        plan = json.loads((OUT / root / "plan.json").read_text())
        require(plan["stock"] == digest(MANIFEST))
        group = {}
        for name, xml in plan["scenes"].items():
            path = OUT / root / name
            r = json.loads((path / "report.json").read_text())
            require(digest(path / "scene.xml") == r["xml"] == xml and digest(path / "trace.npz") == r["trace"])
            with np.load(path / "trace.npz", allow_pickle=False) as z:
                d = dict(z)
            require(all(np.isfinite(a).all() for a in d.values() if a.dtype.kind == "f"))
            row = arrival(d, r, name)
            row["target_error_mm"] = (
                row["positions"][0]["end_mm"][0] - 1000 * plan["drives"][name]["target"]
                if root == "feed_arrival/a03"
                else None
            )
            group[name] = row
            if root == "feed_arrival/a03":
                require(r["steps"] == r["stop_sample"] + 376)
                continue
            require(digest(path / "model.npz") == r["model"])
            thin = name in ("edge", "pair")
            with np.load(path / "model.npz", allow_pickle=False) as z:
                m = compiled(
                    z,
                    0.09 if thin else 0.18,
                    (0.115, 0.0775, 0.006) if thin else (0.03,) * 3,
                    belt_half=10.5,
                    second=name == "pair",
                )
            require(list(m["name_body"]) == r["bodies"])
            require(m["name_body"][m["geom_bodyid"]].tolist() == [r["geoms"][str(i)] for i in range(len(r["geoms"]))])
            same(d["qpos"][0, -18:], np.zeros(18), "home")
            same(d["qvel"][0], np.zeros_like(d["qvel"][0]), "zero velocity")
            same(
                np.diff(np.vstack((d["qpos"], d["final_qpos"]))[:, -18:], axis=0),
                DT * np.vstack((d["qvel"][1:], d["final_qvel"]))[:, -18:],
                "joint timing",
            )
            require(not d["goal"][: r["stop_sample"] + 376].any())
            same(m["geom_pos"][0], [-9.5, 0, -0.02], "belt")
            same(m["geom_priority"][1], 1, "material priority")
            same(np.unique(d["contact_friction"][:, :2]), [0.52], "mu")
            same(np.unique(d["contact_solref"], axis=0), [[0.004, 1]], "solref")
            same(d["ctrl"], np.clip(d["ctrl"], *m["actuator_ctrlrange"].T), "ctrl")
            ids = m["actuator_trnid"][:, 0]
            q = d["qpos"][:, m["jnt_qposadr"][ids]]
            v = d["qvel"][:, m["jnt_dofadr"][ids]]
            drive = (d["ctrl"] - q) * m["actuator_gainprm"][:, 0] + v * m["actuator_biasprm"][:, 2]
            same(d["actuator_force"], np.clip(drive, *m["actuator_forcerange"].T), "force")
            row.update(
                model=r["model"],
                shots=observe(path, r, d),
                receipt=r["status"],
                watch=r.get("watch_status"),
                reason=r.get("watch_reason"),
            )
            cut = r["first_control"]
            if cut is None:
                require(not d["goal"].any() and not d["ctrl"].any() and len(row["shots"]) == 1)
                continue
            require(cut == r["stop_sample"] + 376 and len(row["shots"]) == 2)
            right = int(r["side"] == "right")
            arm = slice(right * 8, right * 8 + 7)
            require(not d["goal"][:, 8 * (1 - right) : 8 * (1 - right) + 8].any())
            target = d["goal"][:, arm]
            same(compensate(m, target[cut:], right), d["ctrl"][cut:, arm], "gravity compensation")
            actual = np.vstack((q[1:, arm], d["final_qpos"][m["jnt_qposadr"][ids[arm]]]))
            same(d["goal"][:, 7::8], d["ctrl"][:, 7::8], "opening")
            error = abs(actual[cut:] - target[cut:]).max()
            metrics = lift(d, r)
            if error > 0.35:
                metrics["failures"].append("tracking")
            gap = d["qpos"][:, 14 + 9 * right] - d["qpos"][:, 15 + 9 * right]
            width = r["events"][0]["selection"]["pose"]["width"]
            restored = np.flatnonzero((d["sample_step"] > metrics["first_blank"]) & (d["distances"] >= 0).any((1, 2)))
            row.update(
                open_margin_mm=1000 * (gap[d["phase"] == "release"].max() - width),
                returns_at=int(d["sample_step"][restored[0]]),
                tracking_rad=error,
                lift=metrics,
                window=shadow(d, cut, r["side"]),
            )
        result[root] = group
    return result


if __name__ == "__main__":
    print(json.dumps(dict(p01=pick(), live02=live()), indent=2, allow_nan=False))
