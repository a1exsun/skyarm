"""Offline pick, arrival and PB audits. No runtime imports."""

import json
from pathlib import Path

import numpy as np

from validation.nero import (
    DT,
    MANIFEST,
    ORIGINAL,
    assess,
    compiled,
    contacts,
    digest,
    press_motion,
    rotations,
    same,
    stock,
    tip_face,
    world_wrench,
)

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
    extra = 250 if "ranges" in d else 0
    if extra:
        expected = np.concatenate((expected[:10000], np.full(extra, "observe"), expected[10000:]))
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
    loaded = slice(cut + 3999, stop + 1000 + extra)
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


P03 = OUT / "nero_pick/p03"
P03_PINS = {
    "cube/report.json": "bebe751c11bcbf623c604417780c5a834603aeeadd69f57d4a457761a9ba55e2",
    "cube/shot1.json": "6853fcd7ad80698c6264c9c8dd1fc3efdf314f944d2dcdcc0673664772a15bcf",
    "cube/shot2.json": "7c71c11199a95bd30cefca1f89cc7fb2d7a6585608e103da1be7ef7ac71c3634",
    "edge/report.json": "8e8f5945ae2c46360eb94dddf8f2b2d9b87d45d4475d33cc17a83dc7b66b4934",
    "edge/shot1.json": "fd889bc97d99575d72a57542ab9cb24607e6992f3addae0ad01fc49fbca59137",
    "fresh/report.json": "1d3e1b6131dba9523fff1f14ace1ad1184d9f8b70d029a6862321caeb9abe96f",
    "fresh/shot1.json": "b8e14df45fae33331584cdc8c3cc6fc51a8e8e03ccbeb020d7d8e7feb84dd80e",
    "fresh/shot2.json": "cbae4dcaf60944f6dd8d2f9c8713913b25b1f1606d3b87150788cb27a64d02e8",
    "offset/report.json": "0f2b0997bc2fc760fa0efb10fc6b8968acc0cdf898853bd112b5f34f83e199f5",
    "offset/shot1.json": "ee1462859a1165bf7175b6b8014ccbb6f6fcfa3855c0337b776a8a865ac1c198",
    "offset/shot2.json": "0949dfc0ad789351e4665c72a1dabd75cd4b25c945aa18a05b1366d7646de933",
    "pair/report.json": "72b3e8c70956a4a5ef3a048aeba38e918dc523b2feafa28a4b93a82e2ac3c7e2",
    "pair/shot1.json": "4ef2d258061a4a8d70297992acabc65f153005afea38f17f22217e4f180b928f",
    "plan.json": "d59bdbc540a8a15fdb4215769c033f7601091a72bc9afdce888c9a07854aacd6",
    "withdraw/report.json": "cbd096d7ca50efae2e89a91c841137738afa8898c67b0889f6102f01adf7b184",
    "withdraw/shot1.json": "6853fcd7ad80698c6264c9c8dd1fc3efdf314f944d2dcdcc0673664772a15bcf",
}

X = np.arange(-3, 4) * 0.008
Z = np.r_[np.arange(2, 150, 5), 150] * 0.001


def box_rays(pos, rot, half):
    """Distance to each side of a box along the 217 y-directed lines."""
    origin = np.zeros((31, 7, 3))
    origin[:, :, 0] = X
    origin[:, :, 2] = Z[:, None]
    local = np.einsum("nhwi,nij->nhwj", origin - pos[:, None, None], rot)
    axis = rot[:, None, None, 1, :]
    parallel = abs(axis) < 1e-12
    slope = np.where(parallel, 1.0, axis)
    a = (-half - local) / slope
    b = (half - local) / slope
    lo = np.where(parallel, -np.inf, np.minimum(a, b)).max(-1)
    hi = np.where(parallel, np.inf, np.maximum(a, b)).min(-1)
    valid = (lo <= hi) & ~(parallel & (abs(local) > half)).any(-1)
    return np.where(valid[:, None], np.stack((0.359 + lo, 0.359 - hi), axis=1), np.inf)


def layer_points(ranges, y):
    require(np.isfinite(ranges).all() and ((ranges == -1) | ((ranges >= 0) & (ranges <= 0.718))).all())
    span = 0.718 - ranges.sum(axis=1)
    mid = (ranges[:, 0] - ranges[:, 1]) / 2
    good = (ranges >= 0).all(1) & (span >= 0.025) & (span <= 0.105) & (abs(mid - y) <= 0.020)
    triplet = good[:, :, :-2] & good[:, :, 1:-1] & good[:, :, 2:]
    points = []
    for k, mask in enumerate(triplet):
        row, col = np.nonzero(mask)
        if not len(row):
            raise ValueError("no visible layer")
        j = col[row == row[0]] + 1
        require((np.diff(j) == 1).all())
        points.append((X[j].mean(), np.median(mid[k, row[0], j]), Z[row[0]]))
    return np.array(points)


def surface(vertices):
    """Project triangle interiors onto the ray grid and take each directional minimum."""
    low, high = vertices.min(1), vertices.max(1)
    x0, x1 = np.searchsorted(X, low[:, 0]), np.searchsorted(X, high[:, 0], side="right")
    z0, z1 = np.searchsorted(Z, low[:, 2]), np.searchsorted(Z, high[:, 2], side="right")
    count = (x1 - x0) * (z1 - z0)
    ids = np.repeat(np.arange(len(count)), count)
    k = np.arange(len(ids)) - np.repeat(count.cumsum() - count, count)
    col = x0[ids] + k % (x1 - x0)[ids]
    row = z0[ids] + k // (x1 - x0)[ids]
    a, b, c = vertices[ids].transpose(1, 0, 2)
    b, c = b - a, c - a
    den = b[:, 0] * c[:, 2] - b[:, 2] * c[:, 0]
    dx, dz = X[col] - a[:, 0], Z[row] - a[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = (dx * c[:, 2] - dz * c[:, 0]) / den
        v = (dz * b[:, 0] - dx * b[:, 2]) / den
    good = (u >= 0) & (v >= 0) & (u + v <= 1)
    y = a[good, 1] + u[good] * b[good, 1] + v[good] * c[good, 1]
    result = np.full((2, len(Z), len(X)), np.inf)
    for side, sign in enumerate((1, -1)):
        dist = 0.359 + sign * y
        np.minimum.at(result[side], (row[good], col[good]), np.where((dist >= 0) & (dist <= 0.718), dist, np.inf))
    return result


def hand_meshes():
    meshes = []
    for i, name in enumerate(("gripper_base", "gripper_flange", "gripper_link1", "gripper_link2")):
        data = np.fromfile(ORIGINAL / "assets" / (name + ".stl"), offset=84, dtype="(12,)f4,u2")
        tri = data["f0"][:, 3:].astype(float).reshape(-1, 3, 3)
        if i < 2:
            q = np.array([0.499998, -0.5, 0.500002, -0.5])
            tri = tri @ rotations(q[None] / np.linalg.norm(q))[0].T + (
                [0.0375, -2.02026e-8, -0.0235] if not i else [0.032, 0, -0.0235]
            )
        meshes.append((max(i - 1, 0), tri))
    return meshes


def hand_gap(x, r):
    bounds = np.full((2, len(x)), np.inf)
    for offset, tri in hand_meshes():
        v = tri.reshape(-1, 3)
        lo, hi = v.min(0), v.max(0)
        for j, sign in enumerate((1, -1)):
            body = 1 + 3 * j + offset
            axis = sign * r[:, body, 1]
            edge = sign * x[:, body, 1] + axis @ ((lo + hi) / 2) - abs(axis) @ ((hi - lo) / 2)
            ids = np.flatnonzero(edge < 0.006)
            if len(ids):
                points = np.unique(v, axis=0)
                for k in range(0, len(ids), 64):
                    sel = ids[k : k + 64]
                    edge[sel] = sign * x[sel, body, 1] + (axis[sel] @ points.T).min(1)
            bounds[j] = np.minimum(bounds[j], edge)
    return bounds.sum(0)


def hand_samples(d, right, expected, measured, indices):
    meshes = [(9 + right * 10 + offset, tri) for offset, tri in hand_meshes()]
    checks = []
    for i in indices:
        t = int(d["layer_step"][i])
        near = expected[i].copy()
        for body, tri in meshes:
            turn = rotations(d["xquat"][t, body][None])[0]
            v = tri @ turn.T + d["xpos"][t, body]
            if v[:, :, 2].min() <= 0.15:
                near = np.minimum(near, surface(v))
        matches = np.isclose(near, measured[i], atol=1e-6, rtol=0)
        checks.append(dict(step=t, mismatch=int((~matches).sum()), arm_first=int((near < expected[i]).sum())))
    return checks


def visibility(d, half, pair):
    steps = d["layer_step"]
    measured = np.where(d["ranges"] == -1, np.inf, d["ranges"])
    expected = np.full_like(measured, np.inf)
    for j, size in enumerate([half, [0.115, 0.085, 0.035]] if pair else [half]):
        for k in range(0, len(steps), 128):
            s = steps[k : k + 128]
            hit = box_rays(d["xpos"][s, j + 1], rotations(d["xquat"][s, j + 1]), np.array(size))
            expected[k : k + 128] = np.minimum(expected[k : k + 128], hit)
    require((measured <= expected + 1e-7).all())
    hidden = measured + 1e-7 < expected
    checks = []
    if len(steps) > 1:
        idx = int(np.flatnonzero(d["status"][steps // 5] != "stopped")[0])
        ids = [idx - 1, idx, idx + 1, 1001, 2000]
        if len(steps) < 3000:
            ids.extend([2005, 2012, 2013])
        else:
            back = np.flatnonzero((d["distances"][steps // 5] < 0).all((1, 2)))[-1] + 1
            ids.append(int(back))
        checks = hand_samples(d, d["ctrl"][:, 15].any(), expected, measured, ids)
    require(not any(c["mismatch"] for c in checks))
    return dict(
        sampled=checks,
        rays=measured.size,
        hidden=int((hidden & np.isfinite(expected)).sum()),
        extras=int((hidden & ~np.isfinite(expected)).sum()),
        nearest_box=int((~hidden & np.isfinite(expected)).sum()),
    )


def withdrawal(d, r):
    ref = json.loads((P03 / "cube/report.json").read_text())
    require(r["model"] == ref["model"] and r["xml"] == ref["xml"])
    k = r["withdraw_step"]
    n = len(d["t"])
    require(k == r["first_control"] + 10000 and n == k + 250 and (d["phase"][k:] == "observe").all())
    with np.load(P03 / "cube/trace.npz", allow_pickle=False) as z:
        for key, a in d.items():
            if key.startswith("final"):
                continue
            if key.startswith("contact_"):
                require(bits(a[d["contact_step"] < k], z[key][z["contact_step"] < k]))
            elif key == "ctrl":
                b = z[key][:n].copy()
                b[k:, 7] = np.clip(d["qpos"][k:, 14] + 0.01 * d["qvel"][k:, 13], 0, 0.05)
                same(a, b, "only finger command changes")
            elif key in ("goal", "phase", "speed", "t"):
                require(bits(a, z[key][:n]))
            else:
                end = (
                    np.searchsorted(d["layer_step"], k)
                    if key in ("ranges", "layer_step")
                    else np.searchsorted(d["sample_step"], k)
                    if key in ("sample_step", "status", "distances")
                    else k + int(key in ("qpos", "qvel", "xpos", "xquat"))
                )
                require(bits(a[:end], z[key][:end]))
        baseline = z["qpos"][k : n + 1, 2]
    step = d["contact_step"]
    g = d["contact_geom"]
    side = (g[:, 1] == 1).astype(int)
    world, _ = world_wrench(d["contact_frame"].reshape(-1, 3, 3), d["contact_force"], side)
    fingers = np.zeros((n, 2))
    for j in range(2):
        hit = g[:, 1] == 23 + 2 * j
        np.add.at(fingers[:, j], step[hit], d["contact_force"][hit, 0])
    vertical = np.bincount(step, weights=world[:, 2] * (g[:, 0] == 1), minlength=n)
    touch = int(step[(step >= k) & (g[:, 0] == 0)].min())
    z = np.r_[d["qpos"][:, 2], d["final_qpos"][2]]
    fall = 1000 * (z[k] - z[k:])
    drive = abs(d["actuator_force"][k:, 7])
    require(drive.max() <= 1e-6)
    loaded = fingers[k:touch].sum(1) > 0
    free = int(k + np.flatnonzero(loaded)[-1] + 1)
    require(not ((step >= free) & (step < touch)).any())
    gravity = abs(np.diff(d["qvel"][free : touch + 1, 2]) / DT + 9.81).max()
    signal = int(k + np.flatnonzero(d["actuator_force"][k:, 7] > -2)[0])
    require(r["signal"]["step"] == signal and r["signal"]["delivery"] == signal + 1)
    return dict(
        free_start=free,
        gravity_error=gravity,
        injection=k,
        signal=signal,
        peak_drive_N=drive.max(),
        first_normal_N=fingers[k].tolist(),
        first_vertical_N=vertical[k],
        last_positive=int(k + np.flatnonzero(loaded)[-1]),
        first_zero=int(k + np.flatnonzero(~loaded)[0]),
        first_15mm=int(k + np.flatnonzero(fall >= 15)[0]),
        belt=touch,
        after_contact_steps=n - touch,
        center_drop_mm=fall[touch - k],
        end_drop_mm=fall[-1],
        baseline_drop_mm=1000 * (baseline[0] - baseline[-1]),
        end_speed_mm_s=1000 * np.linalg.norm(d["final_qvel"][:3]),
        penetration_mm=-1000 * d["contact_dist"][step >= k].min(),
    )


def third():
    stock()
    for file, expected in P03_PINS.items():
        require(digest(P03 / file) == expected)
    plan = json.loads((P03 / "plan.json").read_text())
    same(plan["x"], X, "columns")
    same(plan["z"], Z, "heights")
    out = {}
    for name in plan["trials"]:
        path = P03 / name
        r = json.loads((path / "report.json").read_text())
        for key, file in (("trace", "trace.npz"), ("model", "model.npz"), ("xml", "scene.xml")):
            require(digest(path / file) == r[key])
        with np.load(path / "trace.npz", allow_pickle=False) as z:
            d = dict(z)
        cut = r["stop_sample"] + 376
        steps = d["layer_step"]
        same(steps, np.arange(cut - 1, r["steps"], 5), "layers")
        same(d["t"], np.arange(r["steps"]) * DT, "time")
        require(not d["speed"][cut - 1 :].any())
        half = [0.115, 0.0775, 0.006] if name in ("edge", "pair") else [0.03] * 3
        with np.load(path / "model.npz", allow_pickle=False) as z:
            m = compiled(z, 0.09 if name in ("edge", "pair") else 0.18, half, belt_half=10.5, second=name == "pair")
            same(
                [z["option_" + k] for k in ("timestep", "integrator", "cone", "impratio", "noslip_iterations")],
                [0.002, 3, 1, 10, 0],
                "solver",
            )
        require(not d["warnings"].any() and d["niter"].max() < 100)
        row = visibility(d, half, name == "pair")
        row.update(receipt=r["status"], shots=observe(path, r, d), trace=r["trace"])
        out[name] = row
        if r["first_control"] is None:
            require(not d["ctrl"].any() and len(steps) == 1)
            continue
        require(cut == r["first_control"])
        right = int(r["side"] == "right")
        arm = slice(right * 8, right * 8 + 7)
        target = d["goal"][:, arm]
        same(compensate(m, target[cut:], right), d["ctrl"][cut:, arm], "gravity")
        joint = slice(7 + right * 9, 14 + right * 9)
        post = np.vstack((d["qpos"][1:], d["final_qpos"]))
        require(abs(target[cut:] - post[cut:, joint]).max() <= 0.35)
        pose = r["events"][0]["selection"]["pose"]
        gap = post[:, 14 + right * 9] - post[:, 15 + right * 9]
        loaded = np.isin(d["phase"], ["raise", "hold", "observe", "lower"])
        loaded[cut + 3999] = True
        issues = np.flatnonzero(
            loaded & ((abs(gap - pose["width"]) > 0.012) | (d["actuator_force"][:, 7 + 8 * right] > -2))
        )
        require((len(issues) > 0) == (name == "withdraw"))
        if len(issues):
            require(issues[0] == r["withdraw_step"])
        else:
            require((gap[d["phase"] == "release"] >= pose["width"] + 0.005).any())
        points = layer_points(d["ranges"], pose["y"])
        phase = d["phase"][steps]
        loaded = np.isin(phase, ["hold", "observe"])
        high = points[loaded, 2][0]
        drop = steps[loaded & (high - points[:, 2] >= 0.015 - 1e-9)]
        empty = steps[(d["distances"][steps // 5] == -1).all((1, 2))]
        require(d["phase"][empty[0]] == "raise" and np.all(np.diff(empty) == 5))
        base = d["qpos"][steps, 2] - 0.03 * abs(rotations(d["qpos"][steps, 3:7])[:, 2]).sum(1)
        latch = np.flatnonzero(d["status"][steps // 5] != "stopped")[0]
        require(d["phase"][steps[latch]] == "raise" and 0 <= empty[0] - steps[latch] <= 5)
        require((d["status"][steps[latch:] // 5] == d["status"][steps[latch] // 5]).all())
        row.update(
            layer_error_mm=1000 * abs(base - points[:, 2]).max(),
            latch_step=int(steps[latch]),
            empty=int(empty[0]),
            back=int(empty[-1] + 5),
            high_mm=high * 1000,
        )
        require(high >= 0.022 and r["empty"] == empty[0] and r["back"] == empty[-1] + 5)
        if name == "withdraw":
            row.update(withdraw=withdrawal(d, r), drop=int(drop[0]))
            require(r["events_side"]["drop"]["step"] == drop[0] and r["events_side"]["drop"]["delivery"] == drop[0] + 1)
            require(d["phase"][row["back"]] == "observe" and r["events_side"]["early_return"]["step"] == row["back"])
            row["drop_actual_mm"] = 1000 * (d["qpos"][r["withdraw_step"], 2] - d["qpos"][drop[0], 2])
        else:
            require(d["phase"][row["back"]] == "lower" and not r["events_side"])
            rest = points[phase == "rest"]
            final = r["events"][1]["selection"]
            p = final["pose"]
            require(
                not len(drop)
                and len(rest) >= 16
                and rest[:, 2].max() <= 0.007
                and np.ptp(rest, axis=0).max() <= 0.005 + 1e-9
            )
            require(
                final["reasons"] == ["arrival_unconfirmed"]
                and max(abs(p[k] - pose[k]) for k in ("length", "width", "height")) <= 0.003
            )
            require(
                np.linalg.norm(rest[-1, :2] - [p["x"], p["y"]]) <= 0.01
                and np.hypot(p["x"] - pose["x"], p["y"] - pose["y"]) <= 0.01
            )
            row.update(rest=len(rest), lift=lift(d, r))
    return out


T01 = OUT / "nero_transfer/t01"
T01_REPORTS = {
    "b7": "7520a5b621e726376e083e412ce1ba9fab37ab3d2a67405d476d69402f9abbd7",
    "large": "f99d4f1f578474964f029e29a3c3bdaf730686d23449fd88f511705bb33ecaef",
    "left": "de1ef926a937229fdc74273f4ada6e781c9130c909fe5ec09210f3af25b06190",
    "right": "571f24e121872a92fa508fe3acb9f1691e9b78383e39e7bc7c484001f059284b",
}


def grasp(d, r, finger_ids, dual):
    x = d["xpos"]
    n = len(x)
    g = d["contact_geom"]
    t = d["contact_step"]
    frame = d["contact_frame"].reshape(-1, 3, 3)
    loads = d["contact_force"]
    require((g == 4).any(axis=1).all() and t.min() >= 0 and t.max() < n)
    sign = (g[:, 1] == 4).astype(int)
    other = g[np.arange(len(t)), 1 - sign]
    f, tau = world_wrench(frame, loads, sign)
    normal = frame[:, 0] * (2 * sign - 1)[:, None]
    push = np.zeros((n, 4))
    lift = np.zeros_like(push)
    valid = other < 2
    invalid_points = []
    for i in finger_ids:
        idx = np.flatnonzero(other == [26, 28, 50, 52][i])
        b = [2, 3, 5, 6][i]
        turn = r[t[idx], b].transpose(0, 2, 1)
        off = d["contact_pos"][idx] - normal[idx] * d["contact_dist"][idx, None] / 2 - x[t[idx], b]
        point = np.einsum("nij,nj->ni", turn, off)
        axis = np.einsum("nij,nj->ni", turn, normal[idx])
        if dual:
            ok = tip_face(point, axis) & (normal[idx, 1] * (-1 if i < 2 else 1) > 0)
        else:
            width = np.interp(-point[:, 1], [0, 0.005501196, 0.010022178], [0.01, 0.011686926, 0.012714881])
            ok = (
                (abs(point[:, 2]) < 1e-5)
                & (abs(point[:, 0]) <= width + 1e-5)
                & (point[:, 1] >= -0.010033)
                & (point[:, 1] <= 1e-5)
                & (axis[:, 2] <= -np.cos(np.deg2rad(5)))
            )
        if (~ok).any():
            rejected = point[~ok]
            invalid_points.append(
                dict(
                    finger=i + 1,
                    rows=len(rejected),
                    first=int(t[idx[~ok]].min()),
                    y_min_mm=1000 * rejected[:, 1].min(),
                    z_peak_mm=1000 * abs(rejected[:, 2]).max(),
                    max_N=loads[idx[~ok], 0].max(),
                )
            )
        rows = idx[ok]
        valid[rows] = True
        np.add.at(push[:, i], t[rows], loads[rows, 0])
        np.add.at(lift[:, i], t[rows], f[rows, 2])
    return g, t, other, f, tau, push, lift, valid, invalid_points


T02_REPORTS = {
    "left": "5210200826f24f2a950c7a695591c509ca28cf2a35e2291b191655871151fa8e",
    "right": "5d523f5bebac45481434cc5b73fa58f91d7f35b3ba73895ef2644dd4caed4c56",
    "b7": "434ba99736fd204e2562b9c1b04f5b80072a5af861aa8421756b31bd07fc6315",
    "large": "851487f78e45b066d55b139cfe5d9e68df6748ba2d83d84e4c0d22212462af81",
}


def paired_transfer():
    return {name: {batch: transfer(name, batch, True) for batch in ("t01", "t02")} for name in T02_REPORTS}


def transfer(name, batch="t01", details=False):
    finger_ids = [0, 1, 2, 3] if name in ("large", "b7") else [0, 1] if name == "left" else [2, 3]
    expected = {"t01": T01_REPORTS, "t02": T02_REPORTS}[batch][name]
    path = T01.parent / batch / name
    require(digest(path / "report.json") == expected)
    report = json.loads((path / "report.json").read_text())
    for file in ("scene.xml", "model.npz", "trace.npz"):
        require(digest(path / file) == report["sha256"][file])
    dual = name in ("large", "b7")
    half = np.array([0.175, 0.125, 0.1] if name == "b7" else [0.2, 0.145, 0.07] if dual else [0.03] * 3)
    mass = 2.5 if name == "b7" else 1.1 if dual else 0.18
    with np.load(path / "model.npz", allow_pickle=False) as z:
        m = compiled(z, mass, half, 0.64, 10.045, transfer=True)
    with np.load(path / "trace.npz", allow_pickle=False) as z:
        d = dict(z)
    n = 22250 if dual else 16750 if batch == "t01" else 15550
    same(d["t"], np.arange(n) * DT, "time")
    same(d["final_t"], n * DT, "end")
    same(d["qpos"][0], np.r_[-0.3 if dual else 0, 0, half[2] + 0.0002, 1, np.zeros(21)], "initial")
    same(d["ctrl"], np.clip(d["ctrl"], *m["actuator_ctrlrange"].T), "ctrl")
    ids = m["actuator_trnid"][:, 0]
    drive = (d["ctrl"] - d["qpos"][:, m["jnt_qposadr"][ids]]) * m["actuator_gainprm"][:, 0] + d["qvel"][
        :, m["jnt_dofadr"][ids]
    ] * m["actuator_biasprm"][:, 2]
    same(d["actuator_force"], np.clip(drive, *m["actuator_forcerange"].T), "drive")
    same(np.unique(d["contact_friction"][:, :2]), [0.52], "material")
    same(np.unique(d["contact_solref"], axis=0), [[0.004, 1]], "solref")
    start, up, end, settle = (4750, 6250, 15750, 17000) if dual else (3250, 4250, 11750, 12500)
    if batch == "t02" and not dual:
        start, up, end, settle = 3250, 3875, 10550, 11300
    hold = slice(up, up + 5000)
    convey = n - 1500
    same(report["phases"]["hold"], [up, up + 5000], "hold")
    x = d["xpos"]
    r = rotations(d["xquat"].reshape(-1, 4)).reshape(n, 7, 3, 3)
    pos = x[:, 0]
    same(pos, d["qpos"][:, :3], "center")
    motion = press_motion(x, r, half)
    bottom = motion["bottom"]
    extent = abs(r[:, 0]) @ half
    low, high = pos - extent, pos + extent
    margin = np.minimum.reduce([low[:, 0] - 0.11, 1.31 - high[:, 0], 0.27 - abs(pos[:, 1]) - extent[:, 1]])
    require(high[0, 0] < 0.09 and low[0, 0] > -20 and extent[0, 1] < 0.36)
    g, t, other, f, tau, push, lift, valid, invalid_points = grasp(d, r, finger_ids, dual)
    loads = d["contact_force"]
    support = np.bincount(t, weights=f[:, 2] * (other == 1), minlength=n)
    table = np.bincount(t[other < 2], minlength=n) > 0
    robot = np.bincount(t[other >= 2], minlength=n) > 0
    good = (push[:, finger_ids] > 0).all(1)
    actual = np.zeros_like(push)
    for i, geom in enumerate((26, 28, 50, 52)):
        mask = other == geom
        np.add.at(actual[:, i], t[mask], loads[mask, 0])
    squeeze = (actual[:, finger_ids] > 0).all(1)
    release = int(end + np.flatnonzero(~squeeze[end:])[0])
    crossed = (high[:, 0] >= 0.09) & (low[:, 0] <= 0.11)
    wrists = [4, 5] if dual else [4 + int(name == "right")]

    def slip(a, b):
        relative = motion["relative"][a:b]
        return 1000 * np.linalg.norm(relative - relative[0], axis=2)

    v = np.vstack([d["qvel"], d["final_qvel"]])
    same(np.diff(np.vstack([pos, d["final_qpos"][:3]]), axis=0), DT * v[1:, :3], "time layer")
    rot = rotations(np.vstack([d["qpos"][:, 3:7], d["final_qpos"][3:7]]))
    dh = np.diff(np.einsum("tij,tj->ti", rot, v[:, 3:6] * m["body_inertia"][1]), axis=0)
    dp = mass * (np.diff(v[:, :3], axis=0) + [0, 0, DT * 9.81])
    np.add.at(dp, t, -DT * f)
    np.add.at(dh, t, -DT * (tau + np.cross(d["contact_pos"] - pos[t], f)))
    speed = d["speed"]
    time = (np.arange(1250) + 1) * DT
    u = np.clip(np.minimum(time, 2.5 - time) / 0.5, 0, 1)
    same(speed[convey : convey + 1250], 0.15 * u**3 * (10 - 15 * u + 6 * u**2), "receiver drive")
    command = speed.sum() * DT
    moved = d["final_qpos"][0] - pos[convey, 0]
    load_error = abs(lift[up + 4750 : up + 5000].sum(1) / (mass * 9.81) - 1).max()
    failures = {}

    def check(label, mask, base=0):
        bad = np.flatnonzero(mask)
        if len(bad):
            failures[label] = base + int(bad[0])

    check("invalid_face", np.bincount(t[~valid], minlength=n) > 0)
    check("depth", np.bincount(t[d["contact_dist"] < -0.001], minlength=n) > 0)
    check("hold", ~good[hold] | table[hold] | (bottom[hold] < (0.1 if dual else 0.05)) | (motion["tilt"][hold] > 5), up)
    check("load", abs(lift[up + 4750 : up + 5000].sum(1) / (mass * 9.81) - 1) > 0.05, up + 4750)
    if dual:
        check("both", (lift[hold].reshape(-1, 2, 2).sum(2) <= 0).any(1), up)
    check("hold_slip", slip(up, up + 5000)[:, wrists].max(1) > 1, up)
    check("transport_slip", slip(start, end)[:, wrists].max(1) > 1, start)
    check("unsupported", support[settle:] <= 0, settle)
    check("robot_touch", robot[settle:], settle)
    check("overhang", margin[settle:] < 0, settle)
    zforce = lift[settle : settle + 250].sum(1)
    check("finger_support", zforce > 0, settle)
    check("stop", np.linalg.norm(v[-251:, :3], axis=1) > 0.01, n - 250)
    check("solver", (d["niter"] >= 100) | d["warnings"].reshape(n, -1).any(1))
    check("balance", (np.linalg.norm(dp, axis=1) > 1e-6) | (np.linalg.norm(dh, axis=1) > 1e-5))
    require(not speed[:convey].any() and not speed[-250:].any() and abs(command - 0.3) < 1e-10)
    check("distance", [abs(moved - command) > 0.01], n)
    check("release", [bottom[release] > 0.01 or bottom[np.flatnonzero(robot)[-1]] > 0.01], release)
    rail = d["qpos"][:, [14, 15, 23, 24]] * [1, -1, 1, -1]
    result = dict(
        first_loss_after_lift=int(up + np.flatnonzero(~good[up:])[0]),
        first_loss_mm=1000 * bottom[up + np.flatnonzero(~good[up:])[0]],
        continuous_C_from=int(np.flatnonzero(support <= 0)[-1] + 1),
        from_first_C_gaps=int((support[np.flatnonzero(support > 0)[0] :] <= 0).sum()),
        invalid_points=invalid_points,
        settle_z_N=[zforce.min(), zforce.max()],
        settle_C_N=[support[settle : settle + 250].min(), support[settle : settle + 250].max()],
        settle_contact_steps=int(robot[settle : settle + 250].sum()),
        last_touch_mm=1000 * bottom[np.flatnonzero(robot)[-1]],
        max_transport_wrist_mm=slip(start, end)[:, wrists].max(),
        report=expected,
        trace=report["sha256"]["trace.npz"],
        failures=failures,
        bad_rows=int((~valid).sum()),
        hold_mm=slip(up, up + 5000)[:, finger_ids + wrists].max(0).tolist(),
        transport_mm=slip(start, end)[:, finger_ids + wrists].max(0).tolist(),
        hold_clearance_mm=1000 * bottom[hold].min(),
        gap_clearance_mm=1000 * bottom[crossed].min(),
        tilt_deg=motion["tilt"][hold].max(),
        normal_N=push[hold].mean(0).tolist(),
        vertical_N=lift[hold].mean(0).tolist(),
        weight_error=load_error,
        depth_mm=-1000 * d["contact_dist"].min(),
        rail_mm=1000 * abs(rail - rail.clip(0, 0.05)).max(),
        release=release,
        release_mm=1000 * bottom[release],
        last_touch=int(np.flatnonzero(robot)[-1]),
        first_C=int(np.flatnonzero(support > 0)[0]),
        min_C_N=support[settle:].min(),
        margin_mm=1000 * margin[settle:].min(),
        moved_mm=1000 * moved,
        stop_speed_mm_s=1000 * np.linalg.norm(v[-251:, :3], axis=1).max(),
        dp=np.linalg.norm(dp, axis=1).max(),
        dh=np.linalg.norm(dh, axis=1).max(),
    )

    if not details:
        return result
    if batch == "t02":
        base = T01 / name
        cut = 16250 if dual else start
        require(digest(base / "report.json") == T01_REPORTS[name])
        old = json.loads((base / "report.json").read_text())["sha256"]
        for file in ("model.npz", "scene.xml"):
            require(old[file] == report["sha256"][file])
        require(digest(base / "trace.npz") == old["trace.npz"])
        with np.load(base / "trace.npz", allow_pickle=False) as z:
            rows = int((d["contact_step"] < cut).sum())
            require(rows == int((z["contact_step"] < cut).sum()))
            for field in d:
                if not field.startswith("final_"):
                    stop = (
                        rows if field.startswith("contact_") else cut + int(field in ("qpos", "qvel", "qacc_warmstart"))
                    )
                    if field == "carry":
                        result["carry_diff_N"] = abs(z[field][:stop] - d[field][:stop]).max()
                        continue
                    if not bits(z[field][:stop], d[field][:stop]):
                        raise ValueError((name, field, cut))
        result["prefix_steps"] = cut
    first = result["first_C"]
    raw = np.bincount(t, weights=f[:, 2] * (other >= 2), minlength=n)
    result.update(
        C_gap_partial=[
            dict(step=int(i), normal_N=actual[i].tolist(), vertical_N=raw[i], bottom_mm=1000 * bottom[i])
            for i in first + np.flatnonzero((support[first:] <= 0) & ~squeeze[first:])
        ],
        C_gap_no_robot=int(((support[first:] <= 0) & ~robot[first:]).sum()),
        C_gap_no_pressure=int(((support[first:] <= 0) & ~squeeze[first:]).sum()),
        landing_vz_mm_s=1000 * v[first, 2],
        peak_C_N=support.max(),
        peak_C_step=int(support.argmax()),
        early_C_N=support[first : first + 25].max(),
        peak_down_N=-raw[first : settle + 250].min(),
        rail_after_1s_mm=1000 * rail[500:].max(),
        rail_first=int(np.flatnonzero((rail > 0.05).any(1))[0]),
        transport_air_mm=slip(start, first)[:, wrists].max(),
        ungripped_air_steps=int((~squeeze[start:first] & ~table[start:first]).sum()),
        stages={},
    )
    cursor = 0
    for key, (a, b) in report["phases"].items():
        require(a == cursor and b > a)
        cursor = b
        section = slice(a, b)
        result["stages"][key] = dict(
            steps=b - a,
            invalid=int(((t >= a) & (t < b) & ~valid).sum()),
            no_valid_grip=int((~good[section]).sum()),
            no_pressure=int((~squeeze[section]).sum()),
            robot_steps=int(robot[section].sum()),
            C_steps=int((support[section] > 0).sum()),
            robot_min_N=raw[section].min(),
            robot_max_N=raw[section].max(),
            rail_max_mm=1000 * rail[section].max(),
            wrist_mm=slip(a, b)[:, wrists].max(),
        )
    require(cursor == n)
    return result


H03 = OUT / "nero_handover/h03"
H03_SHA = "c5567b4ad683273972002f264a18bfa1e116d359de93c2acfd5d3a1cd08ee283"


def relative_motion(x, r, bodies):
    frames = r[:, bodies].transpose(0, 1, 3, 2)
    delta = x[:, 0, None] - x[:, bodies]
    pos = np.einsum("tnij,tnj->tni", frames, delta)
    rot = frames @ r[:, 0, None]
    change = rot @ rot[0].transpose(0, 2, 1)
    deg = np.degrees(np.arccos(np.clip((np.trace(change, axis1=2, axis2=3) - 1) / 2, -1, 1)))
    return dict(mm=(1000 * np.linalg.norm(pos - pos[0], axis=2).max(0)).tolist(), deg=deg.max(0).tolist())


def runs(mask):
    bounds = np.flatnonzero(np.diff(np.r_[False, mask, False].astype(int)))
    return bounds.reshape(-1, 2)


def handover(h04=False):
    folder = OUT / "nero_handover/h04" if h04 else H03
    sha = "a4569241295bef413591bd01d1adc56b0647def4793da4610ddd9797928f7a7a" if h04 else H03_SHA
    flip, end = (9850, 12850) if h04 else (10500, 13000)
    require(digest(folder / "report.json") == sha)
    report = json.loads((folder / "report.json").read_text())
    for file in ("scene.xml", "model.npz", "trace.npz"):
        require(digest(folder / file) == report["sha256"][file])
    half = np.array([0.03, 0.05, 0.04])
    with np.load(folder / "model.npz", allow_pickle=False) as z:
        m = compiled(z, 0.18, half, 0.64, 10.045, transfer=True)
    with np.load(folder / "trace.npz", allow_pickle=False) as z:
        d = dict(z)
    n = 15850 if h04 else 16000
    same(d["t"], DT * np.arange(n), "clock")
    same(d["final_t"], n * DT, "end")
    x = d["xpos"]
    r = rotations(d["xquat"].reshape(-1, 4)).reshape(n, 7, 3, 3)
    same(d["qpos"][:, :3], x[:, 0], "box")
    same(d["qpos"][:, 3:7], d["xquat"][:, 0], "rotation")
    g, t, other, f, tau, push, lift, valid, bad = grasp(d, r, [0, 1, 2, 3], False)
    require(set(np.unique(other)) == {0, 26, 28, 50, 52})
    normal = np.zeros_like(push)
    for i, geom in enumerate((26, 28, 50, 52)):
        mask = other == geom
        np.add.at(normal[:, i], t[mask], d["contact_force"][mask, 0])

    def vertical(mask):
        return np.bincount(t, weights=f[:, 2] * mask, minlength=n)

    loads = np.stack([vertical((other == 26) | (other == 28)), vertical(other >= 50)], 1)
    table = vertical(other == 0)
    table_touch = np.bincount(t[other == 0], minlength=n) > 0
    touched = np.stack([np.bincount(t[np.isin(other, ids)], minlength=n) > 0 for ids in ([26, 28], [50, 52])], 1)
    bottom = x[:, 0, 2] - abs(r[:, 0, 2]) @ half
    error = np.degrees(np.arccos(np.clip(-r[:, 0, 2, 2], -1, 1)))
    land = int(flip + np.flatnonzero(table[flip:] > 0)[0])
    last = int(np.flatnonzero(touched.any(1))[-1])
    v = np.vstack([d["qvel"], d["final_qvel"]])
    rot = rotations(np.vstack([d["qpos"][:, 3:7], d["final_qpos"][3:7]]))
    dh = np.diff(np.einsum("tij,tj->ti", rot, v[:, 3:6] * m["body_inertia"][1]), axis=0)
    dp = 0.18 * (np.diff(v[:, :3], axis=0) + [0, 0, DT * 9.81])
    np.add.at(dp, t, -DT * f)
    np.add.at(dh, t, -DT * (tau + np.cross(d["contact_pos"] - x[t, 0], f)))
    gap = hand_gap(x, r)
    takeoff = int(np.flatnonzero(table_touch[:flip])[-1] + 1)
    solo = int(np.flatnonzero(touched[:, 0])[-1] + 1)
    out = dict(
        takeoff=takeoff,
        friction=np.unique(d["contact_friction"][:, :2]).tolist(),
        flip_min_mm=1000 * bottom[flip:end].min(),
        hand_gap_lower_mm=1000 * gap.min(),
        gap_step=int(gap.argmin()),
        min_air_error_deg=error[takeoff:land].min(),
        right_only_min_N=loads[solo:land, 1].min(),
        right_only_missing=int((push[solo:land, 2:] <= 0).any(1).sum()),
        end_error_deg=np.degrees(np.arccos(np.clip(-rot[-1, 2, 2], -1, 1))),
        report=sha,
        trace=report["sha256"]["trace.npz"],
        invalid=bad,
        penetration_mm=-1000 * d["contact_dist"].min(),
        warnings=int(d["warnings"].max()),
        iterations=int(d["niter"].max()),
        first_up=int(np.flatnonzero(error <= 5)[0]),
        landing=land,
        last_touch=last,
        release_mm=1000 * bottom[last],
        final_range_mm=1000 * np.linalg.norm(x[-100:, 0] - x[-100, 0], axis=1).max(),
        end_support_N=table[-100:].min(),
        up_error_deg={str(i): error[i] for i in (end - 1, land - 1, land, last, n - 1)},
        dp_Ns=np.linalg.norm(dp, axis=1).max(),
        dh_Nms=np.linalg.norm(dh, axis=1).max(),
        unsupported=runs(
            (normal.sum(1) == 0) & (table == 0) & (np.arange(n) >= takeoff) & (np.arange(n) < land)
        ).tolist(),
    )
    for j, key in enumerate(("left", "right")):
        both = (push[:, 2 * j : 2 * j + 2] > 0).all(1)
        span = runs(both)
        a, b = span[np.argmax(np.diff(span, axis=1))]
        win = slice(5850, 6000) if not j else slice(flip - 250, flip)
        ends = [np.flatnonzero(push[:, i] > 0)[[0, -1]] for i in (2 * j, 2 * j + 1)]
        lo, hi = max(e[0] for e in ends), min(e[1] for e in ends) + 1
        out[key] = dict(
            envelope=[int(lo), int(hi)],
            missing=int((~both[lo:hi]).sum()),
            envelope_motion=relative_motion(x[lo:hi], r[lo:hi], [1 + 3 * j, 2 + 3 * j, 3 + 3 * j]),
            first_last=np.flatnonzero(touched[:, j])[[0, -1]].tolist(),
            both=span.tolist(),
            solo_steps=int((both[win] & ~touched[win, 1 - j] & ~table_touch[win]).sum()),
            height_mm=1000 * bottom[win].min(),
            vertical_N=loads[win, j].mean(),
            min_N=loads[win, j].min(),
            longest=relative_motion(x[a:b], r[a:b], [1 + 3 * j, 2 + 3 * j, 3 + 3 * j]),
        )
    out["stages"] = {}
    for key, (a, b) in report["phases"].items():
        widths = (push[a:b] > 0).all(1)
        out["stages"][key] = dict(
            interval=[a, b],
            simultaneous=int(widths.sum()),
            longest_four=int(np.diff(runs(widths), axis=1).max(initial=0)),
            shared=int((widths & (loads[a:b] > 0).all(1)).sum()),
            vertical_N=loads[a:b].mean(0).tolist(),
            normal_N=normal[a:b].mean(0).tolist(),
            belt_steps=int(table_touch[a:b].sum()),
            bad_rows=int(((t >= a) & (t < b) & ~valid).sum()),
            relative=relative_motion(x[a:b], r[a:b], list(range(1, 7))),
        )

    if h04:
        require(valid.all())
        rail = d["qpos"][:, [14, 15, 23, 24]] * [1, -1, 1, -1]
        out["landing_check"] = contact_breaks(table, push[:, 2:], lift[:, 2:], t, bottom, v[:-1, 2], rail, land)
        share = slice(7600, 8100)
        ok = (push[share] > 0).all(1) & (loads[share] > 0).all(1) & (abs(loads[share].sum(1) - 1.7658) <= 0.05 * 1.7658)
        out["shared_runs"] = (runs(ok) + 7600).tolist()
        out["air_no_pair"] = int((~(push[takeoff:land] > 0).reshape(-1, 2, 2).all(2).any(1)).sum())
        for j, key in enumerate(("left", "right")):
            lo, hi = out[key]["envelope"]
            delta = x[lo:hi, 0] - x[lo:hi, 1 + 3 * j]
            wrist = np.einsum("tji,tj->ti", r[lo:hi, 1 + 3 * j], delta)
            out[key]["first_mm"] = int(lo + np.flatnonzero(np.linalg.norm(wrist - wrist[0], axis=1) > 0.001)[0])
    return out


J01 = OUT / "nero_integrated/j01"
LANES = "ABCDQ"
J_REPORTS = {
    "normal": "8ef72520f44c83bf5b225ac7686c7592cf6de9b7783028a7250736597386d224",
    "hold": "08e2d212eca9e83bc3899085f9f4cae19684e90ce35e67530ae77091fe783915",
    "wrong": "40f4dbfa79ada8eaacbd475106fe3703e252d710e5f44ad63e9fe475ab681dd9",
    "reject": "294696a21c53b64d8f88aa7728b343d04e83d115ea4810b6ce1023be9c6448de",
}


def paired_pose(a, b):
    delta = np.subtract(a, b)
    return bool(
        np.linalg.norm(delta[:2]) <= 0.002 and abs(delta[2:5]).max() <= 0.002 and abs((delta[5] + 45) % 90 - 45) <= 2
    )


def sole_lane(load, lane):
    return (load[:, lane] > 0) & (np.delete(load, lane, axis=1) <= 0).all(1)


def inactive(goal, ctrl, speed):
    return not goal.any() and not speed.any() and not ctrl[:, -1].any() and not np.diff(ctrl, axis=0).any()


def j_views(path, report, d, pos, r):
    printed = "scans" in report
    receipts = json.loads((path / "receipts.json").read_text())
    require(len(receipts) == len(d["distances"]))
    feed = d["feed"]
    zero = int(np.flatnonzero(feed > 0)[-1] + 1)
    # The first fully stopped control tick may precede the sampled zero receipt.
    first = report["timings"][0]["step"]
    require(abs(first - 380 - zero) <= 1 and first % 10 == 0)
    stop = next(10 * i for i, v in enumerate(receipts) if v["status"] == "stopped")
    require(not feed[stop:].any() and all(v["status"] == "stopped" and v["speed"] == 0 for v in receipts[stop // 10 :]))
    poses = []
    shots = []
    click = report["point"]
    u, v = click
    require(all(type(i) is int for i in click) and 0 <= u < 1280 and 0 <= v < 800)
    for j, event in enumerate(report["timings"]):
        k = first + j * 3000
        require(k == event["step"])
        receipt = receipts[k // 10]
        beams = d["distances"][k // 10, 0]
        ids = np.flatnonzero((beams >= 0).all(0))
        bounds = [
            ids.min() * 0.005 - 1.4025,
            ids.max() * 0.005 - 1.3975,
            beams[0, ids].min() - 0.359,
            0.359 - beams[1, ids].min(),
        ]
        same(bounds, receipt["bounds"], "curtain")
        number = j * (2 if printed else 1) + 1
        with np.load(path / f"frame{number}.npz", allow_pickle=False) as frame:
            require(
                frame["camera"].item() == "feed_top" and frame["shot"] == number and frame["depth"].shape == (800, 1280)
            )
            same(frame["t"], (k + 1) * DT, "frame")
            focal = float(frame["focal"])
            same(focal, 400 / np.tan(np.pi / 8), "lens")
            depth = float(frame["depth"][v, u])
        xyz = np.array([(u - 639.5) * depth / focal, (399.5 - v) * depth / focal, 1.4 - depth])
        local = r[k].T @ (xyz - pos[k])
        hit = bool(abs(local).max() < 0.031 and abs(xyz[2] - pos[k, 2] - 0.03) < 0.001)
        shot = dict(step=k, point_mm=(1000 * xyz).tolist(), hit=hit, box_mm=(1000 * pos[k]).tolist())
        shots.append(shot)
        if not report["views"]:
            require(not hit and click == [0, 0])
            continue
        require(
            click
            == [round(639.5 + np.mean(bounds[:2]) * focal / 1.27), round(399.5 - np.mean(bounds[2:]) * focal / 1.27)]
        )
        view = report["views"][j]
        require(
            hit
            and view["click"] == click
            and view["geometry_step"] == k
            and view["matched"]
            and (printed or not view["associated"])
        )
        p = view["pose"]
        pose = np.array([p[q] for q in ("x", "y", "height", "length", "width", "yaw")])
        require(p["period"] == 90 and abs(pose[:2]).max() <= 0.025 and abs(pose[2:5] - 0.06).max() <= 0.005)
        direction = r[k, :2, np.argmax(abs(r[k, 0]))]
        yaw = np.degrees(np.arctan2(direction[1], direction[0]))
        shot.update(
            pose=pose.tolist(),
            xy_mm=1000 * np.linalg.norm(pose[:2] - pos[k, :2]),
            yaw_deg=abs((yaw - pose[5] + 45) % 90 - 45),
        )
        poses.append(pose)
    require(len(receipts) * 10 == shots[-1]["step"] + 10 + (250 if "refused" in report["phases"] else 0))
    if poses:
        require(len(poses) == 2 and paired_pose(*poses) and report["side"] == (0 if poses[1][1] >= 0 else 8))
    return dict(zero=zero, stop=stop, click=click, shots=shots)


def j_model(path, d, papers=0):
    ref = OUT / "nero_index/i01/A/model.npz"
    require(digest(ref) == "b08b4c461924a2a70e1d0b664befe382651d976880608c344b3b3a150da4d17a")
    if not papers:
        require(digest(path / "initial.xml") == "67f587c884688161e92daa34a54d56132e5e205302bfa0d9e88fdf500ce97e09")
    require(digest(path / "rack.xml") == "85f25aa0f1dd0f84b706e19566eaec181a1a33c1531f39664ddd9b0ce32ef7a1")
    with np.load(path / "model.npz", allow_pickle=False) as z:
        m = dict(z)
    paper_ids = np.arange(15, 15 + papers)
    physical = np.delete(np.arange(len(m["geom_bodyid"])), paper_ids)
    if papers:
        require(
            (m["geom_bodyid"][paper_ids] == 2).all()
            and not m["geom_contype"][paper_ids].any()
            and not m["geom_conaffinity"][paper_ids].any()
        )
    with np.load(ref, allow_pickle=False) as base:
        for key in base:
            a = base[key]
            if key.startswith("body_") and key in ("body_pos", "body_quat", "body_invweight0"):
                a[2] = m[key][2]
            if key in ("dof_M0", "dof_invweight0"):
                a[1:7] = m[key][1:7]
            value = m[key]
            if papers:
                if key.startswith("geom_"):
                    value = value[physical]
                elif key == "body_geomadr":
                    value = np.where(value < 0, value, np.searchsorted(physical, value))
                elif key == "body_geomnum":
                    value = np.bincount(m["geom_bodyid"][physical], minlength=len(a))
                elif key == "dof_length":
                    a[4:7] = max(a[4], max(np.linalg.norm(m["geom_pos"][i]) + m["geom_rbound"][i] for i in paper_ids))
                    # The printed envelope is derived. Only these three lengths may round by one ULP.
                    require((abs(a[4:7] - value[4:7]) <= np.spacing(a[4:7])).all())
                    a[4:7] = value[4:7]
            require(np.array_equal(a, value))
    q = d["qpos"]
    same(m["body_pos"][2], q[0, 1:4], "initial center")
    same(m["body_quat"][2], q[0, 4:8], "initial attitude")
    same(m["qpos0"], q[0], "initial")
    if papers:
        same(q[0, np.r_[0, 8:26]], np.zeros(19), "rest")
    else:
        same(
            q[0],
            np.r_[
                0,
                -0.5049928701478148,
                -0.008820977123579821,
                0.0302,
                0.08969140939519821,
                -0.08969140939519819,
                0.7013953600364796,
                -0.7013953600364797,
                np.zeros(18),
            ],
            "f01",
        )
    ids = m["actuator_trnid"][:, 0]
    same(d["ctrl"], np.clip(d["ctrl"], *m["actuator_ctrlrange"].T), "commands")
    force = (d["ctrl"] - q[:, m["jnt_qposadr"][ids]]) * m["actuator_gainprm"][:, 0] + d["qvel"][
        :, m["jnt_dofadr"][ids]
    ] * m["actuator_biasprm"][:, 2]
    same(np.clip(force, *m["actuator_forcerange"].T), d["actuator_force"], "limits")
    arm = np.r_[2:9, 11:18]
    enc = d["sensordata"]
    same(enc[:, ::2], q[:, m["jnt_qposadr"][np.r_[0, arm]]], "encoder")
    same(enc[:, 1::2], d["qvel"][:, m["jnt_dofadr"][np.r_[0, arm]]], "rate")
    return m


def contact_breaks(table, push, lift, t, bottom, vz, rail, first):
    require(table[first] > 0)
    gap = (np.arange(len(table)) >= first) & (table <= 0)
    pair = (push > 0).all(1)
    z = lift.sum(1)
    touch = np.bincount(t, minlength=len(z)) > 0
    none = gap & ~touch
    partial = gap & ~pair & touch
    good = gap & pair & (z > 0)
    events = gap & ~good

    def sample(i):
        return dict(
            step=int(i),
            belt_N=table[i],
            normal_N=push[i].tolist(),
            up_N=z[i],
            bottom_mm=1000 * bottom[i],
            vz_mm_s=1000 * vz[i],
            touch=bool(touch[i]),
        )

    low = np.flatnonzero((rail < 0).any(1))
    return dict(
        first=first,
        continuous=int(np.flatnonzero(table <= 0)[-1] + 1),
        gaps=int(gap.sum()),
        first_gap=int(np.flatnonzero(gap)[0]) if gap.any() else None,
        pair_up=int(good.sum()),
        pair_nonpositive=int((gap & pair & (z <= 0)).sum()),
        partial=np.flatnonzero(partial).tolist(),
        no_contact=np.flatnonzero(none).tolist(),
        no_up=int((gap & (z <= 0)).sum()),
        pair_z_N=[z[good].min(), z[good].max()] if good.any() else [],
        pair_within_5pct=int((good & (abs(z - 1.7658) <= 0.05 * 1.7658)).sum()),
        rail_min_mm=1000 * rail.min(),
        rail_first=int(low[0]) if len(low) else None,
        samples=[sample(i) for i in np.flatnonzero(np.convolve(events, [1, 1, 1], "same"))],
    )


def j_case(path, name, printed=False, breaks=False):
    require(digest(path / "report.json") == (PRINT_REPORTS if printed else J_REPORTS)[name])
    report = json.loads((path / "report.json").read_text())
    for file in (
        "model.npz",
        "initial.xml",
        "rack.xml",
        "trace.npz",
        "receipts.json",
        "frame1.npz",
        *(() if name == "reject" else ("frame2.npz",)),
    ):
        require(digest(path / file) == report["sha256"][file])
    with np.load(path / "trace.npz", allow_pickle=False) as z:
        d = dict(z)
    papers = (2 if name == "conflict" else 1) if printed else 0
    require(("scans" in report) == printed)
    m = j_model(path, d, papers)
    q = d["qpos"]
    n = len(q)
    same(d["t"], np.arange(n) * DT, "ticks")
    same(d["final_t"], n * DT, "end")
    x = d["xpos"][:, [2, 10, 11, 12, 20, 21, 22]]
    r = rotations(d["xquat"][:, [2, 10, 11, 12, 20, 21, 22]].reshape(-1, 4)).reshape(n, 7, 3, 3)
    pos = x[:, 0]
    same(pos, q[:, 1:4], "center")
    same(r[:, 0], rotations(q[:, 4:8]), "orientation")
    views = j_views(path, report, d, pos, r[:, 0])
    lane = LANES.index(report["lane"])
    require(lane == (LANES.index(PRINT_PLAN[name][0]) if printed else 4 if name == "wrong" else 0))
    dest = (2 - lane) * 0.6
    ids = np.arange(4, 14, 2)
    same(ids, report["receivers"], "receivers")
    require([report["geoms"][i] for i in ids] == ["receive_" + i for i in LANES])
    # Map the five receiving belts to the common contact classifier, retaining actual IDs separately.
    pairs = d["contact_geom"]
    require((pairs == 14).any(1).all())
    finger = np.array([36, 38, 60, 62]) + papers
    require(list(m["geom_bodyid"][finger]) == [11, 12, 21, 22])
    mapping = np.full(len(m["geom_bodyid"]), 99)
    mapping[ids] = 1
    mapping[0] = 0
    mapping[14] = 4
    mapping[finger] = [26, 28, 50, 52]
    right = int(report["side"] == 8)
    fingers = [right * 2, right * 2 + 1]
    _, t, other, f, tau, push, lift, valid, bad = grasp(
        d | dict(xpos=x, contact_geom=mapping[pairs]), r, fingers, False
    )

    def zload(g):
        return np.bincount(t, weights=f[:, 2] * (pairs == g).any(1), minlength=n)

    load = np.column_stack([zload(i) for i in ids])
    feed = zload(0)
    v = np.vstack([d["qvel"], d["final_qvel"]])
    same(np.diff(np.vstack([pos, d["final_qpos"][1:4]]), axis=0), DT * v[1:, 1:4], "position")
    dp = 0.18 * (np.diff(v[:, 1:4], axis=0) + [0, 0, DT * 9.81])
    rot = rotations(np.vstack([q[:, 4:8], d["final_qpos"][4:8]]))
    dh = np.diff(np.einsum("tij,tj->ti", rot, v[:, 4:7] * m["body_inertia"][2]), axis=0)
    np.add.at(dp, t, -DT * f)
    np.add.at(dh, t, -DT * (tau + np.cross(d["contact_pos"] - pos[t], f)))
    rail = q[:, [15, 16, 24, 25]] * [1, -1, 1, -1]
    same(d["final_ctrl"], d["ctrl"][-1], "end control")
    same(
        np.diff(np.vstack([q[:, np.r_[0, 8:26]], d["final_qpos"][np.r_[0, 8:26]]]), axis=0),
        DT * v[1:, np.r_[0, 7:25]],
        "joint clock",
    )
    out = dict(
        report=digest(path / "report.json"),
        trace=report["sha256"]["trace.npz"],
        lane=report["lane"],
        views=views,
        steps=n,
        error=report["error"],
        warnings=int(d["warnings"].max()),
        iterations=int(d["niter"].max()),
        bad=bad,
        invalid=int((~valid).sum()),
        rail_mm=[1000 * rail.min(), 1000 * rail.max()],
        depth_mm=-1000 * d["contact_dist"].min(),
        dp=np.linalg.norm(dp, axis=1).max(),
        dh=np.linalg.norm(dh, axis=1).max(),
        positive_steps=(load > 0).sum(0).tolist(),
        belt_mm=(d["speed"].sum(0) * 2).tolist(),
        peak_torque_Nm=abs(d["actuator_force"][:, np.r_[0:7, 8:15]]).max(),
    )
    base = views["shots"][-1]["step"] + 1
    require((feed[views["stop"] : base] > 0).all())
    if printed:
        require(report["steps"] == n and not report["hold"])
        out["start_pose"] = q[0, 1:8].tolist()
        violations = np.flatnonzero(((rail < 0) | (rail > 0.05)).any(1))
        out["first_rail"] = int(violations[0]) if len(violations) else None
        out["first_rail_mm"] = (rail[violations[0]] * 1000).tolist() if len(violations) else None
        out["friction"] = np.unique(d["contact_friction"][:, :2]).tolist()

        out["printed"] = read_pairs(path, report, views, pos, r[:, 0], name)
    if name == "reject":
        if printed:
            require(
                n == base + 250
                and report["error"] == [base - 1, "invalid pair or point"]
                and report["phases"] == {"refused": [base, n]}
            )
            out.update(
                tail_steps=n - base,
                tail_min_N=feed[base:].min(),
                tail_drift_mm=1000 * np.linalg.norm(pos[base:] - pos[base - 1], axis=1).max(),
            )
        else:
            require(n == base and report["error"] == [n - 1, "point not confirmed"] and not report["phases"])
        out.update(
            inactive=inactive(d["goal"], d["ctrl"], d["speed"]),
            rack_mm=1000 * abs(q[:, 0]).max(),
            non_feed=int((other != 0).sum()),
            arm_rad=abs(q[:, np.r_[8:15, 17:24]]).max(),
        )
        return out
    require(not report["error"] and not d["goal"][:base].any())
    require(not np.diff(d["ctrl"][:base, :16], axis=0).any())
    require(np.flatnonzero(d["goal"].any(1))[0] == base)
    expected = [1500, 1000, 750, 625, 5000 if name == "hold" else 0, 800, 875, 750, 250, 1000, 1500, 1250, 250]
    phases = report["phases"]
    cursor = base
    for label, size in zip(
        "approach near close raise hold transfer lower release settle leave retreat convey stop".split(),
        expected,
        strict=True,
    ):
        require(phases[label] == [cursor, cursor + size])
        cursor += size
    require(cursor == n)
    start = phases["raise"][0]
    end = phases["lower"][1]
    settle = phases["settle"][0]
    convey = n - 1500
    extent = abs(r[:, 0]) @ np.full(3, 0.03)
    bottom = pos[:, 2] - extent[:, 2]
    robot = np.bincount(t[other > 1], minlength=n) > 0
    grip = (push[:, fingers] > 0).all(1)
    landing = int(np.flatnonzero(load[:, lane] > 0)[0])
    last = int(np.flatnonzero(robot)[-1])
    room = np.minimum.reduce(
        [
            pos[:, 0] - extent[:, 0] - 0.11,
            1.31 - pos[:, 0] - extent[:, 0],
            0.27 - abs(pos[:, 1] - q[:, 0] + dest) - extent[:, 1],
        ]
    )
    enc = d["sensordata"]
    aligned = (abs(enc[:, 0] - dest) <= 0.001) & (abs(enc[:, 1]) <= 0.002)
    parked = (abs(enc[:, 2::2]).max(1) < 0.015) & (abs(enc[:, 3::2]).max(1) < 0.025)
    occupied = d["ranges"].min(2) < 0.554
    sent = np.flatnonzero(d["speed"].any(1))
    gate = occupied[(sent - 1) // 25]
    wrist = 1 + right * 3
    local = np.einsum("tji,tj->ti", r[:, wrist], pos - x[:, wrist])

    def window(a, b):
        slip = 1000 * np.linalg.norm(local[a:b] - local[a], axis=1)
        fail = np.flatnonzero(slip > 1)
        return dict(steps=b - a, max_mm=slip.max(), first=int(a + fail[0]) if len(fail) else None)

    hold = None
    if name == "hold":
        a, b = phases["hold"]
        hold = window(a, b)
        hold.update(
            min_mm=1000 * bottom[a:b].min(),
            tilt_deg=np.degrees(np.arccos(np.clip(abs(r[a:b, 0, 2]).max(1).min(), 0, 1))),
            weight_error=abs(lift[b - 250 : b].sum(1) / 1.7658 - 1).max(),
            loss=int((~grip[a:b]).sum()),
            table=int((feed[a:b] > 0).sum()),
        )
    alone = sole_lane(load, lane) & ~robot
    air = slice(int(np.flatnonzero(feed > 0)[-1] + 1), landing)
    if breaks:
        require(printed and valid.all() and not np.delete(load, lane, axis=1).any() and not feed[landing:].any())
        result = contact_breaks(load[:, lane], push[:, fingers], lift[:, fingers], t, bottom, v[:-1, 3], rail, landing)
        result.update(
            trace=out["trace"],
            lane=report["lane"],
            settle=settle,
            size_error_mm=[[1000 * k - 60 for k in shot["pose"][2:5]] for shot in views["shots"]],
        )
        return result
    missing = (load[:, lane] <= 0) & (np.arange(n) >= landing)
    over = (pos[:, 0] + extent[:, 0] >= 0.09) & (pos[:, 0] - extent[:, 0] <= 0.11)
    curve = np.zeros_like(d["speed"])
    time = (np.arange(1250) + 1) * DT
    u = np.clip(np.minimum(time, 2.5 - time) / 0.5, 0, 1)
    curve[convey : convey + 1250, lane] = 0.15 * u**3 * (10 - 15 * u + 6 * u * u)
    same(d["speed"], curve, "convey")
    check_index = views["shots"][0]["step"] + 1
    same(phases["index"], [check_index + 500, check_index + 2500], "rack")
    require(not d["ctrl"][: check_index + 500, -1].any() and parked[check_index - 1 : base].all())
    require(np.all((d["ranges"] >= 0) & (d["ranges"] <= 0.556)))
    require(np.isclose(d["ctrl"][base:, -1], dest).all())
    same(np.unique(d["contact_friction"][:, :2]), [0.52], "mu")
    out.update(
        air=[air.start, air.stop],
        min_vertical_N=lift[air].sum(1).min(),
        mean_vertical_N=lift[air].sum(1).mean(),
        grip_N=push[air][:, fingers].min(0).tolist(),
        gap_min_mm=1000 * bottom[over].min(),
        partial=[
            dict(
                step=int(i), pressure_N=push[i, fingers].tolist(), vertical_N=lift[i].sum(), bottom_mm=1000 * bottom[i]
            )
            for i in np.flatnonzero(missing & ~grip)
        ],
        gaps_no_grip=int((missing & ~grip).sum()),
        gaps_no_touch=int((missing & ~robot).sum()),
        max_rad_s=abs(enc[:, 3::2]).max(),
        max_m_s=abs(v[:, [14, 15, 23, 24]]).max(),
        active_rail_mm=[1000 * rail[:, fingers].min(), 1000 * rail[:, fingers].max()],
        idle_rail_mm=[1000 * np.delete(rail, fingers, axis=1).min(), 1000 * np.delete(rail, fingers, axis=1).max()],
        rack_peak_N=abs(d["actuator_force"][:, -1]).max(),
        rack_error_mm=1000 * abs(enc[base:, 0] - dest).max(),
        command_rate=abs(np.diff(d["ctrl"][:, :16], axis=0) / DT).max(),
        rack_travel=abs(q[:, 0]).max(),
        arm="right" if right else "left",
        hold=hold,
        full=window(start, end),
        before_touch=window(start, landing),
        airborne_loss=int((~grip[start:landing] & (feed[start:landing] <= 0)).sum()),
        first_contact=landing,
        gaps=int((load[landing:, lane] <= 0).sum()),
        last_touch=last,
        last_mm=1000 * bottom[last],
        continuous=int(np.flatnonzero(load[:, lane] <= 0)[-1] + 1),
        settle=int(alone[settle : settle + 250].sum()),
        stop=int(alone[-250:].sum()),
        min_load_N=load[settle:, lane].min(),
        post_faults=int((~alone[settle:]).sum()),
        margin_mm=1000 * room[settle:].min(),
        locked=bool(aligned[base - 125 :].all()),
        empty=bool(not occupied[: (base - 1) // 25 + 1].any()),
        permit=bool(
            parked[sent - 1].all()
            and gate[:, lane].all()
            and (gate.sum(1) == 1).all()
            and sent.min() >= convey
            and sent.max() < n - 250
        ),
        moved_mm=1000 * (d["final_qpos"][1] - pos[convey, 0]),
        end_speed_mm_s=1000 * np.linalg.norm(v[-251:, 1:4], axis=1).max(),
    )
    checks = dict(
        slip=out["full"]["max_mm"] <= 1,
        airborne=not out["airborne_loss"] and out["min_vertical_N"] > 0,
        faces=out["invalid"] == 0,
        depth=out["depth_mm"] <= 1,
        solver=not out["warnings"] and out["iterations"] < 100,
        lane=not np.delete(load, lane, axis=1).any() and out["min_load_N"] > 0,
        release=not out["post_faults"] and out["last_mm"] <= 10 and out["margin_mm"] >= 0,
        send=out["permit"]
        and out["empty"]
        and out["locked"]
        and abs(out["moved_mm"] - 300) <= 10
        and out["end_speed_mm_s"] <= 10,
        rail=out["rail_mm"][0] >= 0 and out["rail_mm"][1] <= 50,
        balance=out["dp"] <= 1e-6 and out["dh"] <= 1e-5,
    )
    if hold is not None:
        checks["hold"] = (
            hold["max_mm"] <= 1
            and hold["min_mm"] >= 50
            and hold["tilt_deg"] <= 5
            and hold["weight_error"] <= 0.05
            and not hold["loss"]
            and not hold["table"]
        )
    out["failed"] = [k for k, v in checks.items() if not v]
    return out


def integrated():
    names = ("normal", "hold", "wrong", "reject")
    folders = [J01 / name / "trial" for name in names]
    require(all((path / "report.json").is_file() for path in folders))
    size = sum(p.stat().st_size for p in J01.rglob("*") if p.is_file())
    require(size <= 150 * 2**20)
    return dict(total_bytes=size, cases={name: j_case(path, name) for name, path in zip(names, folders, strict=True)})


J02 = OUT / "nero_printed/j02"
PRINT_REPORTS = {
    "single": "74fd33ccfea418e07a362b6af9a716f22f6c3f0ecd3d7b7de86e9cb07079dbbd",
    "wrong": "16a0ae6ff39bd5123a00e1f83189d028034a0de68c9b1f4b994c0188ba65602c",
    "turn": "be3ccdc986d8b5adb7bb0f7d138b5479db57c985a76ee60afca60c9a50bb21d7",
    "conflict": "f2677adac26ce23f1e577e6c6293fe1ecea1a2c632405988855f92353dd89f75",
    "blank": "473b009f01d165fb5a44d197d62a14c8e72b997a286e6bf0891d9b90b517d442",
    "reject": "7e87967a2d3d9fe7fb029d42409a6a70566362fca63c15e734c2af2eb0ff5851",
}
PRINT_PLAN = {
    "single": ("B", "B", "+z", [1]),
    "wrong": ("D", "B", "+z", [1]),
    "turn": ("C", "C", "+y", [0]),
    "conflict": ("Q", "Q", "-y", [0, 1]),
    "blank": ("Q", "Q", "-y", [3]),
    "reject": ("B", None, "+z", [1]),
}
PAPER_CODES = {0: "SA18572643", 1: "SA28371564", 3: None}


def paper_index(local, face, count):
    require(count in (1, 2) and local.shape == (4, 3) and np.isfinite(local).all())
    x, y, z = local.T
    u, v, h = {"+z": (x, y, z), "+y": (-x, z, y), "-y": (x, z, -y)}[face]
    require(abs(h - 0.0301).max() <= 0.001)
    half = 0.014 if count == 2 else 0.0275
    offsets = (-0.0145, 0.0145) if count == 2 else (0.0,)
    hits = [i for i, c in enumerate(offsets) if max(abs(u - c).max(), abs(v).max()) <= half]
    require(len(hits) == 1)
    return hits[0], 1000 * abs(h - 0.0301).max()


def decode_frame(path, number, k, face, papers, center, turn, sha):
    import zxingcpp

    file = path / f"frame{number}.npz"
    require(digest(file) == sha[file.name])
    lens = "feed_top" if number % 2 else "scan_0_0"
    with np.load(file, allow_pickle=False) as z:
        rgb, depth = z["rgb"], z["depth"]
        require(rgb.shape == (800, 1280, 3) and rgb.dtype == np.uint8 and depth.shape == (800, 1280))
        require(np.isfinite(depth).all() and (depth > 0).all() and z["camera"].item() == lens and z["shot"] == number)
        same(z["t"], (k + 1) * DT, "pair time")
        focal = float(z["focal"])
        same(focal, 400 / np.tan(np.deg2rad(45 if number % 2 else 11.5) / 2), "pair lens")
    found = []
    for code in zxingcpp.read_barcodes(rgb, formats=zxingcpp.BarcodeFormat.QRCode):
        box = code.position
        points = np.array([[p.x, p.y] for p in (box.top_left, box.top_right, box.bottom_right, box.bottom_left)])
        require((points >= 0).all() and (points < [1280, 800]).all() and len(np.unique(points, axis=0)) == 4)
        u, v = points.T
        d = depth[v, u].astype(float)
        xyz = np.column_stack(((u - 639.5) * d / focal, (399.5 - v) * d / focal, 1.4 - d))
        index, error = paper_index((xyz - center) @ turn, face, len(papers))
        found.append(
            dict(
                text=code.text,
                paper=papers[index],
                corners=points.tolist(),
                plane_mm=error,
                match=code.text == PAPER_CODES[papers[index]],
            )
        )
    return found


def read_pairs(path, report, views, pos, r, name):
    command, dev, face, papers = PRINT_PLAN[name]
    scans = report["scans"]
    require(len(scans) == len(views["shots"]) == (1 if name == "reject" else 2))
    expected = sorted(PAPER_CODES[i] for i in papers if PAPER_CODES[i])
    pairs = []
    for j, (scan, shot) in enumerate(zip(scans, views["shots"], strict=True)):
        k = shot["step"]
        require(scan["wide"]["geometry_step"] == k and scan["shot"] == 2 * j + 2 and scan["wide"]["shot"] == 2 * j + 1)
        require(scan["lens"] == "scan_0_0")
        require(scan["wide"]["pose"] == scan["pose"] and scan["wide"]["matched"])
        if name != "reject":
            require(report["views"][j]["pose"] == scan["pose"] and shot["hit"])
            require(
                shot["xy_mm"] <= 2 and shot["yaw_deg"] <= 1 and max(abs(np.array(shot["pose"][2:5]) - 0.06)) <= 0.002
            )
        wide, narrow = [decode_frame(path, 2 * j + i, k, face, papers, pos[k], r[k], report["sha256"]) for i in (1, 2)]
        for rec, observed in ((scan["wide"], wide), (scan, narrow)):
            for code in rec["read"]["codes"]:
                corners = np.asarray(code["corners"])
                require(
                    corners.shape == (4, 2)
                    and np.isfinite(corners).all()
                    and (corners >= 0).all()
                    and (corners < [1280, 800]).all()
                )
                same(corners, next(v["corners"] for v in observed if v["text"] == code["text"]), "observed corners")
        codes = sorted(c["text"] for c in narrow)
        unique = codes if len(codes) == 1 else []
        pairs.append(
            dict(
                wide=wide,
                narrow=narrow,
                texts=codes,
                read_match=codes == expected and all(c["match"] for c in wide + narrow),
                recorded=scan["read"]["texts"],
                agrees=codes == sorted(scan["read"]["texts"]) and sorted(scan["associated"]) == unique,
                assigned=unique if shot["hit"] else [],
            )
        )
    if name == "reject":
        require(report["selected"] is None)
    else:
        choice = report["selected"]
        require(
            choice["point"] == views["click"] and choice["lane"] == command and pairs[0]["texts"] == pairs[1]["texts"]
        )
        require(sorted(choice["associated"]) == pairs[0]["assigned"])
    return dict(command=command, development=dev, business=None, face=face, pairs=pairs)


def delivered(row):
    if "moved_mm" not in row or abs(row["moved_mm"] - 300) > 10 or row["post_faults"] or row["end_speed_mm_s"] > 10:
        return None
    ids = np.flatnonzero(row["positive_steps"])
    if len(ids) != 1 or abs(row["belt_mm"][ids[0]] - 300) > 1e-6:
        return None
    return LANES[ids[0]]


def printed_cases():
    folders = {name: J02 / name / "trial" for name in PRINT_PLAN}
    require(all((p / "report.json").is_file() for p in folders.values()))
    out = {}
    for name, path in folders.items():
        row = j_case(path, name, True)
        row["delivered"] = delivered(row)
        row["support_lanes"] = [LANES[i] for i in np.flatnonzero(row["positive_steps"])]
        out[name] = row
    for name in ("wrong", "reject"):
        require(out[name]["start_pose"] == out["single"]["start_pose"])
        count = out[name]["views"]["shots"][0]["step"] + 1
        with (
            np.load(folders["single"] / "trace.npz", allow_pickle=False) as base,
            np.load(folders[name] / "trace.npz", allow_pickle=False) as test,
        ):
            for key in ("qpos", "qvel", "qacc_warmstart", "ctrl", "goal", "feed", "speed", "actuator_force"):
                require(bits(base[key][:count], test[key][:count]))
        out[name]["same_prefix_steps"] = count
    return out


def blocked_fixed(force, hits, active, stock):
    require(active not in stock)
    return [
        lane
        for i, lane in enumerate("ABCDQ")
        if lane != active and lane not in stock and (force[i, 4] > 0.01 or hits[i, 273:].any())
    ]


def touches(pos, axis, center, half):
    offset = pos[:, None, None, :] - center
    v = axis[:, None, None, :]
    scale = np.where(v == 0, 1, v)
    a = (-half - offset) / scale
    b = (half - offset) / scale
    enter = np.where(v == 0, -np.inf, np.minimum(a, b)).max(-1)
    leave = np.where(v == 0, np.inf, np.maximum(a, b)).min(-1)
    return ((v != 0) | (abs(offset) <= half)).all(-1) & (leave >= np.maximum(0, enter))


def paired_outlet():
    root = OUT / "feed_pair/k02"
    sha = "9057dd5e3806162f873742efc53422fc6b9edd497a5504e626d8f1e8baffd2db"
    require(digest(root / "report.json") == sha)
    report = json.loads((root / "report.json").read_text())
    n = 36881
    require(report["steps"] == n and report["error"] == [n, "ValueError", "blocked outlet"])

    def packet(name):
        path = root / name
        require(not path.is_symlink() and digest(path) == report["sha256"][name])
        with np.load(path, allow_pickle=False) as z:
            return dict(z)

    m = packet("model.npz")
    names = m["name_geom"]
    require(
        names[[0, 7, 18, 96, 170, 219]].tolist()
        == ["feed_belt", "fixed_C", "receive_C", "grade_C_0", "feed_000", "feed_001"]
    )
    site = m["sensor_objid"][-25:].reshape(5, 5)[:, 2:]
    require(not m["site_bodyid"][site].any() and not m["geom_bodyid"][[3, 5, 7, 9, 11]].any())
    center = m["site_pos"][site]
    half = m["site_size"][site]
    sensors = np.zeros((n, 5, 5))
    forces = np.zeros((n, 5))
    hits = np.zeros(((n + 9) // 10, 5, 444, 2), bool)
    near = np.full((n, 2), np.inf)
    previous = None
    velocity = np.zeros((n + 1, 2))
    pads = np.zeros((n, 2))
    normals = np.zeros((n, 2))
    predicted = np.zeros((n, 5, 3))
    wrist = []
    depth = 0
    start = 0
    peak = 0
    groups = []
    for end in [*range(1000, n, 1000), n]:
        d = packet(f"steps_{end:06d}.npz")
        k = np.arange(start, end)
        require(abs(d["t"] - k * DT).max() < 1e-8)
        same(d["sample_step"], k[::10], "scan clock")
        raw = d["ranges"]
        require(raw.shape == (len(k[::10]), 5, 444, 2) and ((0 <= raw) & (raw <= 0.556)).all())
        hits[k[::10] // 10] = raw < 0.554
        enc = d["sensordata"]
        sensors[k] = enc[:, 30:].reshape(-1, 5, 5)
        require(not d["warnings"].any() and d["niter"].max() < m["iterations"])
        require(not d["ctrl"][:, -1].any() and (abs(enc[:, :2]) <= [0.001, 0.002]).all())
        require(not d["speed"][:, m["channels"] != "C"].any())
        speed = d["speed"][:, m["channels"] == "C"]
        same(speed, np.repeat(speed[:, :1], speed.shape[1], axis=1), "belt")
        u = np.clip((k - 14450) / 250, 0, 1)
        same(speed[:, 0], 0.15 * u**3 * (10 - 15 * u + 6 * u**2), "C profile")
        idle = enc[k >= 14450]
        require((abs(idle[:, 2:30:2]) < 0.015).all() and (abs(idle[:, 3:30:2]) < 0.025).all())
        require(not speed[k < 14450].any() and not d["feed"][k >= 1890].any())
        q = d["qpos"]
        velocity[k] = d["qvel"][:, [3, 27]]
        same(np.diff(q[:, np.r_[1:4, 26:29]], axis=0), DT * d["qvel"][1:, np.r_[1:4, 25:28]], "free bodies")
        same(q[:, 1:4], d["xpos"][:, 2], "first")
        same(q[:, 26:29], d["xpos"][:, 23], "second")
        if start:
            same(q[0, 1:4] - previous[:3], DT * d["qvel"][0, 1:4], "boundary")
            same(q[0, 26:29] - previous[3:], DT * d["qvel"][0, 25:28], "boundary")
        previous = q[-1, np.r_[1:4, 26:29]]
        delta = q[:, 1:4] - d["xpos"][:, 20]
        wrist.append(np.einsum("tji,tj->ti", rotations(d["xquat"][:, 20]), delta))
        g = d["contact_geom"]
        t = d["contact_step"]
        require(((start <= t) & (t < end)).all() and (np.isin(g, [170, 219]).sum(1) == 1).all())
        box = np.isin(g[:, 1], [170, 219])
        other = np.where(box, g[:, 0], g[:, 1])
        second = (g == 219).any(1)
        require(not other[second].any())
        pad = np.isin(names[other], ["right_gripper_link1", "right_gripper_link2"])
        deck = np.isin(other, [18, 96])
        fixed = other == 7
        require(((other == 0) | deck | fixed | pad).all())
        frame = d["contact_frame"].reshape(-1, 3, 3)
        f = d["contact_force"]
        z = np.einsum("ij,ij->i", frame[:, :, 2], f[:, :3]) * np.where(box, 1, -1)
        for j, mask in enumerate(((other == 0) & ~second, deck, fixed, pad, second)):
            np.add.at(forces[:, j], t[mask], z[mask])
        for j in range(2):
            idx = names[other] == f"right_gripper_link{j + 1}"
            np.add.at(pads[:, j], t[idx], f[idx, 0])
        for j, mask in enumerate((deck, fixed)):
            np.add.at(normals[:, j], t[mask], f[mask, 0])
            u = mask & (z > 0)
            np.minimum.at(near[:, j], t[u], abs(d["contact_pos"][u, 0] - [6.91, 6.916][j]))
        if fixed.any():
            # Intersect the forward normal ray into the parcel with each fixed touch volume.
            pos = d["contact_pos"][fixed]
            axis = frame[fixed, 0] * np.where(box[fixed, None], 1, -1)
            ray = touches(pos, axis, center, half)
            np.add.at(predicted, t[fixed], ray * f[fixed, 0, None, None])
        depth = max(depth, -d["contact_dist"].min())
        peak = max(peak, int(d["niter"].max()))
        groups.append([start, end])
        start = end
    final = packet("final.npz")
    require(abs(final["t"] - n * DT) < 1e-8)
    same(final["qpos"][1:4] - previous[:3], DT * final["qvel"][1:4], "end")
    same(final["qpos"][26:29] - previous[3:], DT * final["qvel"][25:28], "end")
    velocity[-1] = final["qvel"][[3, 27]]
    residual = 0.18 * (np.diff(velocity, axis=0) + DT * 9.81) - DT * np.column_stack(
        (forces[:, :4].sum(1), forces[:, 4])
    )
    same(predicted, sensors[:, :, 2:], "touch projection")
    same(normals[:, 0], sensors[:, 2, 0], "moving")
    same(normals[:, 1], sensors[:, 2, 4], "fixed")
    active = np.flatnonzero((forces[:, 1] > 0) & (forces[:, 2] > 0))
    blocked = {
        str(10 * i): lanes
        for i in range(1445, len(hits))
        if (lanes := blocked_fixed(sensors[10 * i], hits[i], "C", ()))
    }
    travel = np.concatenate(wrist)[8141:10441]
    air = slice(int(np.flatnonzero(forces[:, 0] > 0)[-1] + 1), int(np.flatnonzero(forces[:, 1] > 0)[0]))
    require(not hits[:, :, 273:].any())
    require(not hits[:, [0, 1, 3, 4], :273].any())
    require(not (sensors[:, [0, 1, 3, 4], :2] > 0.01).any())
    require(not (pads[11191:] > 0).any())

    return dict(
        report=sha,
        blocks=len(groups),
        air=[air.start, air.stop],
        pad_min_N=pads[air].min(0).tolist(),
        min_up_N=forces[air, 3].min(),
        dp_z_Ns=abs(residual).max(0).tolist(),
        moving_light_steps=np.minimum(n, 10 * runs(hits[:, 2, :273].any((1, 2)))).tolist(),
        final_velocity=final["qvel"][1:4].tolist(),
        final_state_mm=(1000 * final["qpos"][np.r_[1:4, 26:29]]).tolist(),
        end=n,
        blocked=blocked,
        first_fixed=int(active[0]),
        overlap_steps=len(active),
        span_mm=6 + 1000 * near[active].sum(1).max(),
        drift_mm=1000 * np.linalg.norm(travel - travel[0], axis=1).max(),
        final_mm=(1000 * previous).tolist(),
        speed_m_s=float(speed[-1, 0]),
        depth_mm=1000 * depth,
        iterations=peak,
        touch_error_N=abs(predicted - sensors[:, :, 2:]).max(),
        fixed_light=[runs(hits[:, i, 273:].any((1, 2))).tolist() for i in range(5)],
        fixed_load=[runs(sensors[:, i, 4] > 0.01).tolist() for i in range(5)],
        deck_gaps=int(((forces[11191:, 1] + forces[11191:, 2]) <= 0).sum()),
        follower_min_N=forces[1890:, 4].min(),
        last=[
            dict(
                step=i,
                physical_N=forces[i].tolist(),
                full_N=sensors[i, :, 4].tolist(),
                nose_N=sensors[i, 2, 1:3].tolist(),
            )
            for i in range(n - 11, n)
        ],
    )


def owned_touch(pos, axis, center, half, body, owner):
    return touches(pos, axis, center, half) & (body[:, None, None] == owner)


def sealed(root, sha):
    require(digest(root / "report.json") == sha)
    report = json.loads((root / "report.json").read_text())

    def packet(file):
        path = root / file
        require(not path.is_symlink() and digest(path) == report["sha256"][file])
        with np.load(path, allow_pickle=False) as z:
            return dict(z)

    return report, packet


def strip_matrix():
    sha = "c1967b6a0daf47e56311783b41a4bd2fd42386a76b63f8df7c53e46db4c2ad3c"
    report, packet = sealed(OUT / "feed_strip/k03", sha)
    cases = ["", "A", "B", "C", "D", "Q", "AB", "BC", "CD", "DQ", "C", "C"]
    out = {}
    for i, lanes in enumerate(cases):
        dist = ([0.05] * 10 + [0.5, 1.1])[i]
        base = []
        for layout in range(2):
            key = f"{layout}_{i:02d}.npz"
            require(report["cases"][12 * layout + i] == [key, [lanes, dist], 500])
            d = packet(key)
            same(d["t"], np.arange(500) * DT, "clock")
            same(d["final_t"], 1, "end")
            require(
                not d["warnings"].any() and d["niter"].max() < d["iterations"] and not np.diff(d["ctrl"], axis=0).any()
            )
            site = d["sensor_objid"][30:].reshape(5, 5)
            owner = d["site_bodyid"][site]
            center = d["site_pos"][site]
            half = d["site_size"][site]
            ids = [d["geom_name"].tolist().index("fixed_" + lane) for lane in "ABCDQ"]
            bodies = d["geom_bodyid"][ids]
            require((owner[:, 2:] == bodies[:, None]).all() and (len(set(bodies)) == 5 if layout else not bodies.any()))
            raw = d["sensordata"][:, 30:].reshape(500, 5, 5)
            require(np.isfinite(raw).all() and raw.min() >= 0)
            predicted = np.zeros_like(raw)
            support = np.zeros((500, len(lanes)))
            mask = np.zeros((5, 5), bool)
            g = d["contact_geom"]
            count = 0
            for j, lane in enumerate(lanes):
                idx = "ABCDQ".index(lane)
                mask[idx, 2:] = dist < np.array([0.1, 0.86, 2])
                probe = d["geom_name"].tolist().index(f"probe_{j}")
                same(d["xpos"][0, d["geom_bodyid"][probe]], [6.916 + dist, 0, (idx - 2) * 0.38 + 0.0302], "probe")
                rows = (g == probe).any(1)
                count += int(rows.sum())
                require((g[rows] == ids[idx]).any(1).all())
                t = d["contact_step"][rows]
                frame = d["contact_frame"][rows].reshape(-1, 3, 3) * np.where(g[rows, 1] == probe, 1, -1)[:, None, None]
                f = d["contact_force"][rows, :3]
                np.add.at(support[:, j], t, (frame[:, :, 2] * f).sum(1))
                hit = owned_touch(
                    d["contact_pos"][rows], frame[:, 0], center, half, np.full(len(t), bodies[idx]), owner
                )
                np.add.at(predicted, t, hit * f[:, 0, None, None])
                require((support[np.flatnonzero(support[:, j] > 0)[0] :, j] > 0).all())
            require(count == len(g))
            same(predicted, raw, "touch")
            ref = [d[k] for k in ("qpos", "qvel", "ctrl", "final_qpos", "final_qvel")] + [
                center,
                half,
                d["geom_pos"][ids],
                d["geom_size"][ids],
                support,
            ]
            if layout:
                for a, b in zip(base, ref, strict=True):
                    same(a, b, "pair")
            else:
                base = ref
            bad = (raw * (~mask) > 0.01) | ((np.arange(500) >= 250)[:, None, None] & mask & (abs(raw - 1.7658) > 0.05))
            out[key] = dict(
                first=int(np.where(bad)[0][0]) if bad.any() else None,
                stray_N=raw[:, ~mask].max(),
                error_N=abs(raw[250:, mask] - 1.7658).max(initial=0),
                last_N=raw[-1, :, 4].tolist(),
                depth_mm=-1000 * d["contact_dist"].min(initial=0),
                actual_error_N=abs(support[250:] - 1.7658).max(initial=0),
            )
    return dict(report=sha, cases=out)


def silhouette(line):
    columns = np.flatnonzero(line.any(1))
    return bool(len(columns) and line[columns].all() and (np.diff(columns) == 1).all())


def stopping(pos, vel):
    # Input begins at the first integrated boundary after the alarm.
    mm = 1000 * (pos - pos[0])
    rate = 1000 * vel
    speed = np.linalg.norm(rate, axis=1)
    dist = np.linalg.norm(mm, axis=1)
    peak = int(dist.argmax())
    spread = np.maximum.accumulate(mm[::-1], axis=0) - np.minimum.accumulate(mm[::-1], axis=0)
    diag = np.linalg.norm(spread, axis=1)[::-1]
    stable = np.flatnonzero((diag <= 2) & (np.maximum.accumulate(speed[::-1])[::-1] <= 10))
    return dict(
        first_stable=int(stable[0]) if len(stable) and stable[0] <= len(mm) - 251 else None,
        tail_peak=speed[-251:].max(),
        tail_span=diag[-251],
        peak_mm=dist[peak],
        samples=[
            dict(offset=i, xyz_mm=(1000 * pos[i]).tolist(), delta_mm=mm[i].tolist(), v_mm_s=rate[i].tolist())
            for i in (0, 250, peak, len(mm) - 1)
        ],
    )


def isolated_pair(brake=False):
    sha = "b9d19015bc46265a5a52c721af599c742da5c16fb36518297930829a2c148165"
    if brake:
        base, old = sealed(OUT / "feed_pair/k04", sha)
        sha = "68421de0d7144a9498ad049775ed8b47962768c558f0a825d54805e2c3770e24"
        report, packet = sealed(OUT / "feed_pair/k05", sha)
        require(base["sha256"]["model.npz"] == report["sha256"]["model.npz"])
        n = 65247
        require(report["steps"] == n and report["error"] == [63997, "ValueError", "low deck load"])
        controls = []
    else:
        report, packet = sealed(OUT / "feed_pair/k04", sha)
        _, old = sealed(OUT / "feed_pair/k02", "9057dd5e3806162f873742efc53422fc6b9edd497a5504e626d8f1e8baffd2db")
        n = 64001
        require(report["steps"] == n and report["error"] == [n, "ValueError", "lost silhouette"])
    m = packet("model.npz")
    names = m["name_geom"]
    site = m["sensor_objid"][30:].reshape(5, 5)
    owner = m["site_bodyid"][site]
    require(len(set(owner[:, 4])) == 5 and (owner[:, 2:] == owner[:, 4:]).all())
    force = np.zeros((n, 2, 4))
    pads = np.zeros((n, 2, 2))
    nearest = np.full((n, 2), np.inf)
    enc = np.empty((n, 55))
    light = np.empty(((n + 9) // 10, 5, 444, 2), bool)
    q = np.empty((n + 1, 33))
    v = np.empty((n + 1, 31))
    speed = np.empty((n, 5))
    feed = np.empty(n)
    wrist = np.empty((n, 2, 3))
    delta = dict.fromkeys(("qpos", "qvel", "ctrl", "feed", "speed"), 0.0)
    max_depth = 0
    touch_error = 0
    counts = np.zeros(n, int)
    meter = []
    for a in range(0, n, 1000):
        b = min(a + 1000, n)
        d = packet(f"steps_{b:06d}.npz")
        if brake:
            controls.append(d["ctrl"])
            if a < 63000:
                file = f"steps_{b:06d}.npz"
                require(base["sha256"][file] == report["sha256"][file])
            if a == 63000:
                prior = old("steps_064000.npz")
                for key in prior:
                    limit = 997
                    if key in ("raw", "ranges", "sample_step"):
                        limit = 100
                    if key.startswith("contact_"):
                        limit = int((prior["contact_step"] < 63997).sum())
                    require(bits(prior[key][:limit], d[key][:limit]))
            if a == 64000:
                edge = d["ranges"][0, 1, :273]
        elif a < 36881:
            prior = old(f"steps_{min(b, 36881):06d}.npz")
            for key in delta:
                delta[key] = max(delta[key], abs(prior[key] - d[key][: len(prior[key])]).max())
        k = np.arange(a, b)
        require(abs(d["t"] - k * DT).max() < 1e-8 and not d["warnings"].any() and d["niter"].max() < m["iterations"])
        same(d["sample_step"], k[::10], "clock")
        require(((0 <= d["ranges"]) & (d["ranges"] <= 0.556)).all())
        light[k[::10] // 10] = d["ranges"] < 0.554
        for step, raw in zip(k[::10], d["raw"], strict=True):
            if step <= 4890 or 39020 <= step <= 49250:
                seen = raw >= 0
                require((seen[:2] == seen[0, 0]).all() and not seen[2:].any())
                spans = runs(seen[0, 0])
                require(len(spans) == 1 + int(step <= 4890))
                if step <= 4890:
                    require(spans[0, 1] <= 220 and spans[1, 0] - spans[0, 1] >= 280)
                elif step < 43870:
                    meter.append((step, (spans[0].mean() - 0.5 - 500) * 5))
        q[k], v[k], feed[k], enc[k] = d["qpos"], d["qvel"], d["feed"], d["sensordata"]
        for col, lane in enumerate("ABCDQ"):
            s = d["speed"][:, m["channels"] == lane]
            require((s == s[:, :1]).all())
            speed[k, col] = s[:, 0]
        g = d["contact_geom"]
        t = d["contact_step"]
        require(((t >= a) & (t < b)).all() and (np.isin(g, [160, 209]).sum(1) == 1).all())
        sign = np.where(np.isin(g[:, 1], [160, 209]), 1, -1)
        other = np.where(sign == 1, g[:, 0], g[:, 1])
        f = d["contact_force"]
        frame = d["contact_frame"].reshape(-1, 3, 3) * sign[:, None, None]
        z = (frame[:, :, 2] * f[:, :3]).sum(1)
        pred = np.zeros((b - a, 5, 5))
        for j, lane in enumerate("CB"):
            body = [2, 23][j]
            pos = d["xpos"][:, body]
            same(pos, q[k, 1 if not j else 26 : 4 if not j else 29], "parcel")
            wrist[k, j] = np.einsum("tji,tj->ti", rotations(d["xquat"][:, 20]), pos - d["xpos"][:, 20])
            rows = (g == [160, 209][j]).any(1)
            if j:
                np.add.at(counts, t[rows], 1)
            deck = rows & np.isin(
                other,
                [
                    i
                    for i, name in enumerate(names)
                    if name == "receive_" + lane or name.startswith("grade_" + lane + "_")
                ],
            )
            fixed = rows & (names[other] == "fixed_" + lane)
            pad = rows & np.isin(names[other], ["right_gripper_link1", "right_gripper_link2"])
            require(((other == 0) | deck | fixed | pad | ~rows).all())
            for idx, mask in enumerate((rows & (other == 0), deck, fixed, pad)):
                np.add.at(force[:, j, idx], t[mask], z[mask])
            for finger in range(2):
                sel = pad & (names[other] == f"right_gripper_link{finger + 1}")
                np.add.at(pads[:, j, finger], t[sel], f[sel, 0])
            for idx, mask in enumerate((deck, fixed)):
                if not mask.any():
                    continue
                point = d["contact_pos"][mask].copy()
                if not j:
                    positive = mask & (z > 0)
                    np.minimum.at(nearest[:, idx], t[positive], abs(d["contact_pos"][positive, 0] - [6.91, 6.916][idx]))
                if not idx:
                    point[:, 1] -= q[t[mask], 0]
                ray = owned_touch(
                    point,
                    frame[mask, 0],
                    m["site_pos"][site],
                    m["site_size"][site],
                    m["geom_bodyid"][other[mask]],
                    owner,
                )
                np.add.at(pred, t[mask] - a, ray * f[mask, 0, None, None])
        touch_error = max(touch_error, abs(pred.reshape(b - a, 25) - enc[k, 30:]).max())
        max_depth = max(max_depth, -d["contact_dist"].min())
    final = packet("final.npz")
    q[n], v[n] = final["qpos"], final["qvel"]
    require(abs(final["t"] - n * DT) < 1e-8)
    same(np.diff(q[:, np.r_[1:4, 26:29]], axis=0), DT * v[1:, np.r_[1:4, 25:28]], "position")
    residual = 0.18 * (np.diff(v[:, [3, 27]], axis=0) + 9.81 * DT) - force.sum(2) * DT
    readings = enc[:, 30:].reshape(n, 5, 5)
    require(not speed[:, [0, 3, 4]].any() and not speed[:58810, 1].any() and not speed[39010:, 2].any())
    moving = np.flatnonzero(abs(enc[:, 1]) > 0.002)
    require(not (readings[46250:49251, :, :2] > 0.01).any() and not light[4625:4926, :, :273].any())
    require(not feed[46250:].any() and not speed[46250:49251].any())
    require((abs(enc[46250:49251, 2:30:2]) < 0.015).all() and (abs(enc[46250:49251, 3:30:2]) < 0.025).all())
    require((abs(enc[49126:, 0] - 0.6) <= 0.001).all() and (abs(enc[49126:, 1]) <= 0.002).all())
    require((readings[39010:, 2, 3:] >= 1).all() and (readings[39010:, 2, 2] <= 0.01).all())
    stock = []
    for h in light[3876:, 2, 273:]:
        cols = np.flatnonzero(h.any(1))
        require(silhouette(h) and 9 <= len(cols) <= 18)
        stock.append((cols.mean() + 1) * 5)
    require(np.max(abs(np.array(stock) - 500)) <= 20 and np.ptp(stock[:26]) <= 2)
    for i in range(3901, len(light)):
        require(not blocked_fixed(readings[i * 10], light[i], "B" if i * 10 >= 49251 else None, ("C",)))
    overlap = np.flatnonzero((force[:, 0, 1:3] > 0).all(1))
    out = dict(
        report=sha,
        prefix=delta,
        dp_z_Ns=abs(residual).max(0).tolist(),
        touch_error_N=touch_error,
        depth_mm=max_depth * 1000,
        old_step_full_N=readings[36880, :, 4].tolist(),
        overlap=[int(overlap[0]), int(overlap[-1]), len(overlap)],
        span_mm=6 + 1000 * nearest[overlap].sum(1).max(),
        rack_motion=moving[[0, -1]].tolist(),
        stock_center_mm=[min(stock), max(stock)],
        stock_min_N=force[39010:, 0, 2].min(),
        stable_speed_mm_s=1000 * np.linalg.norm(v[38760:39011, 1:4], axis=1).max(),
        meter_x_mm=1000 * q[43870, 26],
        final_mm=(1000 * q[-1, np.r_[1:4, 26:29]]).tolist(),
        final_v_mm_s=(1000 * v[-1, np.r_[0:4, 25:28]]).tolist(),
        last_speed=speed[-1].tolist(),
        last_load=force[-1].tolist(),
        last_touch=readings[-1].tolist(),
    )
    for j, (lane, start, send) in enumerate((("C", 4891, 14450), ("B", 49251, 58810))):
        w = wrist[start + 3250 : start + 5550, j]
        air = slice(int(np.flatnonzero(force[:, j, 0] > 0)[-1] + 1), int(np.flatnonzero(force[:, j, 1] > 0)[0]))
        out[lane] = dict(
            air=[air.start, air.stop],
            drift_mm=1000 * np.linalg.norm(w - w[0], axis=1).max(),
            pad_min=pads[air, j].min(0).tolist(),
            min_up=force[air, j, 3].min(),
            gaps=int((force[start + 6300 :, j, 1:3].sum(1) <= 0).sum()),
            invalid_line=[i * 10 for i in range(send // 10, [3902, 6401][j]) if not silhouette(light[i, 2 - j])],
        )
    if brake:
        out.pop("prefix")
        u = np.maximum(0, 1 - np.arange(1, 1251) / 250)
        same(speed[63997:, 1], speed[63996, 1] * u**3 * (10 - 15 * u + 6 * u * u), "braking")
        require(not np.diff(np.concatenate(controls)[63996:], axis=0).any())
        require((abs(enc[63996:, 2:30:2]) < 0.015).all() and (abs(enc[63996:, 3:30:2]) < 0.025).all())
        low = np.flatnonzero((readings[:, 1, 0] + readings[:, 1, 3] < 0.10) & (np.arange(n) >= 58811))
        measured = {i * 10: silhouette(light[i, 1]) for i in range(6400, len(light))}
        require(measured == {e["k"]: e["matched"] for e in report["events"] if "matched" in e})
        require(low.tolist() == [e["k"] for e in report["events"] if "alarm" in e])
        out.update(
            low=low.tolist(),
            mismatch=[i for i, vv in measured.items() if not vv],
            travel_mm=speed[63997:, 1].sum() * 2,
            zero=int(np.flatnonzero(speed[:, 1])[-1] + 1),
            peak_decel=-np.diff(speed[63996:, 1]).min() / DT,
            min_support_N=[force[63997:, 0, 2].min(), force[63997:, 1, 1].min()],
            other_force_N=abs(force[63997:][:, 0, [0, 1, 3]]).max() + abs(force[63997:][:, 1, [0, 2, 3]]).max(),
            rack_error_mm=1000 * abs(enc[63996:, 0] - 0.6).max(),
            rack_speed_mm_s=1000 * abs(enc[63996:, 1]).max(),
            stopping=[stopping(q[63997:, i : i + 3], v[63997:, j : j + 3]) for i, j in ((1, 1), (26, 25))],
        )
    else:
        edge = d["ranges"][0, 1, :273]
    line = m["grid"][1, :273].copy()
    line[:, :, 1] += enc[64000, 0]
    rot = rotations(q[64000:64001, 29:33])[0]
    origin = (line - q[64000, 26:29]) @ rot
    direction = rot[1]
    bounds = np.stack([(-0.03 - origin) / direction, (0.03 - origin) / direction])
    lo = bounds.min(0).max(-1)
    hi = bounds.max(0).min(-1)
    distance = np.where((lo <= hi) & (hi >= 0), lo, 0.555)
    out["ray_error_mm"] = 1000 * abs(distance - edge).max()
    out["edge_mm"] = (1000 * distance[63:66]).tolist()
    out["edge_x_mm"] = 1000 * line[65, 0, 0]
    out["edge_local_excess_mm"] = (1000 * (abs(origin[65] + 0.275 * direction).max(1) - 0.03)).tolist()
    gaps = np.flatnonzero(force[55551:, 1, 1:3].sum(1) <= 0) + 55551
    out["meter_brake"] = int(next(k for k, x in meter if x >= -720))
    out["meter_last_mm"] = meter[-1][1]
    out["B_end"] = [
        dict(step=i, contacts=int(counts[i]), vz_mm_s=1000 * v[i, 27], touch_N=readings[i, 1, 0])
        for i in range(63990, 64001)
    ]
    out["B_gap"] = [
        dict(
            step=int(i),
            x_mm=1000 * q[i, 26],
            vz_mm_s=1000 * v[i, 27],
            load_N=force[i, 1].tolist(),
            deck_N=readings[i, 1, 0],
        )
        for i in gaps
    ]
    out["seam"] = [
        dict(
            step=i,
            load_N=force[i, 0].tolist(),
            touch=readings[i, 2].tolist(),
            light=[bool(light[i // 10, 2, :273].any()), bool(light[i // 10, 2, 273:].any())],
        )
        for i in (36880, 37050, 37060, 39010)
    ]
    out["locked_start"] = int(np.flatnonzero((abs(enc[:, 0] - 0.6) > 0.001) | (abs(enc[:, 1]) > 0.002))[-1] + 1)
    out["meter_span"] = (runs(feed[39020:43870] > 0) + 39020).tolist()
    out["rack_position_motion"] = runs(abs(np.diff(q[:, 0])) > DT * 0.002).tolist()
    out["B_min_sampled_N"] = readings[58810::10, 1, 0].min()
    out["C_light_first_fixed"] = int(np.flatnonzero(light[:, 2, 273:].any((1, 2)))[0] * 10)
    out["C_light_last_deck"] = int(np.flatnonzero(light[:, 2, :273].any((1, 2)))[-1] * 10)
    out["C_stopped"] = int(np.flatnonzero(speed[:, 2])[-1] + 1)
    return out


def printed_quad(points, sheets):
    """Return paper indices containing all four measured corners in local metres."""
    require(points.shape == (4, 3) and np.isfinite(points).all())
    found = []
    for idx, sheet in enumerate(sheets):
        axes = np.stack((sheet[1] - sheet[0], sheet[3] - sheet[0])) / 0.028
        same(axes @ axes.T, np.eye(2), "paper axes")
        uv = (points - sheet[0]) @ axes.T
        edges = np.roll(uv, -1, axis=0) - uv
        bend = np.linalg.det(np.stack((edges, np.roll(edges, -1, axis=0)), axis=1))
        if not ((bend > 0).all() or (bend < 0).all()):
            continue
        offset = points - sheet[0] - uv @ axes
        if uv.min() >= 0 and uv.max() <= 0.028 and np.linalg.norm(offset, axis=1).max() <= 0.001:
            found.append(idx)
    return found


def coverage_check(pose, axis, depth, codes, box=None):
    h, w = depth.shape
    focal = h / 2 / np.tan(np.deg2rad(5.75))
    z = 1.4 - pose["height"]
    half = np.array([pose["length"], pose["width"]]) / 2
    theta = np.deg2rad(pose["yaw"])
    c, s = np.cos(theta), np.sin(theta)
    rot = np.array([[c, s], [-s, c]])
    center = np.array([pose["x"], pose["y"] - axis])
    origin = np.array([w, h]) / 2 - 0.5

    def local(pixels):
        return ((pixels - origin) * [z / focal, -z / focal] - center) @ rot.T

    guard = 0.003 + 2 * np.linalg.norm(half + 0.001) * np.sin(np.deg2rad(0.5))
    size = abs(center) + (half + guard) @ abs(rot)
    margin = (origin + 0.5 - size * focal / (z - 0.002)).min() - 2
    corners = center + np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * half @ rot
    poly = origin + corners * [focal / z, -focal / z]

    edge_mm = []
    outside = []

    def bad_pixels(vertices, pad):
        low = np.maximum(0, np.floor(vertices.min(0) - pad)).astype(int)
        high = np.minimum([w, h], np.ceil(vertices.max(0) + pad) + 1).astype(int)
        y, x = np.mgrid[low[1] : high[1], low[0] : high[0]]
        mask = np.ones_like(x, bool)
        for a, b in zip(vertices, np.roll(vertices, -1, axis=0), strict=True):
            dx, dy = b - a
            side = dx * (vertices[:, 1].mean() - a[1]) - dy * (vertices[:, 0].mean() - a[0])
            mask &= np.sign(side) * (dx * (y - a[1]) - dy * (x - a[0])) >= -pad * np.hypot(dx, dy)
        require(mask.any())
        invalid = mask & (abs(depth[y, x] - z) > 0.002)
        if pad == 0 and invalid.any():
            pixels = np.column_stack((x[invalid], y[invalid]))
            clearance = (half - abs(local(pixels))).min(1) * 1000
            edge_mm.extend([clearance.min(), clearance.max()])
            if box is not None:
                xyz, rotation = box
                world = (pixels - origin) * [(1.37 - xyz[2]) / focal, (xyz[2] - 1.37) / focal] + [0, axis]
                offset = np.column_stack((world - xyz[:2], np.full(len(world), 0.03))) @ rotation
                outside.append(int((abs(offset[:, np.abs(rotation[2]) < 0.5]) > 0.03).any(1).sum()))
        return int(invalid.sum())

    bad = bad_pixels(poly, 0) if margin >= 0 else None
    local_ok = []
    for code in codes:
        points = np.asarray(code["corners"], float)
        local_ok.append(
            bool(
                (half - abs(local(points))).min() >= 0.002
                and (points >= 2).all()
                and (points < [w - 2, h - 2]).all()
                and bad_pixels(points, 2) == 0
            )
        )
    return dict(
        margin_px=float(margin),
        bad_pixels=bad,
        bad_inset_mm=edge_mm,
        outside_box=outside,
        visible=bad == 0,
        support=local_ok,
    )


PAPER_SEALS = [
    "f942a2ba6de7e5967bdc29d81b04e3efe85cc18f9b2539d18efd13439625c55a",
    "15386ee16c5aed40c6ba876f589c344e630eb350d9670c13b6ac6909daf31bed",
    "cdd181de9f1e6cc6e99b8ef5274b5772cd8c176a6db1611ae31c5b50f5e96d01",
    "65289687d3801c68337c366bb0a65ad4b7709ee20738284ffe9b6b3ba82e7d5f",
    "75f9275b55541fcd8915b4d77dde1d588a41dd1095b42bc542d427d5f2fe525c",
    "281e90a7d8d4821e73758f1ddc400b8412c29bdcdc1837ba95380535ffff273b",
    "62b8980c3f28cf8a0dce8071fd836dad63ecbb057313be422655d821f7156f31",
    "36e886b93197dc028deb699f7a8916507b3828a9a25133324ee78376f30cec76",
]


def paper_review():
    public_root = Path("evaluation/out/p02_public")
    index = public_root / "index.json"
    archive = Path("perception/out/paper_pair")
    pred = archive / "p02/predictions.jsonl"
    source = Path("perception/paper_pair_scores.json")
    require(digest(index) == "c1310ab71bddf88ed2ef9544f014e641a60a2a3f6d62ebf6669f593d3db16b86")
    require(digest(pred) == "896ff3c559fdbe70161b9dd98410a54ebd5766dbbdbece7cc83d2d5d6ceaf31e")
    require(digest(source) == "e10914d2544b0396a68072dc641797653617eb9dcf68654c36c386cc8a854fa0")
    rows = json.loads(index.read_text())
    estimates = [json.loads(line) for line in pred.read_text().splitlines()]
    original = json.loads(source.read_text())
    require(len(estimates) == len(rows) == len(original) == 8)
    results = {}
    for row, est in zip(rows, estimates, strict=True):
        hashes = [frame["sha256"] for frame in row["frames"]]
        require(est["frames"] == hashes and len(est["scans"]) == 2)
        i = [x["wide"]["sha256"] for x in original].index(hashes[0])
        require(i not in results)
        base = archive / "p01" / f"{i:02d}"
        require(digest(base / "sealed.json") == PAPER_SEALS[i])
        truth = json.loads((base / "sealed.json").read_text())
        require(digest(base / "prediction.json") == original[i]["prediction"])
        header = json.loads((base / "prediction.json").read_text())
        require(header["receipt"] == row["receipt"] and header["step"] == row["step"])
        require(truth["trace"] == original[i]["trace"] and truth["predicted"] == original[i]["prediction"])
        require(row["step"] + 1 == truth["trace"]["steps"] and row["receipt"]["status"] == "stopped")
        rotation = np.array(truth["rotation"]).reshape(3, 3)
        xyz = np.array(truth["center"])
        sheets = np.array(truth["vertices"])
        labels = ["SA18572643", "SA28371564"]
        expected = [label for j, label in enumerate(labels) if (i % 4) & (1 << j)]
        request = est["request"]
        pose = request["pose"]
        require(request["wide"]["geometry_step"] == row["step"] and request["wide"]["matched"])
        yaw = np.degrees(np.arctan2(rotation[1, 0], rotation[0, 0]))
        errors = [
            1000 * np.linalg.norm([pose["x"] - xyz[0], pose["y"] - xyz[1]]),
            abs(1000 * (pose["height"] - xyz[2]) - 30),
            abs(1000 * pose["length"] - 60),
            abs(1000 * pose["width"] - 60),
            abs((pose["yaw"] - yaw + 45) % 90 - 45),
        ]
        scans = []
        for shot, frame in enumerate(row["frames"], 1):
            h = 1000 if shot == 3 else 800
            file = public_root / (frame["sha256"] + ".npz")
            require(digest(file) == frame["sha256"] == digest(base / f"{h}_{shot}.npz"))
            require(frame["shot"] == shot and abs(frame["t"] - (row["step"] + 1) * DT) < 1e-8)
            with np.load(file, allow_pickle=False) as z:
                require(set(z.files) == {"depth", "rgb", "focal"} and z["rgb"].shape == (h, h * 8 // 5, 3))
                depth = z["depth"]
                focal = float(z["focal"])
            require(depth.shape == (h, h * 8 // 5) and np.isfinite(depth).all() and (depth > 0).all())
            require(
                focal == frame["focal"] and abs(focal - h / 2 / np.tan(np.deg2rad(22.5 if shot == 1 else 5.75))) < 1e-6
            )
            if shot == 1:
                require(frame["camera"] == "feed_top" and not request["wide"]["read"]["codes"])
                continue
            require(request["lens"] == frame["camera"])
            axis = {"scan_0_0": 0, "scan_0_1": -0.18, "scan_0_2": 0.18}[frame["camera"]]
            scan = est["scans"][shot - 2]
            read = scan["read"]
            codes = read["codes"]
            check = coverage_check(pose, axis, depth, codes, (xyz, rotation))
            cov = scan["coverage"]
            require(abs(check["margin_px"] - cov["margin_px"]) < 1e-7 and cov["covered"] == (check["margin_px"] >= 0))
            require(check["visible"] == cov["visible"] and check["support"] == cov["support"])
            corners = []
            for code in codes:
                uv = np.array(code["corners"])
                require(
                    uv.shape == (4, 2)
                    and np.issubdtype(uv.dtype, np.integer)
                    and (uv >= 0).all()
                    and (uv < [depth.shape[1], h]).all()
                )
                d = depth[uv[:, 1], uv[:, 0]].astype(float)
                xy = (uv - (np.array(depth.shape[::-1]) - 1) / 2) * d[:, None] / focal * [1, -1] + [0, axis]
                local = (np.column_stack((xy, 1.4 - d)) - xyz) @ rotation
                matches = printed_quad(local, sheets)
                corners.append(
                    dict(
                        text=code["text"],
                        papers=matches,
                        correct=code["text"] in expected and matches == [labels.index(code["text"])],
                    )
                )
            texts = sorted(c["text"] for c in codes)
            complete = (
                texts == read["texts"] == expected
                and not read["errors"]
                and read["status"] == ["none", "ok", "conflict"][len(expected)]
            )
            correct = complete and all(c["correct"] for c in corners)
            assoc = cov["associated"]
            eligible = (
                check["visible"]
                and check["support"] == [True]
                and read["status"] == "ok"
                and not read["errors"]
                and texts == read["texts"]
            )
            require(assoc == (texts if eligible else []))
            scans.append(
                dict(
                    height=h,
                    **check,
                    corners=corners,
                    errors=read["errors"],
                    missing=sorted(set(expected) - set(texts)),
                    complete=complete,
                    associated=assoc,
                    wrong=bool(assoc and (not correct or len(expected) != 1 or assoc != expected)),
                    passed=bool(
                        max(errors[:4]) <= 2
                        and errors[4] <= 1
                        and correct
                        and assoc == (expected if len(expected) == 1 else [])
                    ),
                )
            )
        results[i] = dict(expected=expected, pose_errors=errors, scans=scans)
    return dict(index=digest(index), predictions=digest(pred), cases=[results[i] for i in range(8)])


HOLD_REPORTS = {
    "h06/normal": "1bee471014a12b9df8f550316bbee4cfcec2367de3a72c474014aad66f1773e9",
    "h07/normal": "16075e6f82c6599adde3c1d8b7e654822a559f8f69544a4665f27d011cd24ff0",
    "h07/late": "e78615c6570c3b4e37a0c2a41ed54055e21a15f29a79f94e1c092bed0bd3248c",
    "h07/brake": "9b4b3cf7ee000d524e78d175eac64886b88d3a6d24b859ea51de1160f731714f",
}


def instruments(raw, model):
    """Reconstruct the public measurement in the right base from encoder rotations."""
    fixed = rotations(model["body_quat"][13:])
    same(model["jnt_axis"][-9:-2], np.tile([0, 0, 1], (7, 1)), "hinges")
    vertical = np.tile(fixed[0, 2], (len(raw), 1))
    for base, angle in zip(fixed[1:8], raw[:, -7:].T, strict=True):
        x, y, z = (vertical @ base).T
        c, s = np.cos(angle), np.sin(angle)
        vertical = np.column_stack((x * c + y * s, y * c - x * s, z))
    axes = np.stack([vertical, vertical @ fixed[8], vertical @ fixed[9]], 1)
    sensors = raw[:, 3:21].reshape(-1, 3, 6)
    inertia = sensors[:, :, 3:] * model["body_mass"][-3:, None]
    wrist = (vertical * sensors[:, 0, :3]).sum(1) - (axes * inertia).sum((1, 2))
    pads = sensors[:, 1:, :3] - inertia[:, 1:]
    rates = abs(raw[:, 21:39].reshape(-1, 2, 9))
    return np.column_stack(
        (
            np.arange(len(raw)),
            raw[:, 2],
            wrist,
            -pads[:, :, 2],
            (axes[:, 1:] * pads).sum((1, 2)),
            rates[:, :, :7].max((1, 2)),
            rates[:, :, 7:].max((1, 2)),
        )
    )


def hold_windows(samples, weight, strict):
    """Each row is delivered at the decision tick. Never bridge a stale packet."""
    tick, deck, wrist, a, b, pads, arm, slide = samples.T
    fresh = tick == np.arange(len(samples)) - 1
    tol = 0.05 * weight
    quiet = (arm <= 0.01) & (slide <= 0.0005) & (abs(deck + wrist - weight) <= tol) & (abs(wrist - pads) <= tol)
    valid = fresh & quiet & (a > 0) & (b > 0) & (deck <= 1.05 * weight) & (deck >= 0.2 * weight) & (wrist >= -tol)
    release = valid & (deck >= 0.95 * weight) & (abs(wrist) <= tol)
    if strict:
        valid &= (wrist >= 0) & (pads >= 0)
        release &= (pads >= 0) & (pads <= tol)

    def window(x):
        return np.lib.stride_tricks.sliding_window_view(x, 51)

    stable = np.ptp(window(deck), axis=1) <= tol

    def full(x):
        return np.r_[np.zeros(50, bool), stable & window(x).all(1)]

    return (
        full(valid),
        full(release),
        full(valid & (deck < 0.95 * weight) & (wrist > tol) & (pads > tol)),
        np.r_[np.zeros(50, bool), stable] & quiet & fresh & (a > 0) & (b > 0) & (wrist > 0) & (deck >= -tol),
    )


def hold_case(name, previous):
    folder = OUT / "nero_handover" / name
    require(digest(folder / "report.json") == HOLD_REPORTS[name])
    report = json.loads((folder / "report.json").read_text())

    def read(file):
        path = folder / file
        require(digest(path) == report["sha256"][file])
        with np.load(path, allow_pickle=False) as z:
            return dict(z)

    model = read("model.npz")
    rows = read("commands.npz")["command"]
    d = read("trace.npz")
    n = len(d["t"])
    step = np.arange(n)
    q = np.vstack([d["qpos"], d["final_qpos"]])
    v = np.vstack([d["qvel"], d["final_qvel"]])
    same(d["integration"][:, :50], np.column_stack((DT * np.arange(n + 1), q, v)), "boundaries")
    same(d["t"], DT * step, "clock")
    same(d["final_t"], DT * n, "end")
    same(d["sensordata"][:, 21:], np.column_stack((v[:-1, 6:], q[:-1, 16:23])), "encoders")
    p = instruments(d["sensordata"], model)
    same(p, d["packet"], "instrument")
    delivered = np.vstack([np.full(8, np.nan), p[:-1]])
    if name == "h07/late":
        delivered[15150:15170] = p[15148]
    if "delivered" in d:
        same(d["delivered"][1:], delivered[1:], "delivery")
        same(d["emergency"], (step == 14500) & (name == "h07/brake"), "emergency")
    w = p[148:199, 1].mean()
    require(w > 0 and np.ptp(p[148:199, 1]) <= 0.05 * w)
    strict = name.startswith("h07")
    preload, release, adjust, rest = hold_windows(delivered, w, strict)

    def first(mask):
        at = np.flatnonzero(mask)
        return int(at[0]) if len(at) else None

    start = first(preload & (step >= 15150))
    trim = np.zeros(n)
    if name == "h07/brake":
        lock = 14500
        start = None
        index = np.minimum(step, lock - 1)
        opening = None
    else:
        opening = start + 450
        _, deck, wrist, a, b, pads, _, _ = delivered.T
        invalid = (
            (abs(deck + wrist - w) > 0.05 * w)
            | (abs(wrist - pads) > 0.05 * w)
            | (np.minimum(wrist, pads) < 0)
            | (deck > 1.05 * w)
        )
        invalid |= (a <= 0) | (b <= 0) | (deck < 0.2 * w)
        lock = first((step > start) & invalid) if strict else opening + 999
        index = np.where(step < 15150, step, np.clip(15150 + step - start, 15149, 15599))
        if strict:
            err = np.minimum(np.minimum(w - deck, wrist), pads) / w - 0.04
            trim = np.minimum(
                0.0018,
                np.cumsum(np.where(adjust & (step >= opening) & (step < lock), np.minimum(3e-6, 30e-6 * err), 0)),
            )
        require(not release[opening : lock + 1].any())
    same(d["index"], index, "plan")
    direction = rows[15599, 8:15] - rows[15149, 8:15]
    cmd = rows[index].copy()
    cmd[:, 8:15] += trim[:, None] * direction / abs(direction).max()
    same(d["ctrl"], cmd, "commands")
    same(d["gate"][:, 5], step >= lock, "lock")
    same(d["gate"][:, 6], step >= (n if start is None else start), "preload")
    if strict:
        same(d["trim"][:, 1], trim, "trim")
    require(not d["gate"][:, 7:].any() and n - lock == 2501)
    rest[: lock + int(not strict)] = False
    streak = step - np.maximum.accumulate(np.where(rest, -1, step))
    same(d["gate"][:, 3], streak, "rest")
    x = d["xpos"]
    r = rotations(d["xquat"].reshape(-1, 4)).reshape(n, 7, 3, 3)
    same(x[:, 0], q[:-1, :3], "box")
    same(d["xquat"][:, 0], q[:-1, 3:7], "pose")
    _, t, other, f, _, push, lift, valid, bad = grasp(d, r, range(4), False)
    require(np.all(valid | (other == 3)))
    deck = np.bincount(t, weights=f[:, 2] * (other == 3), minlength=n)
    right = lift[:, 2:].sum(1)
    support = deck + lift.sum(1)
    residual = 0.18 * (np.diff(v[:, 2]) / DT + 9.81) - support
    errors = abs(np.column_stack((deck, right, push[:, 2:], right)) - p[:, 1:6]).max(0)
    require(errors.max() < 1e-6)
    motion = {}
    for i, body in enumerate((1, 4)):
        both = push[:, 2 * i : 2 * i + 2] > 0
        a = max(first(col) for col in both.T)
        b = min(np.flatnonzero(col)[-1] for col in both.T) + 1
        c = runs(both.all(1))[-1, 0]
        for label, k in (("full", a), ("continuous", c)):
            local = np.einsum("tnji,tnj->tni", r[k:b, body : body + 3], x[k:b, 0, None] - x[k:b, body : body + 3])
            travel = np.linalg.norm(local - local[0], axis=2)
            motion[f"{i}_{label}"] = dict(
                first_mm=[int(k + np.argmax(col > 0.001)) if col.max() > 0.001 else None for col in travel.T],
                window=[int(k), int(b)],
                missing=int((~both[k:b].all(1)).sum()),
                **relative_motion(x[k:b], r[k:b], range(body, body + 3)),
            )

    def drift(k):
        mm = 1000 * np.linalg.norm(q[k:, :3] - q[k, :3], axis=1)
        deg = 2 * np.degrees(np.arccos(np.clip(abs(q[k:, 3:7] @ q[k, 3:7]), 0, 1)))
        speed = 1000 * np.linalg.norm(v[k:, :3], axis=1)
        return dict(
            mm=mm.max(),
            deg=deg.max(),
            speed_mm_s=[speed[0], speed.max(), speed[-1]],
            first_mm=first((step >= k) & (1000 * np.linalg.norm(q[:-1, :3] - q[k, :3], axis=1) > 1)),
            first_deg=first((step >= k) & (abs(q[:-1, 3:7] @ q[k, 3:7]) < np.cos(np.deg2rad(0.5)))),
        )

    diff = {}
    if previous:
        for key in ["integration", "ctrl", "packet", "contact_force", "contact_geom", "contact_step"]:
            old = previous[key]
            new = d[key]
            m = min(len(old), len(new))
            diff[key] = first((old[:m] != new[:m]).reshape(m, -1).any(1))
    touch = first((step >= 13050) & (deck > 0))
    air = int(np.flatnonzero(np.bincount(t[(other == 3) & (t < 13050)]))[-1] + 1)
    gaps = (step >= touch) & (deck <= 0)
    rails = q[:, [14, 15, 23, 24]] * [1, -1, 1, -1]
    peak = int(lock + np.argmax(deck[lock:])) if not opening else int(opening + np.argmax(deck[opening:lock]))
    event = touch if not opening else peak
    count = np.bincount(t[other == 3], minlength=n)
    samples = np.column_stack(
        (
            step,
            deck,
            right,
            count,
            1000 * v[:-1, 2],
            1000 * np.linalg.norm(v[:-1, :3], axis=1),
            1000 * (x[:, 0, 2] - abs(r[:, 0, 2]) @ [0.03, 0.05, 0.04]),
        )
    )
    out = dict(
        report=HOLD_REPORTS[name],
        event=samples[event - 2 : event + 4].tolist(),
        locked_rail_min_mm=(1000 * rails[lock:, 2:].min(0)).tolist(),
        max_open_mm=1000 * rails.max(),
        peak_drive_N=abs(d["actuator_force"][:, 7::8]).max(0).tolist(),
        takeoff=air,
        deck_missing=int(gaps.sum()),
        missing_right_N=right[gaps].min() if gaps.any() else None,
        candidate_motion=drift(first(streak >= 501)),
        terminal_error_deg=np.degrees(np.arccos(-rotations(q[-1:, 3:7])[0, 2, 2])),
        n=n,
        weight=w,
        start=start,
        opening=opening,
        lock=lock,
        first_trim=first(trim > 0),
        trim_rad=trim.max(),
        stale=(runs(delivered[1:, 0] != step[:-1]) + 1).tolist(),
        first_candidate=first(streak >= 501),
        rest=int(streak[-1]),
        locked=drift(lock),
        tail=drift(n - 501),
        contact_error_N=errors.tolist(),
        balance_error_N=abs(residual).max(),
        finger_violations=bad,
        vertical_min_N=support[air:].min(),
        air_gap_first_mm=samples[air, 6],
        locked_gap_mm=samples[lock, 6],
        last_v_mm_s=(1000 * v[-1, :3]).tolist(),
        locked_turn_deg_s=np.degrees(np.linalg.norm(v[[lock, -1], 3:6], axis=1)).tolist(),
        candidate_intervals=runs(streak >= 501).tolist(),
        deck_count_after_lock=np.unique(count[lock:]).tolist(),
        contact_changes=samples[lock:][np.r_[True, np.diff(count[lock:]) != 0]].tolist(),
        transfer=(
            runs((push > 0).all(1) & (lift[:, :2].sum(1) > 0) & (right > 0) & (abs(support - w) <= 0.05 * w))
        ).tolist(),
        deck_first_last=(runs(deck[13050:] > 0)[[0, -1]] + 13050).tolist(),
        right_min_N=push[lock:, 2:].min(0).tolist(),
        motion=motion,
        diff_rows=diff,
        limits_mm=(1000 * q[:, [14, 15, 23, 24]] * [1, -1, 1, -1]).min(0).tolist(),
        warnings=int(d["warnings"].max()),
        penetration_mm=-1000 * d["contact_dist"].min(),
        tail_min_max_N=np.stack([p[-501:, 1:3].min(0), p[-501:, 1:3].max(0)]).tolist(),
        lock_N=p[lock - 2 : lock + 2, :3].tolist(),
        post_release_windows=runs(release & (step >= lock)).tolist(),
    )
    if opening:
        sl = slice(opening, lock)
        out.update(
            best_floor_N=np.lib.stride_tricks.sliding_window_view(deck[sl], 51).min(1).max(),
            last_unload_included_N=np.lib.stride_tricks.sliding_window_view(deck[opening - 1 : lock], 51).min(1).max(),
            including_unload_N=np.lib.stride_tricks.sliding_window_view(deck[opening - 51 : lock], 51).min(1).max(),
            pre_peak_N=deck[peak - 51 : peak].tolist()[::10],
            wait_ctrl_mrad=1000 * np.ptp(cmd[sl, 8:15], axis=0).max(),
            pre_peak_arm_mrad=1000 * np.ptp(q[peak - 51 : peak, 16:23], axis=0).max(),
            arm_range_mrad=1000 * np.ptp(q[sl, 16:23], axis=0).max(),
            negative_wrist=(runs(right[opening:] < 0) + opening).tolist(),
        )
    return out, {
        key: d[key] for key in ("integration", "ctrl", "packet", "contact_force", "contact_geom", "contact_step")
    }


def holds():
    prior = None
    output = {}
    for name in HOLD_REPORTS:
        output[name], data = hold_case(name, prior)
        if name.endswith("normal"):
            prior = data
        del data
    return output


def inside_quad(points, quad):
    edge = np.roll(quad, -1, axis=0) - quad
    normal = edge[:, ::-1] * [-1.0, 1.0]
    normal /= np.linalg.norm(normal, axis=1)[:, None]
    normal *= np.sign(((quad.mean(0) - quad) * normal).sum(1))[:, None]
    return (points @ normal.T - (quad * normal).sum(1)).min(axis=-1)


def offset_face(depth, eye, f, pose, center, rotation, sheets, read):
    origin = (np.array(depth.shape[::-1]) - 1) / 2
    d = 1.4 - pose["height"]
    half = np.array([pose["length"], pose["width"]]) / 2
    theta = np.deg2rad(pose["yaw"])
    turn = np.array([[np.cos(theta), np.sin(theta)], [-np.sin(theta), np.cos(theta)]])
    corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
    outer = half + 0.0035 + 2 * np.linalg.norm(half + 0.001) * np.sin(np.deg2rad(0.5))
    offset = np.array([pose["x"], pose["y"]]) - eye
    far = offset + corners * outer @ turn
    margin = (origin - 2 - abs(far) * f * 1.001 / (d - 0.0025)).min()
    guard = np.linalg.norm(far, axis=1).max() * (1.001 * d / (d - 0.0025) - 1) + np.sqrt(0.5) * d / f
    hull = origin + (offset + corners * (outer + guard) @ turn) * [f / d, -f / d]
    require(margin >= 0 and (hull > 0).all() and (hull < origin * 2).all())
    x, y = np.floor(hull.min(0)).astype(int)
    a, b = np.ceil(hull.max(0)).astype(int)
    yy, xx = np.mgrid[y : b + 1, x : a + 1]
    uv = np.column_stack((xx.ravel(), yy.ravel()))
    z = depth[yy, xx].ravel()
    bounds = inside_quad(uv, hull)
    layer = (bounds >= 0) & (abs(z - d) <= 0.002)
    # Project the physical top and compare its native pixel centres with the measured surface.
    plane = rotation[:2, abs(rotation[2]) < 0.5]
    top = origin + (center[:2] - eye + corners * 0.03 @ plane.T) * [f, -f] / (1.37 - center[2])
    physical = inside_quad(uv, top) >= 0
    axes = plane * np.array([[1], [-1]])
    measured = uv[layer] @ axes
    face = np.where(corners > 0, measured.max(0), measured.min(0)) @ axes.T
    unknown = np.sqrt(0.5) - inside_quad(hull, face).min()
    missing = int((physical & ~layer).sum())
    gaps = int(((inside_quad(uv, face) >= -1e-7) & ~layer).sum())
    radius = 0.0091875 * 0.999 * f / (d + 0.0025)
    full = not (missing or gaps or (z[bounds >= 0] < d - 0.002).any() or bounds[layer].min() <= 1 or unknown >= radius)
    hits = []
    for code in read["codes"]:
        pix = np.array(code["corners"])
        require(pix.shape == (4, 2) and (pix >= 0).all() and (pix <= origin * 2).all())
        near = depth[pix[:, 1], pix[:, 0]].astype(float)
        xy = eye + (pix - origin) * [1, -1] * near[:, None] / f
        match = printed_quad((np.column_stack((xy, 1.4 - near)) - center) @ rotation, sheets)
        support = inside_quad(uv, pix) >= -2
        require((inside_quad(pix, face) >= 0.002 * f / d).all() and support.any() and layer[support].all())
        hits.append([code["text"], match])
    return dict(
        hits=hits,
        full=bool(full),
        missing=missing,
        gaps=gaps,
        unknown_px=unknown,
        radius_px=radius,
        extra=int((layer & ~physical).sum()),
        margin=margin,
    )


def offset_review():
    root = Path("perception/out/paper_pair/p03")
    seal = root / "seal.json"
    require(digest(seal) == "0d330b1a7d93c0d5b0b853293c81497bcb291606ba835134a46e234f47d1aca2")
    hashes = json.loads(seal.read_text())
    require(len(hashes) == 12)
    labels = ["SA18572643", "SA28371564"]
    order = []
    result = []
    for i, sha in enumerate(hashes):
        base = root / f"{i:02}"
        sealed = base / "sealed.json"
        pred = base / "prediction.json"
        clear = base / "clearance.npy"
        require(digest(sealed) == sha)
        truth = json.loads(sealed.read_text())
        require(digest(pred) == truth["predicted"] and digest(clear) == truth["clearance"])
        if i < 8:
            old = root.parent / "p01" / base.name / "sealed.json"
            require(digest(old) == PAPER_SEALS[i] and truth["trace"] == json.loads(old.read_text())["trace"])
        j = json.loads(pred.read_text())
        steps = j["step"] + 1
        lower = np.load(clear, allow_pickle=False)
        require(steps == truth["trace"]["steps"] == len(lower) and np.isfinite(lower).all() and (lower > 0).all())
        require(j["receipt"]["status"] == "stopped" and j["receipt"]["speed"] == 0)
        center = np.array(truth["center"])
        rotation = np.array(truth["rotation"]).reshape(3, 3)
        sheets = np.array(truth["vertices"])
        mask = i % 4 if i < 8 else [3, 1, 3, 2][i - 8]
        expected = [[word, [k]] for k, word in enumerate(labels) if mask & (1 << k)]
        req = j["request"]
        pose = req["pose"]
        angle = np.degrees(np.arctan2(rotation[1, 0], rotation[0, 0]))
        err = [
            1000 * np.linalg.norm(center[:2] - [pose["x"], pose["y"]]),
            abs(1000 * (pose["height"] - center[2]) - 30),
            abs(pose["length"] * 1000 - 60),
            abs(pose["width"] * 1000 - 60),
            abs((pose["yaw"] - angle + 45) % 90 - 45),
        ]
        loc = bool((np.array(err) <= [2, 2, 2, 2, 1]).all() and req["wide"]["matched"])
        out = dict(
            expected=expected,
            steps=steps,
            clearance_mm=(1000 * lower.min(0)).tolist(),
            errors=err,
            located=loc,
            reasons=req["reasons"],
            scans=[],
        )
        require(len(j["scans"]) == (2 if req["lens"] else 0))
        for shot, frame in enumerate([j["wide"]] + [s["info"] for s in j["scans"]], 1):
            h = 1000 if shot == 3 else 800
            file = base / "public" / f"{h}_{shot}.npz"
            require(digest(file) == frame["sha256"] and frame["shot"] == shot and abs(frame["t"] - steps * DT) < 1e-8)
            order.append(file.stat().st_mtime_ns)
            with np.load(file, allow_pickle=False) as z:
                depth = z["depth"]
                f = float(z["focal"])
                require(
                    z["rgb"].shape == (h, h * 8 // 5, 3) and depth.shape == (h, h * 8 // 5) and np.isfinite(depth).all()
                )
            same(f, h / 2 / np.tan(np.deg2rad(22.5 if shot == 1 else 5.75)), "focal")
            require(f == frame["focal"])
            if shot == 1:
                require(frame["camera"] == "feed_top" and not req["wide"]["read"]["codes"])
                if i >= 10:
                    yy, xx = np.mgrid[350:450, 590:690]
                    ray = np.column_stack((xx.ravel() - 639.5, 399.5 - yy.ravel())) / f
                    screen = abs(ray[:, 0] * 1.279 - (-0.01 if i == 10 else 0.019)) <= 0.006
                    front = abs(depth[yy, xx].ravel() - 1.279) <= 0.002
                    out["occlusion"] = []
                    for _, (idx,) in expected:
                        paper = sheets[idx] @ rotation.T + center
                        code = paper.mean(0) + (paper - paper.mean(0)) * 21 / 32
                        area = inside_quad(ray, code[:, :2] / (1.4 - code[:, 2:])) >= 0
                        out["occlusion"].append(
                            [idx, int(area.sum()), int((area & screen).sum()), int((area & screen & front).sum())]
                        )
                continue
            require(frame["camera"] == req["lens"])
            eye = np.array(
                [0.1, dict(enumerate([0, -0.16, 0.16, -0.28, 0.28]))[int(req["lens"].removeprefix("offset_"))]]
            )
            scan = j["scans"][shot - 2]["result"]
            read = scan["read"]
            check = offset_face(depth, eye, f, pose, center, rotation, sheets, read)
            assoc = scan["associated"]
            ok = loc and check["full"] and sorted(check["hits"]) == expected and not read["errors"]
            ok = (
                ok
                and read["status"] == ["none", "ok", "conflict"][len(expected)]
                and assoc == ([expected[0][0]] if len(expected) == 1 else [])
            )
            out["scans"].append(dict(**check, associated=assoc, errors=read["errors"], passed=ok))
        order.extend(path.stat().st_mtime_ns for path in (pred, clear, sealed))
        result.append(out)
    order.extend([seal.stat().st_mtime_ns, (root / "audit.json").stat().st_mtime_ns])
    return dict(seal=digest(seal), ordered=order == sorted(order), cases=result)


def drum_extent(axis):
    return 0.21 * abs(axis) + 0.03 * np.sqrt(np.maximum(0, 1 - axis**2))


def drum_review():
    root = OUT / "nero_round/r01/trial"
    sha = digest(root / "report.json")
    require(sha == "c9cb3cb68349721021c9b1946181b1798c04fb92c6682ec68843f59320aec97a")
    report = json.loads((root / "report.json").read_text())
    for file in ("initial.xml", "scene.xml", "model.npz", "trace.npz", "frame.npz", "receipts.json"):
        require(digest(root / file) == report["sha256"][file])
    with np.load(root / "trace.npz", allow_pickle=False) as z:
        d = dict(z)
    with np.load(root / "model.npz", allow_pickle=False) as m:
        ids = [
            m["name_body"].tolist().index(name)
            for name in (
                "feed_000",
                "left_link7",
                "left_gripper_link1",
                "left_gripper_link2",
                "right_link7",
                "right_gripper_link1",
                "right_gripper_link2",
            )
        ]
        bounds = m["jnt_range"][1:]
        inertia = m["body_inertia"][ids[0]]
    n = 18376
    same(d["t"], np.arange(n) * DT, "clock")
    same(d["final_t"], n * DT, "end")
    q = np.vstack((d["qpos"], d["final_qpos"]))
    v = np.vstack((d["qvel"], d["final_qvel"]))
    x = d["xpos"][:, ids]
    d["xpos"] = x
    r = rotations(d["xquat"][:, ids].reshape(-1, 4)).reshape(n, 7, 3, 3)
    rot = rotations(q[:, 3:7])
    same(rot[:-1], r[:, 0], "pose")
    center = q[:, :3]
    same(center[:-1], x[:, 0], "drum")
    axis = rot[:, :, 2]
    tilt = np.degrees(np.arcsin(abs(axis[:, 2])))
    extent = drum_extent(axis)
    change = rot[:-1].transpose(0, 2, 1) @ rot[1:]
    roll = np.arctan2(change[:, 1, 0] - change[:, 0, 1], change[:, 0, 0] + change[:, 1, 1])
    _, t, other, f, tau, push, lift, _, bad = grasp(d, r, [2, 3], False)
    require(set(other) == {0, 1, 50, 52})
    weight = np.bincount(t[other == 1], weights=f[other == 1, 2], minlength=n)
    touches = np.bincount(t[other >= 50], minlength=n)
    momentum = 0.3 * (np.diff(v[:, :3], axis=0) + [0, 0, 9.81 * DT])
    np.add.at(momentum, t, -DT * f)
    angular = np.diff(np.einsum("nij,nj->ni", rot, v[:, 3:6] * inertia), axis=0)
    np.add.at(angular, t, -DT * (tau + np.cross(d["contact_pos"] - center[t], f)))
    wrist = np.einsum("tji,tj->ti", r[:, 4], center[:-1] - x[:, 4])
    land = int(np.flatnonzero(weight > 0)[0])
    edge = [0.6, 0.27] - abs(center[14126:, :2] - [0.71, 0]) - extent[14126:, :2]
    deck = np.bincount(t[other == 0], weights=f[other == 0, 2], minlength=n)
    total = deck + weight + lift.sum(1)
    result = dict(
        report=sha,
        invalid=bad,
        first_C=land,
        C_at_gap_N=weight[13060],
        no_support=(runs(total[land:] <= 0) + land).tolist(),
        missing_C=int((weight[land:] <= 0).sum()),
        continuous_C=int(np.flatnonzero(weight <= 0)[-1] + 1),
        back_geoms=np.unique(other[(t >= 14126) & (other >= 50)]).tolist(),
        settle_driven=int((push[14126:14376, 2:].sum(1) > 0).sum()),
        force_N=push[6701:11701, 2:].min(0).tolist(),
        feed_hold=int((deck[6701:11701] > 0).sum()),
        touch=(runs(touches[land:] > 0) + land).tolist(),
        settle_only=int(((weight > 0) & (touches == 0))[14126:14376].sum()),
        settle_peak_N=push[14126:14376, 2:].max(),
        residual_Ns=abs(momentum).max(),
        residual_Nms=abs(angular).max(),
        edge_mm=1000 * edge.min(),
        end_mm=(1000 * center[-1]).tolist(),
        end_roll_s=v[-1, 5],
        warnings=int(d["warnings"].max()),
        overrun=np.maximum(0, np.maximum(bounds[:, 0] - q[:, 7:], q[:, 7:] - bounds[:, 1]).max(0)).tolist(),
        penetration_mm=-1000 * d["contact_dist"].min(),
    )
    for label, a, b in (
        ("feed", 0, 2826),
        ("whole", 6076, 13376),
        ("hold", 6701, 11701),
        ("settle", 14126, 14376),
        ("convey", 16876, 18126),
        ("stop", 18126, n),
    ):
        sl = slice(a, b)
        item = dict(
            delta_mm=(1000 * (center[b] - center[a])).tolist(),
            belt_mm=1000 * DT * d["feed" if a == 0 else "speed"][sl].sum(),
            pose_roll=roll[sl].sum(),
            pre_roll=DT * v[sl, 5].sum(),
            tilt=tilt[sl].max(),
            over5=(runs(tilt[sl] > 5) + a).tolist(),
            C=int((weight[sl] > 0).sum()),
        )
        if label in ("whole", "hold"):
            slip = 1000 * np.linalg.norm(wrist[sl] - wrist[a], axis=1)
            item.update(
                slip_mm=slip.max(),
                over1=(runs(slip > 1) + a).tolist(),
                gap_mm=1000 * (center[sl, 2] - extent[sl, 2]).min(),
                missed=(runs((push[sl, 2:] <= 0).any(1)) + a).tolist(),
                mean_N=lift[b - 250 : b, 2:].sum(1).mean(),
            )
        result[label] = item
    return result


if __name__ == "__main__":
    print(json.dumps(dict(p01=pick(), live02=live()), indent=2, allow_nan=False))
