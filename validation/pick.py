"""Offline p01 and live02 audits. No runtime imports."""

import json
from pathlib import Path

import numpy as np

from validation.nero import DT, MANIFEST, assess, contacts, digest, rotations, same, stock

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
    require(r["side"] == "left" and np.array_equal(d["phase"][cut:], expected) and not d["ctrl"][:, 8:].any())
    labels = [r["geoms"][str(i)] for i in range(50)]
    labels[0] = "feed_belt"
    steps = d["contact_step"]
    pairs = d["contact_geom"]
    require(set(map(tuple, np.unique(pairs, axis=0))) == {(0, 1), (1, 23), (1, 25)})
    frame = d["contact_frame"].reshape(-1, 3, 3)
    fingers = np.stack([rotations(d["xquat"][:, i]) for i in (10, 11)], axis=1)
    a, rows, f, tau = contacts(n, steps, pairs, d["contact_dist"], frame, d["contact_force"], labels, "left", fingers)
    require(rows.all())
    touch = pairs[:, 0] == 1
    t = steps[touch]
    j = (pairs[touch, 1] - 23) // 2
    offset = d["contact_pos"][touch] + frame[touch, 0] * d["contact_dist"][touch, None] / 2 - d["xpos"][t, 10 + j]
    local = np.einsum("nji,nj->ni", fingers[t, j], offset)
    x, y, z = local.T
    width = np.interp(-y, [0, 0.005501196, 0.010022178], [0.01, 0.011686926, 0.012714881])
    require((abs(z) < 1e-5).all() and (abs(x) <= width + 1e-5).all() and y.min() >= -0.010033 and y.max() <= 1e-5)
    pos = d["qpos"][:, :3]
    same(pos, d["xpos"][:, 1], "box")
    rot = rotations(d["qpos"][:, 3:7])
    bottom = pos[:, 2] - 0.03 * abs(rot[:, 2]).sum(1)
    wrist = rotations(d["xquat"][:, 9])
    relative = np.einsum("nji,nj->ni", wrist, pos - d["xpos"][:, 9])
    velocity = np.vstack((d["qvel"], d["final_qvel"]))
    fullrot = np.concatenate((rot, rotations(d["final_qpos"][None, 3:7])))
    h = 0.000108 * np.einsum("tij,tj->ti", fullrot, velocity[:, 3:6])
    linear = 0.18 * np.diff(velocity[:, :3], axis=0)
    linear[:, 2] += DT * 0.18 * 9.81
    angular = np.diff(h, axis=0)
    np.add.at(linear, steps, -DT * f)
    np.add.at(angular, steps, -DT * (tau + np.cross(d["contact_pos"] - pos[steps], f)))
    # Rebuild the exclusion window relative to the first arm command after validating every pair and normal.
    start = cut + 5000
    stop = start + 5000
    hold = slice(start, stop)
    belt = np.bincount(steps[~touch], minlength=n) > 0
    a["external"] = np.zeros(n, bool)
    a["external"][hold] = belt[hold]
    a["external"][-250:] = np.bincount(t, minlength=n)[-250:] > 0
    require(((frame[touch, 0] * fingers[t, j, :, 2]).sum(1) >= np.cos(np.deg2rad(5))).all())
    result = assess(
        5000, bottom[cut:], pos[cut:], relative[cut:], velocity[cut:n, :3], **{k: v[cut:] for k, v in a.items()}
    )
    loaded = slice(cut + 3999, stop + 1000)
    q = np.vstack((d["qpos"], d["final_qpos"]))
    ctrl = d["ctrl"][:, :8]
    predicted = (ctrl - q[:-1, 7:15]) * [80, 80, 80, 40, 40, 40, 40, 1000] - velocity[:-1, 6:14] * [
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
    same(predicted.clip(-limits, limits), d["actuator_force"][:, :8], "stock drive")
    width = r["events"][0]["selection"]["pose"]["width"]
    err = abs(q[1:, 14] - q[1:, 15] - width)[loaded]
    result.update(
        slip_peak_frame=result["slip_peak_frame"] + cut,
        hold_steps=int(((a["grip"][hold] > 0).all(1) & ~belt[hold]).sum()),
        z_face_error_um=abs(z).max() * 1e6,
        compensated_error_rad=abs(ctrl[:, :7] - q[1:, 7:14]).max(),
        initial_support_N=a["table"][cut - 1],
        terminal_support_N=a["table"][-250:].mean(),
        weakest_N=-d["actuator_force"][loaded, 7].max(),
        width_error_mm=1000 * err.max(),
        last_touch=int(t.max()),
        release_mm=1000 * bottom[t.max()],
        dp_Ns=np.linalg.norm(linear, axis=1).max(),
        dh_Nms=np.linalg.norm(angular, axis=1).max(),
        terminal_speed_mm_s=1000 * np.linalg.norm(velocity[-251:, :3], axis=1).max(),
        peak_torque_Nm=abs(d["actuator_force"][:, :7]).max(axis=0).tolist(),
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


if __name__ == "__main__":
    print(json.dumps(dict(p01=pick(), live02=live()), indent=2, allow_nan=False))
