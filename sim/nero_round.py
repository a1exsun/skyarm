"""Passive static drum path from archived public curtains. All lengths in metres."""

from pathlib import Path

import mujoco as m
import numpy as np

from sim import feed_sense
from sim import nero_outfeed as path
from sim import nero_press as press

ROOT = Path(__file__).resolve().parents[1]
R = 0.03
HALF = 0.210
WEIGHT = 0.30 * press.G


def photo(case):
    with np.load(ROOT / f"perception/out/f01_read/{case}/0.npz", allow_pickle=False) as frame:
        d = frame["depth"]
        i, j = np.indices(d.shape)
        x = (j - 639.5) * d / frame["focal"]
        y = (399.5 - i) * d / frame["focal"]
        mask = (x < -0.2) & (abs(y) < 0.36) & (d < 1.397) & (d > 1.32)
        return np.array([x[mask].min(), x[mask].max(), y[mask].min(), y[mask].max(), 1.4 - d[mask].min()])


def estimate(distances):
    if distances.shape != (2, len(feed_sense.LONG_X)) or ((distances < 0) & (distances != -1)).any():
        raise ValueError("invalid curtain")
    lo, hi = distances
    hit = lo >= 0
    indices = np.flatnonzero(hit)
    if (
        not np.array_equal(hit, hi >= 0)
        or len(indices) < 8
        or np.any(np.diff(indices) != 1)
        or not np.isfinite(distances).all()
        or np.any(distances[:, hit] > 2 * feed_sense.Y)
    ):
        raise ValueError("missing or multiple profiles")
    x = feed_sense.LONG_X[hit]
    low = lo[hit] - feed_sense.Y
    high = feed_sense.Y - hi[hit]
    if np.any(low > high):
        raise ValueError("crossed rays")
    # Parallel flanks of a near-transverse cylinder, independent of its rolling angle.
    slopes = np.concatenate((np.diff(low), np.diff(high))) / 0.005
    flank = slopes[abs(slopes) > 2]
    if len(flank) < 5:
        raise ValueError("insufficient flank")
    angle = -np.arctan(1 / np.median(flank))
    s, c = np.sin(angle), np.cos(angle)
    basis = np.array([[c, -s], [s, c]])
    points = np.column_stack((np.tile(x, 2), np.r_[low, high])) @ basis
    expected = np.array([np.sqrt(R**2 - (R - feed_sense.Z) ** 2), HALF])
    if (abs(np.ptp(points, axis=0) / 2 - expected) > 0.001).any():
        raise ValueError("not the nominal drum")
    return basis @ ((points.max(0) + points.min(0)) / 2), float(angle)


def arrival():
    with np.load(ROOT / "sim/out/feed_arrival/d01/public/01.npz", allow_pickle=False) as public:
        if np.any(public["speed"][-26:]):
            raise ValueError("moving belt")
        tail = public["distances"][-26:]
    rows = np.array([np.r_[*estimate(d)] for d in tail])
    if len(rows) != 26 or np.ptp(rows, axis=0).max() > 1e-4:
        raise ValueError("moving profile")
    return rows[-1], np.ptp(rows, axis=0)


def route(pose, tilt, landing=(0.2, 0.0)):
    x, y, a = pose
    arm = press.Arm()
    s, c = np.sin(np.deg2rad(tilt)), np.cos(np.deg2rad(tilt))
    turn = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]) @ np.array(
        [[-s, c, 0], [0, 0, -1], [-c, -s, 0]]
    )
    q = np.array([0.0, 1.5, 0, 0.8, 0, 0, 0])
    pick = np.array([x, y, R])
    drop = np.array([*landing, R])
    up = np.array([0, 0, 0.08])
    rows = []
    for phase, start, end, n, w0, w1 in (
        ("near", pick + up, pick, 16, 0.046, 0.046),
        ("close", pick, pick, 4, 0.046, R),
        ("lift", pick, pick + up, 16, R, R),
        ("carry", pick + up, drop + up, 48, R, R),
        ("lower", drop + up, drop, 16, R, R),
        ("open", drop, drop, 4, R, 0.046),
        ("leave", drop, drop + up, 16, 0.046, 0.046),
    ):
        for u in np.linspace(0, 1, n + 1):
            p = start + u * (end - start)
            w = w0 + u * (w1 - w0)
            goal = press.local("right", p - [0, -0.64, 0.15]) + 0.005 * turn[:, 0]
            q = arm.follow(q, goal, turn, q)
            tip, axes, jac, bias = arm.pose(q)
            if np.linalg.norm(tip - goal) > 1e-6 or np.linalg.norm(axes - turn) > 1e-6:
                raise ValueError("wrong frame")
            if abs(w - R) < 1e-8:
                force = [0.0, 0.0, WEIGHT]
                bias += jac.T @ np.r_[force, np.cross(-0.005 * turn[:, 0], force)]
            ctrl = q + bias / arm.gain
            margin = min((ctrl - arm.low).min(), (arm.high - ctrl).min(), (q - arm.low).min(), (arm.high - q).min())
            if margin <= 0:
                raise ValueError("range")
            rows.append(
                (phase, q, pick if phase == "near" else drop if phase == "leave" else p, w, margin, max(abs(bias)))
            )
    return rows


def gaps(model, joints, center, a, w, neighbor_y):
    data = m.MjData(model)
    data.qpos[:] = joints  # policy: allow B2 private -- empty stock pair for static mesh distances
    m.mj_fwdPosition(model, data)
    normal = np.array([np.cos(a), np.sin(a), 0])
    axis = np.array([-np.sin(a), np.cos(a), 0])
    extent = HALF * abs(axis) + R * np.sqrt(1 - axis**2)
    neighbor = np.array([-0.16, neighbor_y, 0.03])
    dst = path.clearance(model, joints, center, extent, neighbor)
    result = {k: dst[k] for k in ("fixture", "arms", "neighbor", "overhead")}
    for g in np.flatnonzero(model.geom_contype):
        b = model.geom_bodyid[g]
        if not b:
            continue
        name = model.body(b).name
        mesh = model.geom_dataid[g]
        first = model.mesh_vertadr[mesh]
        xyz = (
            model.mesh_vert[first : first + model.mesh_vertnum[mesh]] @ data.geom_xmat[g].reshape(3, 3).T
            + data.geom_xpos[g]
            - center
        )
        absolute = xyz + center
        for y in (-0.918, -0.318, 0.282, 0.882, 1.482):
            delta = absolute - [0.71, y, -0.01]
            sep = max(np.maximum(delta.min(0), -delta.max(0)) - [0.60, 0.002, 0.03])
            result["reflect"] = min(result.get("reflect", 1.0), sep)
        if name.startswith("right_gripper_link"):
            key = "working"
            if abs(w - R) < 1e-7:
                rot = data.xmat[b].reshape(3, 3)
                side = normal @ rot[:, 2]
                if abs(side) < 0.999999:
                    raise ValueError("finger angle")
                point = center + np.sign(side) * R * normal
                local = (point - data.xpos[b]) @ rot
                result[name] = local
            result["belt"] = min(result.get("belt", 1.0), xyz[:, 2].min() + center[2])
        else:
            key = "idle" if name.startswith("left_gripper_link") else "body"
        projections = xyz @ np.column_stack((normal, axis, [0, 0, 1]))
        gap = np.max(np.maximum(projections.min(0), -projections.max(0)) - [R, HALF, R])
        result[key] = min(result.get(key, 1.0), gap)
    return result


def evaluate(pose, tilt=45, landing=(0.2, 0.0)):
    arm = press.Arm()
    model = path.fixture(0.64)
    rows = route(pose, tilt, landing)

    def empty(phase, q, center, steps):
        for u in steps:
            p = u * q
            torque = arm.pose(p)[3]
            ctrl = p + torque / arm.gain
            margin = min((ctrl - arm.low).min(), (arm.high - ctrl).min(), (p - arm.low).min(), (arm.high - p).min())
            yield phase, p, center, 0.046, margin, max(abs(torque))

    rows = [
        *empty("start", rows[0][1], rows[16][2], np.linspace(0, 1, 81)[:-1]),
        *rows,
        *empty("retreat", rows[-1][1], rows[-18][2], np.linspace(1, 0, 81)[1:]),
    ]
    minima = {}
    for phase, q, center, w, margin, torque in rows:
        geometry = gaps(model, [0.0] * 9 + [*q, w, -w], center, pose[2], w, pose[1])
        if abs(w - R) < 1e-7:
            local = np.array([geometry.pop("right_gripper_link" + i) for i in ("1", "2")])
            geometry["pad"] = min((0.010 - abs(local[:, 0])).min(), (-local[:, 1]).min(), (0.010 + local[:, 1]).min())
            if max(abs(local[:, 2])) > 1e-5:
                raise ValueError("off face")
        if w == 0.046:
            geometry["open"] = geometry["working"]
        geometry.update(margin=margin, torque=-torque)
        for k, v in geometry.items():
            if k not in minima or v < minima[k][0]:
                minima[k] = (float(v), phase)
    return minima, len(rows), float(abs(np.diff([r[1] for r in rows], axis=0)).max())


def footprint(angle):
    return HALF * abs(np.array([-np.sin(angle), np.cos(angle)])) + R * abs(np.array([np.cos(angle), np.sin(angle)]))


if __name__ == "__main__":
    for case in ("09", "10"):
        print(case, photo(case))
    pose, drift = arrival()
    print(pose, drift, footprint(pose[2]), WEIGHT / (2 * 0.52))
    for tilt, landing in ((45, (0.2, 0.0)), (35, (0.18, -0.035))):
        print(tilt, landing)
        try:
            print(evaluate(pose, tilt, landing))
        except ValueError as error:
            print(error)
