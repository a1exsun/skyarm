"""R02 only. Continuous nominal bounds for the stock command and centered drum."""

import numpy as np

from sim import nero_round_motion as motion
from sim import nero_round_yaw as yaw

LANDING = (0.34, -0.15)
ANGLE = -np.pi / 2
press = motion.press
drum = yaw.drum


def plan(pose):
    arm = press.Arm()
    rest = motion.home(arm)
    stages = yaw.solve(pose, LANDING, ANGLE)
    phases = {}
    rows = []
    tick = 0
    limits = []

    def knot(q, opening, load=0.0):
        _, turn, jac, bias = arm.pose(q)
        force = np.array([0, 0, drum.WEIGHT * load])
        torque = bias + jac.T @ np.r_[force, np.cross(-0.005 * turn[:, 0], force)]
        goal = np.r_[np.zeros(8), q, opening]
        return np.r_[goal, rest[:8], q + torque / arm.gain, opening, force[2]]

    def phase(label, duration, knots):
        nonlocal tick
        n = round(duration / press.DT)
        phases[label] = [tick, tick + n]
        tick += n
        if not n:
            return
        t = (np.arange(n) + 1) * press.DT
        u = motion.smooth(np.minimum(1, t / (duration * 0.8))) * (len(knots) - 1)
        i = np.minimum(u.astype(int), len(knots) - 1)
        v = np.array(knots)
        if len(v) > 1:
            # Max derivative of quintic smoothstep is 15/8.
            limits.append(
                abs(np.diff(v[:, :32], axis=0)).reshape(-1, 8).max(0) * (len(v) - 1) * 1.875 / (0.8 * duration)
            )
        curve = v[i] + (u - i)[:, None] * (v[np.minimum(i + 1, len(v) - 1)] - v[i])
        speed = (
            0.15 * motion.smooth(np.clip(np.minimum(t, duration - t) / 0.5, 0, 1)) if label == "convey" else np.zeros(n)
        )
        rows.append(np.column_stack((curve, speed)))

    phase("approach", 3, [knot(u * stages[0][1], 0.046 * u) for u in np.linspace(0, 1, 81)])
    for label, duration in (
        ("near", 2),
        ("close", 1.5),
        ("lift", 1.25),
        ("carry", 1.6),
        ("lower", 1.75),
        ("open", 1.5),
        ("leave", 2),
    ):
        angles = [row[1] for row in stages if row[0] == label]
        knots = []
        for u, q in zip(np.linspace(0, 1, len(angles)), angles, strict=True):
            w = {"near": 1, "close": 1 - u, "open": u, "leave": 1}.get(label, 0)
            load = {"lift": min(1, u * 4), "carry": 1, "lower": 1, "open": 1 - u}.get(label, 0)
            knots.append(knot(q, 0.046 * w, load))
        phase(label, duration, knots)
        if label == "lift":
            phase("hold", 10, [knots[-1]])
        if label == "open":
            phase("settle", 0.5, [knots[-1]])
    phase("retreat", 3, [knot(u * stages[-1][1], 0.046) for u in np.linspace(1, 0, 81)])
    for label, duration in (("convey", 2.5), ("stop", 0.5)):
        phase(label, duration, [knot(np.zeros(7), 0.046)])
    path = np.vstack(rows)
    low, high = arm.model.actuator_ctrlrange.T
    values = path[:, :32].reshape(-1, 8)
    rates = abs(np.diff(path[:, :32], axis=0)).reshape(-1, 8) / press.DT
    if not np.isfinite(path).all() or np.any(values < low) or np.any(values > high) or np.any(rates > [5] * 7 + [3]):
        raise ValueError("joint envelope")
    bound = np.max(limits, axis=0)
    if np.any(bound > [5] * 7 + [3]):
        raise ValueError("continuous rate")
    return phases, path, bound, stages


def boundary(pose, travel):
    x, y, a = pose
    if not np.isfinite(pose).all() or abs(travel - 0.300) > 1e-9 or not np.isfinite(travel):
        raise ValueError("travel")
    hx, hy = drum.footprint(a)
    margins = [0.09 - x - hx, 0.36 - abs(y) - hy, 20 + x - hx]
    for dx in (0.0, travel):
        margins.append(yaw.support(LANDING[0] + dx, LANDING[1], ANGLE))
    if min(margins) <= 0:
        raise ValueError("edge")
    return margins


def sweep(pose, stages):
    model = drum.path.fixture(0.64)
    # Upper bounds from stock link offsets and collision mesh bounding spheres.
    reach = np.array([0.95, 0.95, 0.64, 0.64, 0.37, 0.37, 0.34])
    if model.jnt_pos.any() or model.nq != 18:
        raise ValueError("unexpected joint origin")
    for g in np.flatnonzero(model.geom_contype):
        body = model.geom_bodyid[g]
        radius = np.linalg.norm(model.geom_pos[g]) + model.geom_rbound[g]
        if body >= 19:
            radius += 0.05
        while body >= 12:
            if body <= 18 and radius > reach[body - 12]:
                raise ValueError("mesh radius")
            radius += np.linalg.norm(model.body_pos[body])
            body = model.body_parentid[body]

    def state(row):
        _, q, p, t, w = row
        return np.r_[q, p, t, w]

    first, last = state(stages[0]), state(stages[-1])
    start = first.copy()
    start[:7] = 0.0
    start[-1] = 0.0
    finish = last.copy()
    finish[:7] = 0.0
    sent = finish.copy()
    sent[7] += 0.300
    result = {"samples": 0, "minimum": 1.0}

    def cover(left, right, free, depth=0):
        diff = abs(right - left) * 0.5
        if not diff.any():
            return
        # Rigid rotations bound arc length. Common upstream rotations cancel in self distances.
        arm = diff[:7] @ reach + diff[-1]
        parcel = np.linalg.norm(diff[7:10]) + np.hypot(0.21, 0.03) * diff[10]
        if depth > 14:
            raise ValueError("sweep unresolved")
        mid = (left + right) / 2
        if max(arm + parcel, arm + diff[-1]) < 0.013:
            q, p, t, w = mid[:7], mid[7:10], mid[10], mid[11]
            gaps = drum.gaps(model, [0.0] * 9 + [*q, w, -w], p, t, w, pose[1])
            result["samples"] += 1
            margin = min(
                gaps["arms"] - arm - diff[-1],
                gaps["fixture"] - arm,
                min(gaps["body"], gaps["idle"], gaps["working"] if free else 1.0) - arm - parcel,
            )
            if np.isfinite(margin) and margin > 1e-6:
                result["minimum"] = min(result["minimum"], float(margin))
                return
        cover(left, mid, free, depth + 1)
        cover(mid, right, free, depth + 1)

    cover(start, first, True)
    for left, right in zip(stages, stages[1:], strict=False):
        cover(state(left), state(right), min(left[4], right[4]) > 0.030001)
    cover(last, finish, True)
    cover(finish, sent, True)
    return result


def checked(pose):
    phases, path, rates, stages = plan(pose)
    edges = boundary(pose, path[:, -1].sum() * press.DT)
    return phases, path, dict(rates=rates.tolist(), edges=edges, sweep=sweep(pose, stages))
