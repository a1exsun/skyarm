"""Static yaw candidates from one public estimate, SI units."""

import numpy as np

from sim import nero_press as press
from sim import nero_round as drum


def support(x, y, a, length=0.420, diameter=0.060):
    if not np.isfinite([x, y, a, length, diameter]).all() or min(length, diameter) <= 0:
        raise ValueError("dimensions")
    # Rotation by da moves every corner by at most radius * da.
    half, r = length / 2 + 0.001, diameter / 2 + 0.001
    error = 0.002 + np.hypot(half, r) * np.deg2rad(1)
    hx, hy = abs(np.sin(a)) * half + abs(np.cos(a)) * r, abs(np.cos(a)) * half + abs(np.sin(a)) * r
    return min(x - 0.11 - hx, 1.31 - x - hx, 0.27 - abs(y) - hy) - error


def solve(pose, landing, angle, offset=0.0):
    x, y, a = pose
    if not np.isfinite(pose).all() or abs(x) > 0.02 or abs(y) + drum.footprint(a)[1] > 0.35:
        raise ValueError("pick envelope")
    if abs(offset) > 0.001 or not np.isfinite(offset):
        raise ValueError("offset")
    edge = support(*landing, angle)
    if edge <= 0:
        raise ValueError("edge")
    arm = press.Arm()
    q = np.array([0.0, 1.5, 0, 0.8, 0, 0, 0])
    s, c = np.sin(np.deg2rad(35)), np.cos(np.deg2rad(35))
    pick = np.array([x, y, 0.03])
    drop = np.array([*landing, 0.03])
    up = np.array([0.0, 0.0, 0.08])
    rows = []
    for name, start, end, b, e, n, w0, w1 in (
        ("near", pick + up, pick, a, a, 16, 0.046, 0.046),
        ("close", pick, pick, a, a, 4, 0.046, 0.03),
        ("lift", pick, pick + up, a, a, 16, 0.03, 0.03),
        ("carry", pick + up, drop + up, a, angle, 48, 0.03, 0.03),
        ("lower", drop + up, drop, angle, angle, 16, 0.03, 0.03),
        ("open", drop, drop, angle, angle, 4, 0.03, 0.046),
        ("leave", drop, drop + up, angle, angle, 16, 0.046, 0.046),
    ):
        for u in np.linspace(0, 1, n + 1):
            p = start + u * (end - start)
            w = w0 + u * (w1 - w0)
            t = b + u * (e - b)
            rot = np.array([[np.cos(t), -np.sin(t), 0], [np.sin(t), np.cos(t), 0], [0, 0, 1]])
            turn = rot @ np.array([[-s, c, 0], [0, 0, -1], [-c, -s, 0]])
            shift = 0.005 * turn[:, 0] + [offset * np.cos(t), offset * np.sin(t), 0]
            goal = press.local("right", p - [0, -0.64, 0.15]) + shift
            try:
                nxt = arm.follow(q, goal, turn, q)
            except ValueError as exc:
                raise ValueError(f"{name} IK {u:g}") from exc
            tip, axes, jac, bias = arm.pose(nxt)
            if np.linalg.norm(tip - goal) > 1e-6 or np.linalg.norm(axes - turn) > 1e-6:
                raise ValueError("orientation")
            if rows and abs(q - nxt).max() > 0.12:
                raise ValueError("branch")
            q = nxt
            if abs(w - 0.03) < 1e-8:
                force = [0, 0, drum.WEIGHT]
                bias += jac.T @ np.r_[force, np.cross(-shift, force)]
            ctrl = q + bias / arm.gain
            if np.any(ctrl <= arm.low) or np.any(ctrl >= arm.high) or max(abs(bias)) >= 100:
                raise ValueError("limits")
            rows.append((name, q, pick if name == "near" else drop if name == "leave" else p, t, w))
    return rows


def compare(pose):
    print("pose", pose)
    for deg in (90, -90, -60, -30, 30, np.degrees(pose[2])):
        for y in (-0.035, -0.10, -0.15):
            try:
                solve(pose, (0.34, y), np.deg2rad(deg))
                print(deg, y, "IK")
            except ValueError as exc:
                print(deg, y, str(exc))


def clearance(pose):
    rows = solve(pose, (0.34, -0.15), -np.pi / 2)
    model = drum.path.fixture(0.64)

    def empty(phase, row, us):
        _, q, center, t, w = row
        for u in us:
            yield phase, q * u, center, t, w

    rows = [
        *empty("start", rows[0], np.linspace(0, 1, 81)[:-1]),
        *rows,
        *empty("return", rows[-1], np.linspace(1, 0, 81)[1:]),
    ]
    minima = {}
    leave_index = 0
    for name, q, center, t, w in rows:
        g = drum.gaps(model, [0.0] * 9 + [*q, w, -w], center, t, w, pose[1])
        if abs(w - 0.03) < 1e-8:
            for i in ("1", "2"):
                point = g.pop("right_gripper_link" + i)
                if abs(point[2]) > 1e-5 or abs(point[0]) > 0.010 or not -0.010022 < point[1] < 0:
                    raise ValueError("off pad")
        if name == "leave":
            if leave_index == 4:
                minima["early"] = (float(g["belt"]), name)
            leave_index += 1
        for key, value in g.items():
            if key not in minima or value < minima[key][0]:
                minima[key] = (float(value), name)
    print(len(rows), minima, "max joint increment", abs(np.diff([r[1] for r in rows], axis=0)).max())
    return minima


def centering(pose):
    # Conservative inscribed rectangular face cut by the horizontal cylinder generator.
    slope = np.sin(np.deg2rad(35))
    for offset in (0.0, (0.005 - 0.010022178 / 2) / slope, -0.001, 0.001):
        rows = solve(pose, (0.34, -0.15), -np.pi / 2, offset)
        interval = np.array([-0.005, 0.010022178 - 0.005]) / slope + offset
        print("shift, interval, midpoint mm", 1000 * offset, 1000 * interval, 1000 * interval.mean(), len(rows))
