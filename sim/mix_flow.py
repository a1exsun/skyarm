"""Public ray and paired image policy for one pickup in a moving queue."""

import numpy as np

from sim import feed_transfer as inlet
from sim import nero_press as press
from sim.nero_integrated import home, smooth

ROUTES = {"SA28371564": "B", "SA18572643": "A"}


def leading(rays, gap_limit=0.055):
    if (
        rays.shape != (5, 2, len(inlet.X))
        or not np.isfinite(rays).all()
        or np.any((rays != -1) & ((rays < 0) | (rays > 2 * inlet.Y)))
    ):
        raise ValueError("invalid rays")
    occupied = rays >= 0
    if np.any(occupied[:, 0] != occupied[:, 1]):
        raise ValueError("unpaired")
    row = occupied[0, 0]
    starts = np.flatnonzero(row & ~np.r_[False, row[:-1]])
    ends = np.flatnonzero(row & ~np.r_[row[1:], False])
    if not len(starts) or ends[-1] >= len(row) - 1 or starts[-1] == 0:
        raise ValueError("edge")
    a, b = starts[-1], ends[-1]
    sl = slice(a, b + 1)
    left, right = rays[0, :, sl].min(axis=1)
    lo, hi = inlet.X[a] - 0.0025, inlet.X[b] + 0.0025
    bounds = [float(v) for v in (lo, hi, left - inlet.Y, inlet.Y - right)]
    fault = ""
    if len(ends) > 1 and (a - ends[-2] - 1) * 0.005 < gap_limit:
        fault = "spacing"
    elif not occupied[1, 0, sl].any():
        fault = "thin"
    elif (
        not occupied[1, 0, sl].all()
        or abs(rays[1, :, sl] - rays[0, :, sl]).max() > 0.003
        or occupied[1, 0, a - 1]
        or occupied[1, 0, b + 1]
    ):
        fault = "profile"
    elif hi - lo > 0.145 or occupied[2, 0, sl].any():
        fault = "oversize"
    return bounds, (-0.30 if hi - lo > 0.145 or fault else 0.0), fault


def receipt(samples):
    if len(samples) < 6:
        raise ValueError("short window")
    bounds, target, fault = leading(samples[-1])
    center = sum(bounds[:2]) / 2
    previous = [leading(scan)[0] for scan in samples[-6:]]
    velocity = (center - sum(previous[0][:2]) / 2) / 0.1
    if abs(velocity) > 0.01 or abs(center - target) > 0.02 or np.max(np.abs(np.array(previous) - bounds)) > 0.0051:
        raise ValueError("moving")
    return dict(status="stopped", speed=0.0, velocity=velocity, center=center, target=target, bounds=bounds), fault


def decode(view):
    codes = view["associated"]
    if view["reasons"] or len(codes) != 1 or codes[0] not in ROUTES:
        raise ValueError("unreadable")
    p = view["pose"]
    pose = np.array([p[k] for k in ("x", "y", "height", "width", "length", "yaw")])
    x, y, h, w, length, yaw = pose
    if not (
        np.isfinite(pose).all()
        and p["period"] == 180
        and abs(x) < 0.015
        and abs(y) < 0.07
        and 0.045 < h < 0.08
        and 0.045 < w < 0.076
        and 0.078 < length < 0.135
        and abs(yaw % 180 - 90) < 15
    ):
        raise ValueError("grasp envelope")
    return ROUTES[codes[0]], pose


def plan(first, second, elapsed):
    lane, p = decode(first)
    other, v = decode(second)
    if (
        lane != other
        or elapsed != 3000
        or np.linalg.norm(p[:2] - v[:2]) > 0.002
        or max(abs(p[2:5] - v[2:5])) > 0.002
        or abs((p[5] - v[5] + 90) % 180 - 90) > 2
    ):
        raise ValueError("changed")
    x, y, h, _, _, angle = v
    # Same NERO transfer waypoints as J02, with the grasp oriented across the short axis.
    sign = 1 if y >= 0 else -1
    start = 0 if sign == 1 else 8
    arm = press.Arm()
    q = np.array([0.0, 1.5, 0, 0.8, 0, 0, 0])
    s, c = np.sin(np.pi / 3), np.cos(np.pi / 3)
    inclined = np.array([[-s, c, 0], [0, 0, -1], [-c, -s, 0]])
    yaw = np.deg2rad(angle % 180 - 90)
    rest = home(arm)
    phases = {}
    rows = []
    tick = 0

    def knot(joints, opening, load, turn):
        _, _, jac, bias = arm.pose(joints)
        force = np.array([0, 0, 0.18 * press.G * load])
        offset = np.array([0.0, 0.0, 0.019 - h / 2]) - 0.005 * turn[:, 0]
        torque = bias + jac.T @ np.r_[force, np.cross(offset, force)]
        goal = np.zeros(16)
        goal[start : start + 8] = [*joints, opening]
        ctrl = rest.copy()
        ctrl[start : start + 8] = [*(joints + torque / arm.gain), opening]
        return np.r_[goal, ctrl, force[2]]

    def phase(label, duration, knots):
        nonlocal tick
        n = round(duration / press.DT)
        phases[label] = [tick, tick + n]
        tick += n
        if not n:
            return
        t = (np.arange(n) + 1) * press.DT
        u = smooth(np.minimum(1, t / (duration * 0.8))) * (len(knots) - 1)
        i = np.minimum(u.astype(int), len(knots) - 1)
        v = np.array(knots)
        curve = v[i] + (u - i)[:, None] * (v[np.minimum(i + 1, len(v) - 1)] - v[i])
        speed = 0.15 * smooth(np.clip(np.minimum(t, duration - t) / 0.5, 0, 1)) if label == "convey" else np.zeros(n)
        rows.append(np.column_stack((curve, speed)))

    def solve(px, py, z, a):
        nonlocal q
        ca, sa = np.cos(a), np.sin(a)
        turn = np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1]]) @ inclined
        goal = np.array([sign * py - 0.64, -sign * px, h - 0.019 + z - 0.15]) + 0.005 * turn[:, 0]
        q = arm.follow(q, goal, turn, q)
        tip, axes, _, _ = arm.pose(q)
        if np.linalg.norm(axes - turn) > 1e-6 or np.linalg.norm(tip - goal) > 1e-6:
            raise ValueError("wrong frame")
        return turn

    turn = solve(x, y, 0.08, yaw)
    phase("approach", 3, [knot(q * u, 0.046 * u, 0, turn) for u in np.linspace(0, 1, 61)])

    def move(label, duration, steps, source, end, opening, load):
        knots = []
        for u in np.linspace(0, 1, steps + 1):
            turn = solve(*(np.array(source) * (1 - u) + np.array(end) * u))
            knots.append(knot(q, opening, min(1, u * 4) if label == "raise" else load, turn))
        phase(label, duration, knots)

    above = (x, y, 0.08, yaw)
    pick = (x, y, 0, yaw)
    out = (0.20, 0, 0.08, 0)
    down = (0.20, 0, 0, 0)
    move("near", 2, 16, above, pick, 0.046, 0)
    phase("close", 1.5, [knot(q, w, 0, turn) for w in (0.046, 0)])
    move("raise", 1.25, 16, pick, above, 0, 1)
    phase("hold", 0, [knot(q, 0, 1, turn)])
    move("transfer", 1.6, 40, above, out, 0, 1)
    move("lower", 1.75, 16, out, down, 0, 1)
    phase("release", 1.5, [knot(q, 0, 1, inclined), knot(q, 0.046, 0, inclined)])
    phase("settle", 0.5, [knot(q, 0.046, 0, inclined)])
    move("leave", 2, 16, down, out, 0.046, 0)
    phase("retreat", 3, [knot(q * u, 0.046, 0, inclined) for u in np.linspace(1, 0, 61)])
    for name, duration in (("convey", 2.5), ("stop", 0.5)):
        phase(name, duration, [knot(np.zeros(7), 0.046, 0, inclined)])
    path = np.vstack(rows)
    low, high = arm.model.actuator_ctrlrange.T
    values = path[:, :32].reshape(-1, 8)
    rates = abs(np.diff(path[:, :32], axis=0)).reshape(-1, 8) / press.DT
    if not np.isfinite(path).all() or np.any(values < low) or np.any(values > high) or np.any(rates > [5] * 7 + [3]):
        raise ValueError("joint envelope")
    return start, phases, path
