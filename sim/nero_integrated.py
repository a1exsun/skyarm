"""Plan one pickup from two synchronized public views. No plant or archived inputs."""

import numpy as np

from perception import feed_read, top_read
from sim import nero_press as press


def observe(frame, receipt, step, click):
    request = feed_read.locate(frame, receipt, step)
    if request["lens"] is None or request["reasons"] or not request["wide"]["matched"]:
        raise ValueError("localization refused")
    if click is None:
        click = request["wide"]["click"]
    review = top_read.review(frame, click, receipt, step)
    if not review["matched"] or set(review["reasons"]) - {"none"} or review["pose"] != request["pose"]:
        raise ValueError("point not confirmed")
    return review


def confirm(first, second):
    if first["click"] != second["click"] or second["geometry_step"] - first["geometry_step"] != 3000:
        raise ValueError("stale selection")
    poses = []
    for view in (first, second):
        p = view["pose"]
        if not view["matched"] or set(view["reasons"]) - {"none"} or not p or p["period"] not in (90, 180):
            raise ValueError("unconfirmed footprint")
        pose = np.array([p[k] for k in ("x", "y", "height", "width", "length", "yaw")])
        if not np.isfinite(pose).all() or not -0.25 <= pose[0] <= 0.03 or abs(pose[1]) > 0.15:
            raise ValueError("outside the reach envelope")
        poses.append(pose)
    delta = poses[1] - poses[0]
    if np.linalg.norm(delta[:2]) > 0.002 or max(abs(delta[2:5])) > 0.002 or abs((delta[5] + 45) % 90 - 45) > 2:
        raise ValueError("changed pose")
    return poses[1]


OPEN = 0.05  # stock finger travel each side, from the gripper joint range
CLEAR = 0.008  # each side, between an open finger and the parcel
TURN = 15  # degrees the inclined side grasp turns about the vertical; further out the wrist runs out


def grip(pose):
    """Grasp turn (degrees) and finger opening for a public footprint, or a refusal the station reports.

    At zero turn the side grasp closes along the belt. The fingers must span the footprint along their
    closing line with clearance, and need a 35 mm tall side to hold.
    """
    _, _, height, width, length, yaw = pose
    turns = np.linspace(-TURN, TURN, 31)
    off = np.radians(turns - yaw)
    span = length * abs(np.cos(off)) + width * abs(np.sin(off))
    i = np.argmin(span)
    if span[i] > 2 * (OPEN - CLEAR):
        raise ValueError(f"ungraspable: {100 * span[i]:.1f} cm across the fingers, at most {200 * (OPEN - CLEAR):.1f}")
    if height < 0.035:
        raise ValueError(f"ungraspable: {100 * height:.1f} cm tall, at least 3.5 cm to hold from the side")
    return float(turns[i]), min(OPEN, span[i] / 2 + 0.016)


def smooth(u):
    return u**3 * (10 - 15 * u + 6 * u * u)


def home(arm):
    return np.tile(np.r_[arm.pose(np.zeros(7))[3] / arm.gain, 0.0], 2)


def plan(first, second, hold):
    pose = confirm(first, second)
    x, y, h = pose[:3]
    angle, wide = grip(pose)
    sign = 1 if y >= 0 else -1
    start = 0 if sign == 1 else 8
    arm = press.Arm()
    q = np.array([0.0, 1.5, 0, 0.8, 0, 0, 0])
    s, c = np.sin(np.pi / 3), np.cos(np.pi / 3)
    inclined = np.array([[-s, c, 0], [0, 0, -1], [-c, -s, 0]])
    yaw = np.deg2rad(angle)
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
    phase("approach", 3, [knot(q * u, wide * u, 0, turn) for u in np.linspace(0, 1, 61)])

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
    move("near", 2, 16, above, pick, wide, 0)
    phase("close", 1.5, [knot(q, w, 0, turn) for w in (wide, 0)])
    move("raise", 1.25, 16, pick, above, 0, 1)
    phase("hold", 10 if hold else 0, [knot(q, 0, 1, turn)])
    move("transfer", 1.6, 40, above, out, 0, 1)
    move("lower", 1.75, 16, out, down, 0, 1)
    phase("release", 1.5, [knot(q, 0, 1, inclined), knot(q, wide, 0, inclined)])
    phase("settle", 0.5, [knot(q, wide, 0, inclined)])
    move("leave", 2, 16, down, out, wide, 0)
    phase("retreat", 3, [knot(q * u, wide, 0, inclined) for u in np.linspace(1, 0, 61)])
    for name, duration in (("convey", 2.5), ("stop", 0.5)):
        phase(name, duration, [knot(np.zeros(7), wide, 0, inclined)])
    path = np.vstack(rows)
    low, high = arm.model.actuator_ctrlrange.T
    values = path[:, :32].reshape(-1, 8)
    rates = abs(np.diff(path[:, :32], axis=0)).reshape(-1, 8) / press.DT
    if not np.isfinite(path).all() or np.any(values < low) or np.any(values > high) or np.any(rates > [5] * 7 + [3]):
        raise ValueError("joint envelope")
    return start, phases, path
