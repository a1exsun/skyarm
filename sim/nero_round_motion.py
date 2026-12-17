"""Public opposed curtains and overhead depth for the bare drum development trial."""

import numpy as np

from sim import nero_press as press
from sim import nero_round as drum
from sim.nero_integrated import home, smooth

LANDING = (0.180, -0.035)


def observe(frame, step, receipt, tail):
    if (
        step % 5
        or frame["camera"] != "feed_top"
        or abs(frame["t"] - (step + 1) * press.DT) > 1e-8
        or not np.isfinite(frame["t"])
        or receipt["status"] != "stopped"
        or receipt["speed"] != 0
        or len(tail) != 26
    ):
        raise ValueError("stale or unstable")
    rows = np.array([np.r_[*drum.estimate(d)] for d in tail])
    if not np.isfinite(rows).all() or np.ptp(rows, axis=0).max() > 1e-4:
        raise ValueError("unstable curtain")
    x, y, a = rows[-1]
    hx, hy = drum.footprint(a)
    if abs(x) > 0.02 or x + hx > 0.09 or abs(y) + hy > 0.36 or LANDING[0] - hx < 0.11 or abs(LANDING[1]) + hy > 0.27:
        raise ValueError("unsupported")
    d = frame["depth"]
    f = frame["focal"]
    if (
        d.shape != (800, 1280)
        or not np.isfinite(d).all()
        or (d <= 0).any()
        or not np.isclose(f, 400 / np.tan(np.pi / 8))
    ):
        raise ValueError("camera calibration")
    i, j = np.indices(d.shape)
    px = (j - 639.5) * d / f
    py = (399.5 - i) * d / f
    z = 1.4 - d
    use = (abs(px) < 0.22) & (abs(py) < 0.36) & (z > 0.003)
    u, v = px[use] - x, py[use] - y
    c, s = np.cos(a), np.sin(a)
    across, along = c * u + s * v, c * v - s * u
    radius = np.hypot(across, z[use] - 0.03)
    if (
        len(u) < 9000
        or abs(z[use].max() - 0.06) > 0.002
        or abs(radius - 0.03).max() > 0.003
        or max(abs(np.array([across.min(), across.max(), along.min(), along.max()]) - [-0.03, 0.03, -0.21, 0.21]))
        > 0.004
    ):
        raise ValueError("depth mismatch")
    return rows[-1]


def plan(pose):
    arm = press.Arm()
    rest = home(arm)
    stages = drum.route(pose, 35, LANDING)
    phases = {}
    rows = []
    tick = 0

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
        u = smooth(np.minimum(1, t / (duration * 0.8))) * (len(knots) - 1)
        i = np.minimum(u.astype(int), len(knots) - 1)
        v = np.array(knots)
        curve = v[i] + (u - i)[:, None] * (v[np.minimum(i + 1, len(v) - 1)] - v[i])
        speed = 0.15 * smooth(np.clip(np.minimum(t, duration - t) / 0.5, 0, 1)) if label == "convey" else np.zeros(n)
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
    return phases, path
