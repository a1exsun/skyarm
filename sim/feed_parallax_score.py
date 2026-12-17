"""Offline K07 audit. No simulator access. Never feeds the interlocks."""

import json
from pathlib import Path

import numpy as np

from sim import feed_parallax as optics
from sim import feed_slope_score as audit

ROOT = Path(__file__).resolve().parent / "out/feed_pair/k07"


def distance(points, rays, center, q, half):
    """Oriented-box slab intersection, preserving misses."""
    p = audit.inverse(q, points - center)
    v = audit.inverse(q, rays)
    moving = abs(v) > 1e-14
    a = (-half - p) / np.where(moving, v, 1.0)
    b = (half - p) / np.where(moving, v, 1.0)
    near = np.maximum(0, np.where(moving, np.minimum(a, b), -np.inf).max(1))
    far = np.where(moving, np.maximum(a, b), np.inf).min(1)
    crossed = (~moving & (abs(p) > half)).any(1)
    return np.where(crossed | (near > far), np.inf, near)


def check(t, stamps, raw, expected):
    if (
        stamps.shape != (3,)
        or not np.isfinite(stamps).all()
        or not np.isfinite(t)
        or np.max(abs(stamps - t - 0.002)) > 1e-10
    ):
        return "clock"
    if raw.shape != (410,) or not np.isfinite(raw).all() or (raw <= 0).any():
        return "lost"
    if not np.isfinite(expected).all() or np.max(abs(raw - expected)) > 1e-6:
        return "residual"
    return "consistent"


def inspect(model, t, i, k, body):
    line = t["ranges"][k // 10, 1, :273]
    previous = t["ranges"][k // 10 - 1, 1, :273] if k else None
    points = t["origin"][i]
    rays = t["direction"][i]
    raw = t["distance"][i]
    # Rebuild the survey independently of the collection function.
    c = int(np.flatnonzero((line[:, 0] < 0.554) != (line[:, 1] < 0.554))[0])
    inward = 1 if (line[c + 1] < 0.554).all() else -1
    grid = model["grid"][1, c]
    offset = t["sensordata"][k, 0]
    design = np.tile(grid, (201, 1))
    design[:, 0] += np.repeat(np.linspace(-0.001, 0.001, 201), 2)
    roof = np.column_stack(
        (
            grid[0, 0] + inward * np.repeat([0.008, 0.018, 0.028, 0.038], 2),
            np.tile([-0.608, -0.592], 4),
            np.full(8, 0.15),
        )
    )
    design = np.vstack((design, roof))
    design[:, 1] += offset
    np.testing.assert_allclose(points, design, atol=1e-12, rtol=0)
    np.testing.assert_array_equal(rays, np.repeat([[0, 1, 0], [0, 0, -1]], [402, 8], axis=0))

    def prediction(j):
        d = distance(points, rays, t["xpos"][j, body], t["xquat"][j, body], np.full(3, 0.03))
        d[:402] = np.minimum(0.555, d[:402])
        return d

    expected = prediction(k)
    verdict = check(t["t"][k], t["post_time"][i], raw, expected)

    def label(a):
        if previous is None:
            return "missing history"
        return optics.classify(line, previous, a[:402].reshape(201, 2), a[402:].reshape(4, 2))

    perturb = {}
    for um in (5, 10, 25, 50):
        altered = raw.copy()
        altered[404] += um * 1e-6
        perturb[um] = label(altered)
    stale = prediction(k - 1) if k else None
    return dict(
        step=int(k),
        geometry=verdict,
        diagnosis=label(raw),
        roof_bias=perturb,
        prior_pose_changed=None if stale is None else int((abs(stale - raw) > 1e-6).sum()),
        missing=int((~np.isfinite(raw) | (raw <= 0)).sum()),
        max_error=float(abs(expected - raw).max()) if np.isfinite(expected).all() and np.isfinite(raw).all() else None,
    )


def score(case):
    if case not in optics.PROFILES:
        raise ValueError("case")
    folder = ROOT / case
    report = json.loads((folder / "report.json").read_bytes())
    if report["case"] != case or tuple(report["setting"]) != optics.PROFILES[case]:
        raise ValueError("case mismatch")
    model = audit.packet(folder, "model.npz", report)
    t = audit.packet(folder, "trace.npz", report)
    n = report["steps"]
    if not 1 <= n <= 10000 or len(t["ranges"]) != (n + 9) // 10:
        raise ValueError("record length")
    np.testing.assert_allclose(t["t"], np.arange(n) * 0.002, atol=1e-10, rtol=0)
    body = model["name_body"].tolist().index("feed_000")
    joint = model["body_jntadr"][body]
    d = model["jnt_dofadr"][joint]
    q = model["jnt_qposadr"][joint]
    x = np.vstack((t["xpos"][:, body], t["final_qpos"][q : q + 3]))
    v = np.vstack((t["qvel"][:, d : d + 3], t["final_qvel"][d : d + 3]))
    normal, z, other, _ = audit.support(t, model["name_geom"])
    active = np.arange(n) >= 500
    partial = (t["ranges"][:, 1, :273] < 0.554).sum(axis=2) == 1
    all_edges = np.flatnonzero(partial.any(1)) * 10
    seen = sorted(t["survey_step"].tolist() + [a[0] for a in report["rejected"]])
    np.testing.assert_array_equal(seen, all_edges)
    samples = [inspect(model, t, i, int(k), body) for i, k in enumerate(t["survey_step"])]
    zero = report["zero"]
    first = report["first"]
    trigger = zero - 250 if zero is not None else n - 1
    if not 0 <= trigger < n:
        raise ValueError("stop timing")
    limit, rise = optics.PROFILES[case]
    steps = np.arange(n)
    u = np.clip((steps - 500) / rise, 0, 1)
    ramp = u**3 * (10 - 15 * u + 6 * u**2)
    f = np.clip((trigger + 250 - steps) / 250, 0, 1)
    expected = np.where(steps <= trigger, ramp, ramp[trigger] * f**3 * (10 - 15 * f + 6 * f**2)) * limit
    measured = t["sensordata"][:, 35]
    low = np.flatnonzero(active & (measured < 0.1))
    alarms = sorted(low.tolist() + all_edges.tolist())
    return dict(
        first=first,
        error=report["error"],
        rejected=report["rejected"],
        samples=samples,
        initial=bool(np.array_equal(t["qpos"][0], model["qpos0"]) and not t["qvel"][0].any()),
        low=low.tolist(),
        loss=np.flatnonzero(active & (z <= 0)).tolist(),
        normal_error=float(abs(measured - normal).max()),
        unexpected=other,
        locked=bool(
            zero is not None
            and n == zero + 1001
            and (not alarms or (first and first[0] <= alarms[0] and trigger <= alarms[0]))
            and np.allclose(t["speed"], expected[:, None], rtol=0, atol=1e-12)
        ),
        reached=bool((x[: trigger + 1, 0] >= 1.717105).any()),
        stop_m=float(np.linalg.norm(x[-1] - x[trigger + 1])),
        end_speed=float(np.linalg.norm(v[-1])),
        peak_last=float(np.linalg.norm(v[-251:], axis=1).max()),
        span=float(np.linalg.norm(np.ptp(x[-251:], axis=0))),
        warnings=int(t["warnings"].sum()),
        limits=int((t["niter"] >= report["iterations"]).sum()),
    )
