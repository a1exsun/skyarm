"""K06 independent post-run audit. No controller or engine imports."""

import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent / "out/feed_pair/k06"


def packet(folder, name, report):
    path = folder / name
    if path.resolve() != path or hashlib.sha256(path.read_bytes()).hexdigest() != report["sha256"][name]:
        raise ValueError("evidence mismatch")
    with np.load(path, allow_pickle=False) as archive:
        return dict(archive)


def inverse(q, v):
    a = -q[1:]
    return v + 2 * np.cross(a, q[0] * v + np.cross(a, v))


def intersect(origin, center, q):
    """+Y half ray in the world, clipped by the reflector. Parallel slabs included."""
    start = inverse(q, origin - center)
    direction = inverse(q, np.array([0.0, 1.0, 0.0]))
    moving = abs(direction) > 1e-14
    if (abs(start[~moving]) > 0.03).any():
        return 0.555
    t = (np.array([[-0.03], [0.03]]) - start[moving]) / direction[moving]
    near = max(0.0, t.min(axis=0).max())
    return float(near) if near <= min(0.555, t.max(axis=0).min()) else 0.555


def optical(model, t, body):
    rows = []
    for i, raw in enumerate(t["ranges"]):
        k = i * 10
        hit = raw[1, :273] < 0.554
        for col in np.flatnonzero(hit[:, 0] != hit[:, 1]):
            origins = model["grid"][1, col].copy()
            origins[:, 1] += t["sensordata"][k, 0]
            center = t["xpos"][k, body]
            q = t["xquat"][k, body]
            expected = np.array([intersect(o, center, q) for o in origins])
            measured = raw[1, col]
            rows.append(
                dict(
                    k=k,
                    column=int(col),
                    x=float(origins[0, 0]),
                    expected=expected.tolist(),
                    actual=measured.tolist(),
                    consistent=bool(
                        np.max(abs(expected - measured)) < 1e-6 and (expected[0] < 0.554) != (expected[1] < 0.554)
                    ),
                )
            )
    return rows


def support(t, names):
    n = len(t["t"])
    normal = np.zeros(n)
    vertical = np.zeros(n)
    other = 0
    transitions = []
    if len(t["contact_step"]):
        pairs = names[t["contact_geom"]]
        right = pairs[:, 1] == "feed_000"
        item = right | (pairs[:, 0] == "feed_000")
        surface = np.where(right, pairs[:, 0], pairs[:, 1])
        relevant = item & ((surface == "receive_B") | np.char.startswith(surface, "grade_B_"))
        other = int((~relevant).sum())
        z = np.einsum("ij,ij->i", t["contact_frame"][:, 2::3], t["contact_force"][:, :3]) * np.where(right, 1, -1)
        steps = t["contact_step"][relevant]
        np.add.at(normal, steps, t["contact_force"][relevant, 0])
        np.add.at(vertical, steps, z[relevant])
        last = None
        for j in np.flatnonzero(relevant & (z > 0)):
            label = str(surface[j])
            if label != last:
                transitions.append(
                    [int(t["contact_step"][j]), label, float(t["contact_pos"][j, 0]), float(t["contact_frame"][j, 0])]
                )
                last = label
    return normal, vertical, other, transitions


def score(case):
    if case not in ("reference", "slow", "ease", "fine"):
        raise ValueError("unregistered case")
    folder = ROOT / case
    report = json.loads((folder / "report.json").read_bytes())
    if report["case"] != case:
        raise ValueError("wrong case")
    model = packet(folder, "model.npz", report)
    t = packet(folder, "trace.npz", report)
    n = len(t["t"])
    if n != report["steps"] or len(t["ranges"]) != (n + 9) // 10 or len(t["sensordata"]) != n:
        raise ValueError("incomplete record")
    body = model["name_body"].tolist().index("feed_000")
    dof = model["jnt_dofadr"][model["body_jntadr"][body]]
    v = np.vstack((t["qvel"], t["final_qvel"]))[:, dof : dof + 3]
    x = t["xpos"][:, body]
    normal, z, other, transitions = support(t, model["name_geom"])
    measured = t["sensordata"][:, 35]
    active = np.arange(n) >= 500
    loss = active & (z <= 0)
    low = active & (measured < 0.1)
    first = np.flatnonzero(x[:, 0] >= 1.31)
    opening = int(first[0]) if len(first) else None
    zero = report["zero"]
    q = model["jnt_qposadr"][model["body_jntadr"][body]]
    pos = np.vstack((x, t["final_qpos"][q : q + 3]))
    return dict(
        error=report["error"],
        first=report["first"],
        initial=t["qpos"][0].tolist(),
        initial_match=bool(np.array_equal(t["qpos"][0], model["qpos0"]) and not t["qvel"][0].any()),
        entry=None if opening is None else [opening, float(t["speed"][opening, 0]), *v[opening].tolist()],
        alarms=report["alarms"],
        contact_loss=np.flatnonzero(loss).tolist(),
        low_only=np.flatnonzero(low & ~loss).tolist(),
        missed=np.flatnonzero(loss & ~low).tolist(),
        free_step=[[int(k), float(x[k, 0]), float(v[k + 1, 2] - v[k, 2])] for k in np.flatnonzero(loss)],
        peak_normal_error=float(abs(measured - normal).max()),
        unexpected=other,
        transitions=transitions,
        optical=optical(model, t, body),
        warnings=int(t["warnings"].sum()),
        limits=int((t["niter"] >= report["iterations"]).sum()),
        zero=zero,
        held=bool(zero is not None and n == zero + 1001 and not t["speed"][zero:].any()),
        final=pos[-1].tolist(),
        last_peak=float(np.linalg.norm(v[-251:], axis=1).max()),
        span=float(np.linalg.norm(np.ptp(pos[-251:], axis=0))),
    )
