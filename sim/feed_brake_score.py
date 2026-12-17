"""K05 sealed trajectory check. No simulation imports or writes."""

import hashlib
import json
from pathlib import Path

import numpy as np

from sim import feed_brake as brake
from sim.feed_isolated_score import loads

ROOT = Path(__file__).resolve().parent / "out/feed_pair"
PIN = "b9d19015bc46265a5a52c721af599c742da5c16fb36518297930829a2c148165"


def read(case, name, digest=None):
    path = ROOT / case / name
    if path.resolve() != path or (digest and hashlib.sha256(path.read_bytes()).hexdigest() != digest):
        raise ValueError("invalid evidence")
    if name == "report.json":
        return json.loads(path.read_bytes())
    with np.load(path, allow_pickle=False) as trace:
        return dict(trace)


def motion(x, v, fz, k):
    distance = np.linalg.norm(x - x[0], axis=1)
    speed = np.linalg.norm(v, axis=1)
    span = np.linalg.norm(np.ptp(x[-251:], axis=0))
    return dict(
        delta=(x[-1] - x[0]).tolist(),
        peak_m=float(distance.max()),
        at_zero_m=float(distance[min(250, len(distance) - 1)]),
        final_mps=float(speed[-1]),
        span_m=float(span),
        last_peak_mps=float(speed[-251:].max()),
        still=bool(len(x) >= 251 and span <= 0.002 and speed[-251:].max() <= 0.01),
        min_n=float(fz.min()),
        missing=(k + np.flatnonzero(fz <= 0)).tolist(),
    )


def score():
    old = read("k04", "report.json", PIN)
    new = read("k05", "report.json")
    start, kind, reason = new["error"]
    if not 1 <= start <= old["steps"] or kind != "ValueError" or reason not in brake.REASONS:
        raise ValueError("different failure")
    model = read("k05", "model.npz", new["sha256"]["model.npz"])
    final = read("k05", "final.npz", new["sha256"]["final.npz"])
    traces = []
    support = [[], []]
    same = True
    unexpected = 0
    for lo in range(0, new["steps"], 1000):
        name = f"steps_{min(lo + 1000, new['steps']):06d}.npz"
        t = read("k05", name, new["sha256"][name])
        n = max(0, min(start - lo, 1000))
        if n:
            prior = f"steps_{min(lo + 1000, old['steps']):06d}.npz"
            ref = read("k04", prior, old["sha256"][prior])
            for field in ("t", "qpos", "qvel", "ctrl", "speed", "feed", "sensordata", "raw", "ranges", "sample_step"):
                take = (n + 9) // 10 if field in ("raw", "ranges", "sample_step") else n
                same &= np.array_equal(t[field][:take], ref[field][:take])
        if lo + len(t["t"]) < start:
            continue
        cut = max(0, start - 1 - lo)
        traces.append(
            {key: t[key][cut:] for key in ("qpos", "qvel", "ctrl", "speed", "feed", "sensordata", "warnings", "niter")}
        )
        for i, lane in enumerate("CB"):
            force, _, _, _ = loads(model["name_geom"], t, lane, f"feed_00{i}", "", lo)
            support[i].append(force[cut:, 2 - i])
        rows = t["contact_step"] >= start
        pairs = model["name_geom"][t["contact_geom"][rows]]
        for a, b in pairs:
            if "feed_000" in (a, b) and "fixed_C" in (a, b):
                continue
            if "feed_001" in (a, b) and any(g.startswith("grade_B_") or g == "receive_B" for g in (a, b)):
                continue
            unexpected += 1
    tail = {key: np.concatenate([t[key] for t in traces]) for key in traces[0]}
    enc = tail["sensordata"]
    curve = brake.schedule(reason, "unload", "B", 0.0, 0.15)
    expected = np.outer(curve, model["channels"] == "B")
    fixed = bool(
        np.array_equal(tail["speed"][1:], expected)
        and not tail["feed"].any()
        and (tail["ctrl"] == tail["ctrl"][0]).all()
        and (abs(enc[:, 0] - 0.6) <= 0.001).all()
        and (abs(enc[:, 1]) <= 0.002).all()
    )
    result = dict(
        first=start - 1,
        reason=reason,
        prefix=same,
        locked_commands=fixed,
        unexpected=unexpected,
        mismatches=[e["k"] for e in new["events"] if e.get("matched") is False],
        secondary=[e for e in new["events"] if "secondary" in e],
        warnings=int(tail["warnings"].sum()),
        limits=int((tail["niter"] >= model["iterations"]).sum()),
    )
    for i, lane in enumerate("CB"):
        joint = model["body_jntadr"][model["name_body"].tolist().index(f"feed_00{i}")]
        q = model["jnt_qposadr"][joint]
        d = model["jnt_dofadr"][joint]
        x = np.vstack((tail["qpos"][1:], final["qpos"]))[:, q : q + 3]
        v = np.vstack((tail["qvel"][1:], final["qvel"]))[:, d : d + 3]
        fz = np.concatenate(support[i])
        result[lane] = dict(trigger_n=float(fz[0]), endpoint=x[-1].tolist())
        if len(fz) > 1:
            result[lane].update(motion(x, v, fz[1:], start))
    return result
