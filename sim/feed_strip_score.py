"""k03 offline channel assessment, loads and contact-normal projections."""

import hashlib
import json
from pathlib import Path

import numpy as np

from sim import feed_strip as strip

ROOT = Path(__file__).resolve().parent / "out/feed_strip/k03"


def analyze(case, t):
    actual = t["sensordata"][:, 30:].reshape(-1, 5, 5)
    result = strip.assess(case, actual)
    site = t["sensor_objid"][30:]
    centers = t["site_pos"][site]
    half = t["site_size"][site]
    body = t["site_bodyid"][site]
    projected = np.zeros((500, 25))
    direct = np.zeros_like(projected)
    support = np.zeros((500, len(case[0])))
    wrong = 0
    for j, k in enumerate(t["contact_step"]):
        g, h = t["contact_geom"][j]
        if t["geom_name"][g].startswith("probe_"):
            g, h = h, g
            sign = -1
        else:
            sign = 1
        item = t["geom_name"][h]
        if not item.startswith("probe_"):
            wrong += 1
            continue
        i = int(item.split("_")[1])
        if t["geom_name"][g] != "fixed_" + case[0][i]:
            wrong += 1
            continue
        point = t["contact_pos"][j]
        direction = t["contact_frame"][j, :3] * sign
        force = t["contact_force"][j, :3]
        support[k, i] += sign * (force @ t["contact_frame"][j, 2::3])
        same = body == t["geom_bodyid"][g]
        projected[k, same & strip.projected(point, direction, centers, half)] += force[0]
        direct[k, same & (abs(centers - point) <= half).all(axis=1)] += force[0]
    lost = []
    for load in support.T:
        hits = np.flatnonzero(load > 0)
        lost.append(int((load[hits[0] :] <= 0).sum()) if len(hits) else 500)
    raw = actual.reshape(500, 25)
    mask = strip.expected(case)
    result.update(
        lost=lost,
        wrong=wrong,
        contacts=len(t["contact_step"]),
        stray=float(actual[:, ~mask].max()),
        peak=float(actual.max()),
        direct_error=float(abs(raw - direct).max()),
        projected_error=float(abs(raw - projected).max()),
        depth=float(-t["contact_dist"].min(initial=0)),
        warnings=int(t["warnings"].max()),
        iterations=int(t["niter"].max()),
        last=actual[-1].tolist(),
    )
    result["physical"] = bool(
        not (any(lost) or wrong or result["warnings"])
        and result["depth"] <= 0.001
        and result["iterations"] < t["iterations"]
    )
    return result


def score():
    report = json.loads((ROOT / "report.json").read_text())
    if len(report["cases"]) != 24:
        raise ValueError("incomplete matrix")
    results = {}
    for j, (name, case, n) in enumerate(report["cases"]):
        path = ROOT / name
        if n != 500 or name != f"{j // 12}_{j % 12:02d}.npz" or tuple(case) != strip.CASES[j % 12]:
            raise ValueError("registration")
        if path.is_symlink() or hashlib.sha256(path.read_bytes()).hexdigest() != report["sha256"][name]:
            raise ValueError("changed evidence")
        with np.load(path, allow_pickle=False) as packet:
            results[name] = analyze(tuple(case), dict(packet))
    return results
