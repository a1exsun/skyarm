"""Read-only rail, load and clearance audit in SI units."""

import json
from pathlib import Path

import numpy as np

from sim import feed_drum_score as baseline

ROOT = Path(__file__).resolve().parent / "out/feed_arrival/d02"
PIN = "09130c253375daace3d1cf10c40d323f2b898d389dde42284f5bf21b60205cb1"


def blocked(start, end):
    """Segment versus both closed rail solids. A ray starting inside is not a valid sensor."""
    origin = np.asarray(start, dtype=float)
    delta = np.asarray(end, dtype=float) - origin
    hit = False
    for y in (-0.355, 0.355):
        lo = np.array([-20, y - 0.003, 0.008])
        hi = np.array([1, y + 0.003, 0.045])
        if np.all((origin >= lo) & (origin <= hi)):
            raise ValueError("sensor inside rail")
        moving = delta != 0
        if np.any(~moving & ((origin < lo) | (origin > hi))):
            continue
        t0 = (lo[moving] - origin[moving]) / delta[moving]
        t1 = (hi[moving] - origin[moving]) / delta[moving]
        if np.minimum(t0, t1).max(initial=0) <= np.maximum(t0, t1).min(initial=1):
            hit = True
    return hit


def low_edge(pos, rot):
    """Extremal |y| of a 12 mm letter clipped to z <= 8 mm, including crossing edges."""
    indices = np.arange(8)
    corners = np.where(indices[:, None] & np.array([1, 2, 4]), 1.0, -1.0) * baseline.HALF["letter"]
    world = pos[:, None, :] + corners @ rot.transpose(0, 2, 1)
    y, z = world[:, :, 1], world[:, :, 2]
    limit = np.where(z <= 0.008, abs(y), 0).max(axis=1)
    for bit in (1, 2, 4):
        i = indices[(indices & bit) == 0]
        j = i + bit
        cut = (z[:, i] <= 0.008) != (z[:, j] <= 0.008)
        u = np.divide(0.008 - z[:, i], z[:, j] - z[:, i], where=cut, out=np.zeros_like(z[:, i]))
        cross = y[:, i] + u * (y[:, j] - y[:, i])
        limit = np.maximum(limit, np.where(cut, abs(cross), 0).max(axis=1))
    return limit


def contacts(report, a, row):
    ids = {name: int(g) for g, name in report["geoms"].items()}
    pair = a["contact_geom"]
    steps = a["contact_step"]
    normal = a["contact_force"][:, 0]
    own = (pair == ids[row["name"]]).any(axis=1)
    rail = own & np.isin(pair, [ids["rail_minus"], ids["rail_plus"]]).any(axis=1)
    pressed = rail & (normal > 0)
    load = own & (pair == report["belt"]).any(axis=1) & (normal > 0)
    active = np.unique(steps[pressed])
    both = np.intersect1d(active, steps[load])
    supported = np.bincount(steps[load], minlength=report["steps"]) > 0
    gaps = np.flatnonzero(~supported & np.maximum.accumulate(supported))
    return dict(
        first_gap=int(gaps[0]) if len(gaps) else None,
        end_load=bool(supported[-1]),
        rail_steps=len(active),
        both_steps=len(both),
        first_rail=int(active[0]) if len(active) else None,
        last_rail=int(active[-1]) if len(active) else None,
        peak_N=float(normal[pressed].max(initial=0)),
        impulse_Ns=float(normal[pressed].sum() * 0.002),
        penetration=float(-a["contact_dist"][rail].min(initial=0)),
        friction=np.unique(a["contact_friction"][pressed, 0]).tolist(),
    )


def audit(entry, manifest):
    folder = ROOT / entry["key"]
    baseline.check(folder / "scene.xml", manifest["xml"][entry["key"]])
    complete = json.loads((folder / "complete.json").read_text())
    for name in ("report", "receipts"):
        baseline.check(folder / (name + ".json"), complete[name])
    report = json.loads((folder / "report.json").read_text())
    baseline.check(folder / "trace.npz", report["trace"])
    with np.load(folder / "trace.npz", allow_pickle=False) as raw:
        a = dict(raw)
    if abs(float(a["final_t"]) - report["steps"] * 0.002) > 1e-8:
        raise ValueError("incomplete endpoint")
    result = baseline.assess(entry, report, a)
    stopped = np.flatnonzero(a["status"] == "stopped")
    lost = (
        np.flatnonzero((a["status"] != "stopped") & (np.arange(len(a["status"])) > stopped[0])) if len(stopped) else []
    )
    result["withdrawn_step"] = int(a["sample_step"][lost[0]]) if len(lost) else None
    for i, (row, item) in enumerate(zip(entry["rows"], result["items"], strict=True)):
        item["rail"] = contacts(report, a, row)
        poses = np.vstack((a["qpos"][:, 7 * i : 7 * i + 7], a["final_qpos"][7 * i : 7 * i + 7]))
        pos, rot = poses[:, :3], baseline.matrix(poses[:, 3:])
        half = baseline.spans(row["kind"], rot)
        item["peak_y"] = float((abs(pos[:, 1]) + half[:, 1]).max())
        first = item["first"]
        item["max_gap_m"] = float((pos[first:, 2] - half[first:, 2]).max(initial=0)) if first is not None else None
        item["final_speed"] = float(np.linalg.norm(a["final_qvel"][6 * i : 6 * i + 3]))
        if row["kind"] == "letter":
            edge = low_edge(pos, rot)
            item["low_margin"] = float(0.352 - edge.max())
            item["under_samples"] = int((edge > 0.352).sum())
    return result


def main():
    baseline.check(baseline.ROOT / "plan.json", baseline.PIN)
    baseline.check(ROOT / "plan.json", PIN)
    manifest = json.loads((ROOT / "plan.json").read_text())
    for entry in json.loads((baseline.ROOT / "plan.json").read_text())["entries"]:
        print(json.dumps(audit(entry, manifest), allow_nan=False))


if __name__ == "__main__":
    main()
