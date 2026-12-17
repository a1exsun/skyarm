"""Read-only d01 audit. All geometry and IDs remain outside the controller and public packets."""

import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent / "out/feed_arrival/d01"
PIN = "2713011395944cf139f8b1a449b2c70d2288ab4cf0f14bdce90a47c9eb7b1e2e"
HALF = {"probe": (0.03, 0.03, 0.03), "letter": (0.115, 0.0775, 0.006)}


def check(path, expected):
    if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
        raise ValueError(f"changed evidence {path}")


def matrix(quats):
    w, x, y, z = quats.T
    return np.stack(
        [
            1 - 2 * (y * y + z * z),
            2 * (x * y - w * z),
            2 * (x * z + w * y),
            2 * (x * y + w * z),
            1 - 2 * (x * x + z * z),
            2 * (y * z - w * x),
            2 * (x * z - w * y),
            2 * (y * z + w * x),
            1 - 2 * (x * x + y * y),
        ],
        axis=1,
    ).reshape(-1, 3, 3)


def spans(kind, rot):
    if kind == "drum":
        axis = np.abs(rot[:, :, 2])
        return 0.21 * axis + 0.03 * np.sqrt(np.maximum(0, 1 - axis**2))
    return np.abs(rot) @ HALF[kind]


def on_surface(kind, points):
    if kind == "drum":
        residual = np.maximum(np.linalg.norm(points[:, :2], axis=1) - 0.03, np.abs(points[:, 2]) - 0.21)
    else:
        residual = np.max(np.abs(points) - HALF[kind], axis=1)
    return np.abs(residual) <= 1e-6


def component(d, parts, k):
    hit = np.flatnonzero(d[0] >= 0)
    if not len(hit) or (d[0] >= 0).tolist() != (d[1] >= 0).tolist():
        return "unresolved"
    split = np.flatnonzero(np.diff(hit) > 1)
    if len(split):
        hit = hit[split[-1] + 1 :]
    points = np.column_stack(
        (np.tile((hit - 110) * 0.005, 2), np.r_[d[0, hit] - 0.359, 0.359 - d[1, hit]], np.full(2 * len(hit), 0.005))
    )
    matches = np.array([on_surface(kind, (points - pos[k]) @ rot[k]) for kind, pos, rot in parts])
    if not np.all(matches.sum(axis=0) == 1):
        return "unresolved"
    if matches[0].all():
        return "front"
    return "mixed" if matches[0].any() else "neighbor"


def assess(entry, report, a):
    geom = a["contact_geom"]
    step = a["contact_step"]
    force = a["contact_force"][:, 0]
    belt = (geom == report["belt"]).any(axis=1)
    ids = []
    items = []
    parts = []
    edges = []
    n = len(a["t"])
    for i, row in enumerate(entry["rows"]):
        name = row["name"]
        body = report["bodies"].index(name)
        ids.append(next(int(g) for g, b in report["geoms"].items() if b == name))
        kind = row["kind"]
        # Free joints precede the mounted arms. Check layout before including the final integration endpoint.
        q = a["qpos"][:, 7 * i : 7 * i + 7]
        if not np.allclose(q[:, :3], a["xpos"][:, body], rtol=0, atol=1e-12) or not np.allclose(
            q[:, 3:], a["xquat"][:, body], rtol=0, atol=1e-12
        ):
            raise ValueError("free joint order")
        poses = np.vstack((q, a["final_qpos"][7 * i : 7 * i + 7]))
        pos = poses[:, :3]
        rot = matrix(poses[:, 3:])
        parts.append((kind, pos, rot))
        ext = spans(kind, rot)
        edges.append((pos[:, 0] - ext[:, 0], pos[:, 0] + ext[:, 0]))
        lateral = np.abs(pos[:, 1]) + ext[:, 1]
        load = np.bincount(step[belt & (geom == ids[-1]).any(1) & (force > 0)], minlength=n)
        loaded = np.flatnonzero(load)
        v = np.vstack((a["qvel"][:, 6 * i : 6 * i + 6], a["final_qvel"][6 * i : 6 * i + 6]))
        last = np.linalg.norm(v[-126:, :3], axis=1).max()
        items.append(
            dict(
                kind=kind,
                x=pos[-1, 0],
                y=pos[-1, 1],
                z=pos[-1, 2],
                dy=pos[-1, 1] - pos[0, 1],
                turns=float(v[:-1, 5].sum() * 0.002 / (2 * np.pi)) if kind == "drum" else None,
                over700=max(0.0, lateral.max() - 0.35),
                over720=max(0.0, lateral.max() - 0.36),
                over_x=max(0.0, -20 - edges[-1][0].min(), edges[-1][1].max() - 1),
                first=int(loaded[0]) if len(loaded) else None,
                last=int(loaded[-1]) if len(loaded) else None,
                gaps=int((load[loaded[0] :] == 0).sum()) if len(loaded) else n,
                fallen=bool(pos[:, 2].min() < 0),
                end_speed=last,
                at_target=bool(abs(pos[-1, 0]) <= 0.02),
            )
        )
    samples = a["sample_step"]
    marks = a["status"]
    observed = a["distances"]
    owners = {}
    for k, s, d in zip(samples, marks, observed, strict=True):
        if s in ("tracking", "stopped", "settling") or k == report["brake_sample"]:
            owners.setdefault(component(d, parts, k), []).append(int(k))
    stopped = np.flatnonzero(marks == "stopped")
    confirm = float(samples[stopped[0]] * 0.002) if len(stopped) else None
    collision = np.isin(geom, ids).all(axis=1) & (force > 0)
    depth = max(0.0, -a["contact_dist"].min())
    passed = bool(
        report["status"] == "stopped"
        and confirm is not None
        and confirm < 6
        and items[0]["at_target"]
        and set(owners) == {"front"}
        and not a["warnings"].any()
        and a["niter"].max() < 100
        and depth <= 0.001
        and all(not any((o["fallen"], o["over720"], o["over_x"], o["gaps"])) and o["end_speed"] <= 0.01 for o in items)
    )
    return dict(
        key=entry["key"],
        status=report["status"],
        zero=report["stop_sample"],
        confirm=confirm,
        owners={key: len(val) for key, val in owners.items()},
        decision=next((key for key, val in owners.items() if report["brake_sample"] in val), None),
        min_gap=float((edges[0][0] - edges[1][1]).min()) if len(edges) == 2 else None,
        contact_steps=int(len(np.unique(step[collision]))),
        peak_contact=float(force[collision].max(initial=0)),
        depth=depth,
        warnings=int(a["warnings"].max()),
        iters=int(a["niter"].max()),
        items=items,
        passed=passed,
    )


def main():
    check(ROOT / "plan.json", PIN)
    for entry in json.loads((ROOT / "plan.json").read_text())["entries"]:
        folder = ROOT / entry["key"]
        completed = json.loads((folder / "complete.json").read_text())
        check(folder / "report.json", completed["report"])
        check(folder / "scene.xml", entry["xml"])
        check(ROOT / "public" / (entry["key"] + ".npz"), completed["packet"])
        check(ROOT / "public" / (entry["key"] + ".json"), completed["receipt"])
        report = json.loads((folder / "report.json").read_text())
        check(folder / "trace.npz", report["trace"])
        with np.load(folder / "trace.npz", allow_pickle=False) as trace:
            print(json.dumps(assess(entry, report, dict(trace)), allow_nan=False))


if __name__ == "__main__":
    main()
