"""Read-only f01 audit. No plant calls or control outputs."""

import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parent / "out/feed_transfer/f01"


def extent(box, q):
    size = np.fromstring(box.get("size"), sep=" ")
    w, x, y, z = q.T
    r = np.stack(
        [
            1 - 2 * (y * y + z * z),
            2 * (x * y - w * z),
            2 * (x * z + w * y),
            2 * (x * y + w * z),
            1 - 2 * (x * x + z * z),
            2 * (y * z - w * x),
        ],
        1,
    ).reshape(-1, 2, 3)
    if box.get("type") == "cylinder":
        axis = abs(r[:, :, 2])
        return size[1] * axis + size[0] * np.sqrt(np.maximum(0, 1 - axis**2))
    return abs(r) @ size


def score(folder, report, a, receipts):
    bodies = ET.parse(folder / "scene.xml").findall("worldbody/body")
    names = [b.get("name") for b in bodies]
    items = []
    geom = a["contact_geom"]
    step = a["contact_step"]
    positive = a["contact_force"][:, 0] > 0
    on_belt = (geom == report["belt"]).any(1)
    unexpected = positive & ~on_belt
    for j, name in enumerate(names):
        idx = report["geoms"].index(name)
        pose = np.vstack((a["qpos"][:, 7 * j : 7 * j + 7], a["final_qpos"][7 * j : 7 * j + 7]))
        half = extent(bodies[j].find("geom"), pose[:, 3:])
        v = np.vstack((a["qvel"][:, 6 * j : 6 * j + 3], a["final_qvel"][6 * j : 6 * j + 3]))
        load = np.bincount(step[positive & on_belt & (geom == idx).any(1)], minlength=len(a["t"]))
        support = bool(load.any() and (load[load.argmax() :] > 0).all())
        front = float((pose[:, 0] + half[:, 0]).max())
        margin = float((0.36 - abs(pose[:, 1]) - half[:, 1]).min())
        last = float(np.linalg.norm(v[-126:], axis=1).max())
        items.append(
            dict(
                name=name,
                x=pose[-1, 0],
                y=pose[-1, 1],
                front=front,
                side_margin=margin,
                load=support,
                last=last,
                safe=bool(
                    support and front <= 0.09 and min(pose[:, 0] - half[:, 0]) >= -20 and margin >= 0 and last <= 0.01
                ),
            )
        )
    error = max(
        (
            abs(row["center"] - a["qpos"][i * 10, 0])
            for i, row in enumerate(receipts)
            if row["center"] is not None and row["status"] in ("tracking", "braking", "settling", "stopped")
        ),
        default=0.0,
    )
    depth = float(-a["contact_dist"].min(initial=0))
    safe = bool(
        all(v["safe"] for v in items)
        and not unexpected.any()
        and depth <= 0.001
        and not a["warnings"].any()
        and a["niter"].max() < report["limit"]
        and a["speed"][-1] == 0
        and len(a["t"]) >= 126
    )
    target = receipts[-1]["target"]
    expected = 0.0 if np.max(np.fromstring(bodies[0].find("geom").get("size"), sep=" ")) < 0.04 else -0.3
    accepted = bool(
        safe
        and report["status"] == "stopped"
        and error <= 0.01
        and target == expected
        and abs(items[0]["x"] - target) <= 0.02
    )
    return dict(
        case=folder.name,
        status=report["status"],
        target=target,
        zero=report["zero"],
        items=items,
        other_contacts=int(unexpected.sum()),
        depth=depth,
        error=error,
        arrival=accepted,
        upstream_reject=safe and report["status"] != "stopped" and all(v["front"] < 0 for v in items),
    )


def main():
    plan = json.loads((ROOT / "plan.json").read_text())
    for i in range(len(plan["cases"])):
        folder = ROOT / f"{i:02}"
        report = json.loads((folder / "report.json").read_text())
        for name, digest in report["hashes"].items():
            if hashlib.sha256((folder / name).read_bytes()).hexdigest() != digest:
                raise ValueError("changed evidence")
        receipts = json.loads((folder / "receipts.json").read_text())
        with np.load(folder / "trace.npz", allow_pickle=False) as raw:
            a = dict(raw)
        print(json.dumps(score(folder, report, a, receipts), allow_nan=False))


if __name__ == "__main__":
    main()
