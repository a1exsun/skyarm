"""Offline r02 diagnostics. No import by the acquisition or motion planner."""

import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent / "out/nero_round/r02/trial"


def rotate(q, v):
    xyz = q[:, 1:]
    return v + 2 * np.cross(xyz, np.cross(xyz, v) + q[:, :1] * v)


def local(q, v):
    return rotate(q * [1, -1, -1, -1], v)


def audit():
    report = json.loads((ROOT / "report.json").read_text())
    expected = {"initial.xml", "scene.xml", "model.npz", "trace.npz", "receipts.json"}
    if not report["error"] or "frame.npz" in report["sha256"]:
        expected.add("frame.npz")
    if {p.name for p in ROOT.iterdir()} != expected | {"report.json"}:
        raise ValueError("incomplete evidence")
    for name in expected:
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != report["sha256"][name]:
            raise ValueError("changed evidence")
    with np.load(ROOT / "trace.npz", allow_pickle=False) as trace:
        a = {k: trace[k] for k in trace.files}
    with np.load(ROOT / "model.npz", allow_pickle=False) as model:
        bodies = model["name_body"].tolist()
        bounds = model["jnt_range"][1:]
    n = len(a["t"])
    if (
        n != report["steps"]
        or abs(a["final_t"] - n * 0.002) > 1e-8
        or np.max(abs(a["t"] - np.arange(n) * 0.002)) > 1e-8
    ):
        raise ValueError("clock")
    p = a["xpos"]
    q = a["xquat"]
    drum = bodies.index("feed_000")
    palm = bodies.index("right_link7")
    center = p[:, drum]
    axis = rotate(q[:, drum], [0, 0, 1])
    extent = 0.21 * abs(axis) + 0.03 * np.sqrt(np.maximum(0, 1 - axis**2))
    phases = {name: slice(*pair) for name, pair in report["phases"].items()}
    feed = phases.get("feed", slice(0, n))
    joints = np.vstack((a["qpos"], a["final_qpos"]))[:, 7:]
    result = dict(
        error=report["error"],
        scan=report["scan"],
        steps=n,
        feed_roll_rad=float(a["qvel"][feed, 5].sum() * 0.002),
        feed_edge_mm=float(1000 * np.min(0.36 - abs(center[feed, 1]) - extent[feed, 1])),
        feed_front_mm=float(1000 * np.min(0.09 - center[feed, 0] - extent[feed, 0])),
        overrun=np.maximum(0, np.maximum(bounds[:, 0] - joints, joints - bounds[:, 1]).max(0)).tolist(),
        peak_forces=abs(a["actuator_force"]).max(0).tolist(),
    )
    if report["error"]:
        return result
    hold = phases["hold"]
    full = slice(phases["lift"].start, phases["lower"].stop)
    relative = local(q[:, palm], center - p[:, palm])
    for name, span in (("hold", hold), ("full", full)):
        drift = np.linalg.norm(relative[span] - relative[span.start], axis=1)
        result[name + "_slip_mm"] = float(1000 * drift.max())
        bad = np.flatnonzero(drift > 0.001)
        result[name + "_first_over_mm"] = int(bad[0]) + span.start if len(bad) else None
    steps = a["contact_step"].astype(int)
    names = np.array(report["geoms"])[a["contact_geom"]]
    item = names == "feed_000"
    other = names[np.arange(len(steps)), item[:, 0].astype(int)]
    normal = a["contact_frame"].reshape(-1, 3, 3)[:, 0] * np.where(item[:, 1], 1, -1)[:, None]
    free = np.ones(n, dtype=bool)
    free[steps[item.any(1) & (other != "receive_C")]] = False
    for label in ("right_gripper_link1", "right_gripper_link2"):
        mask = item.any(1) & (other == label)
        ids = steps[mask]
        free[ids] = False
        point = a["contact_pos"][mask] - normal[mask] * a["contact_dist"][mask, None] / 2
        b = bodies.index(label)
        coords = local(q[ids, b], point - p[ids, b])
        direction = local(q[ids, b], normal[mask])
        width = np.interp(-coords[:, 1], [0, 0.005501196, 0.010022178], [0.01, 0.011686926, 0.012714881])
        valid = (
            (abs(coords[:, 2]) < 1e-5)
            & (abs(coords[:, 0]) <= width + 1e-5)
            & (coords[:, 1] >= -0.010033)
            & (coords[:, 1] <= 1e-5)
            & (direction[:, 2] <= -np.cos(np.deg2rad(5)))
        )
        loaded = valid & (a["contact_force"][mask, 0] > 0)
        load = np.maximum(a["contact_force"][mask, 0], 0)
        eccentricity = np.sum((point - center[ids]) * axis[ids], axis=1)
        total = np.bincount(ids, weights=load, minlength=n)
        moment = np.bincount(ids, weights=load * eccentricity, minlength=n)
        offset = np.divide(moment, total, out=np.zeros(n), where=total > 0)
        result[label] = dict(
            hold_center_offset_mm=float(1000 * abs(offset[hold]).max()) if total[hold].max() > 0 else None,
            off_face=int((~valid).sum()),
            hold_loaded_steps=int(np.count_nonzero(np.bincount(ids[loaded], minlength=n)[hold])),
            axial_mm=float(abs(eccentricity).max() * 1000) if len(ids) else None,
        )
    settle = phases["settle"]
    supported = item.any(1) & (other == "receive_C") & (a["contact_force"][:, 0] > 0)
    held = np.bincount(steps[supported], minlength=n) > 0
    region = center[settle.start :]
    half = extent[settle.start :]
    result.update(
        hold_min_mm=float(1000 * np.min(center[hold, 2] - extent[hold, 2])),
        settle_free_support_steps=int(np.count_nonzero((free & held)[settle])),
        settle_steps=settle.stop - settle.start,
        edge_mm=float(
            1000
            * min(
                np.min(region[:, 0] - half[:, 0] - 0.11),
                np.min(1.31 - region[:, 0] - half[:, 0]),
                np.min(0.27 - abs(region[:, 1]) - half[:, 1]),
            )
        ),
        travel_mm=float(1000 * (a["final_qpos"][0] - center[phases["convey"].start, 0])),
        convey_roll_rad=float(a["qvel"][phases["convey"], 5].sum() * 0.002),
    )
    for name, window in (
        ("full", full),
        ("hold", hold),
        ("settle", settle),
        ("convey", phases["convey"]),
        ("stop", phases["stop"]),
    ):
        result[name] = dict(
            tilt_deg=float(np.degrees(np.arcsin(np.clip(abs(axis[window, 2]).max(), 0, 1)))),
            axis_to_x_deg=float(np.degrees(np.arccos(np.clip(abs(axis[window, 0]).min(), 0, 1)))),
            spin_peak=float(abs(a["qvel"][window, 5]).max()),
            roll_rad=float(a["qvel"][window, 5].sum() * 0.002),
            only_C=int(np.count_nonzero((free & held)[window])),
        )
    finger = item.any(1) & np.isin(other, ["right_gripper_link1", "right_gripper_link2"])
    contacts = np.bincount(steps[finger], weights=a["contact_force"][finger, 0], minlength=n)
    after = np.flatnonzero(contacts[settle.start :] > 0) + settle.start
    result.update(
        recontact_steps=len(after),
        first_recontact=int(after[0]) if len(after) else None,
        after_force=float(contacts[settle.start :].max()),
        final_velocity=a["final_qvel"][:6].tolist(),
        end_mm=(1000 * a["final_qpos"][:3]).tolist(),
        peak_speed=abs(a["qvel"][:, 6:]).max(0).tolist(),
        belt_mm=float(a["speed"].sum() * 2),
        warnings=int(a["warnings"].max()),
        unexpected=int(
            (
                ~(
                    item.any(1)
                    & np.isin(other, ["feed_belt", "receive_C", "right_gripper_link1", "right_gripper_link2"])
                )
            ).sum()
        ),
    )
    return result


if __name__ == "__main__":
    print(json.dumps(audit(), allow_nan=False, indent=2))
