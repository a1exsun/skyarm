"""Read-only r01 diagnosis, separate from public geometry trials."""

import json

import numpy as np

from sim import nero_round_audit as audit
from sim import nero_round_motion as motion
from sim import nero_round_yaw as yaw


def observed():
    receipt = json.loads((audit.ROOT / "receipts.json").read_text())[-1]
    with (
        np.load(audit.ROOT / "frame.npz", allow_pickle=False) as frame,
        np.load(audit.ROOT / "trace.npz", allow_pickle=False) as trace,
    ):
        return motion.observe(frame, int(frame["geometry_step"]), receipt, trace["distances"][-26:])


def diagnose():
    audit.audit()
    report = json.loads((audit.ROOT / "report.json").read_text())
    with np.load(audit.ROOT / "model.npz", allow_pickle=False) as model:
        bodies = model["name_body"].tolist()
    with np.load(audit.ROOT / "trace.npz", allow_pickle=False) as trace:
        p, q = trace["xpos"], trace["xquat"]
        j = bodies.index("right_link7")
        d = bodies.index("feed_000")
        center = p[:, d]
        axis = audit.rotate(q[:, d], [0, 0, 1])
        relative = audit.local(q[:, j], center - p[:, j])
        direction = audit.local(q[:, j], axis)
        for label, start, end in (("full", "lift", "lower"), ("hold", "hold", "hold")):
            lo = report["phases"][start][0]
            hi = report["phases"][end][1]
            delta = (relative[lo:hi] - relative[lo]) * 1000
            along = np.sum(delta * direction[lo:hi], axis=1)
            across = np.linalg.norm(delta - along[:, None] * direction[lo:hi], axis=1)
            angle = np.arccos(np.clip(direction[lo:hi] @ direction[lo], -1, 1))
            peak = np.argmax(np.linalg.norm(delta, axis=1))
            print(
                label,
                "peaks mm,deg",
                abs(along).max(),
                across.max(),
                np.degrees(angle.max()),
                "at max slip",
                lo + peak,
                along[peak],
                across[peak],
                np.degrees(angle[peak]),
            )
        roll = trace["qvel"][:, 5] * 0.002
        speed = trace["speed"] * 0.002
        for label in ("open", "settle", "leave", "retreat", "convey", "stop"):
            lo, hi = report["phases"][label]
            end = center[hi] if hi < len(center) else trace["final_qpos"][:3]
            print(
                label,
                "world mm",
                1000 * (end - center[lo]),
                "belt mm",
                speed[lo:hi].sum() * 1000,
                "roll rad, equivalent x mm",
                roll[lo:hi].sum(),
                30 * roll[lo:hi] @ axis[lo:hi, 1],
            )
        g = np.asarray(report["geoms"])[trace["contact_geom"]]
        steps = trace["contact_step"]
        ids = (g == "right_gripper_link1").any(1) & (steps >= report["phases"]["settle"][0])
        times = steps[ids]
        force = trace["contact_force"][ids, 0]
        print("touch", times.min(), times.max(), len(np.unique(times)), np.bincount(times, weights=force).max())
        for k in (report["phases"]["settle"][0], times[0], times[-1]):
            print(k, relative[k] * 1000, trace["qpos"][k, -2:] * 1000, center[k] * 1000)


if __name__ == "__main__":
    diagnose()
    public = observed()
    yaw.compare(public)
    yaw.centering(public)
    yaw.clearance(public)
