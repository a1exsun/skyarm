"""Offline geometry audit of recorded b7_mu052. No runtime, renderer or decoder."""

import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path("sim/out/nero_press/b7_mu052")
PINS = {
    "trace": "7a8e9f05fb53294e19b7aaee3630db9cddc1b3f0c3678dc3692251600b78735d",
    "model": "2c03b8239660edff74fd922ec44736e84778a19051bce574dc2db67b2dab30c7",
}
EYE = np.array([0.30, -0.42, 0.025])
F = 400 / np.tan(np.radians(6))
FORWARD = np.array([0, 0.42, 0.10]) / np.hypot(0.42, 0.10)
CAM = np.array([[1, 0, 0], np.cross([1, 0, 0], FORWARD), FORWARD])


def rotations(q):
    w, x, y, z = np.moveaxis(q, -1, 0)
    return np.stack(
        [
            1 - 2 * (y * y + z * z),
            2 * (x * y - z * w),
            2 * (x * z + y * w),
            2 * (x * y + z * w),
            1 - 2 * (x * x + z * z),
            2 * (y * z - x * w),
            2 * (x * z - y * w),
            2 * (y * z + x * w),
            1 - 2 * (x * x + y * y),
        ],
        axis=-1,
    ).reshape(q.shape[:-1] + (3, 3))


def paper(center, r):
    corners = np.array([[x, y, -0.1001] for x in (-0.035, 0.035) for y in (-0.035, 0.035)])
    points = center[:, None, :] + corners @ r.transpose(0, 2, 1)
    rays = (points - EYE) @ CAM.T
    if (rays[:, :, 2] <= 0).any() or (np.sum((center - EYE) * r[:, :, 2], axis=1) <= 0.1001).any():
        raise ValueError("back-facing or behind camera")
    xy = rays[:, :, :2] / rays[:, :, 2:]
    axes = CAM @ r[:, :, :2]
    jac = F * (axes[:, None, :2, :] - xy[:, :, :, None] * axes[:, None, 2:, :]) / rays[:, :, 2:, None]
    incidence = np.sum((points - EYE) * r[:, None, :, 2], axis=2) / np.linalg.norm(points - EYE, axis=2)
    return dict(
        margin_px=float(np.min([640, 400] - abs(xy) * F)),
        low_mm=float(points[:, :, 2].min() * 1000),
        high_mm=float(points[:, :, 2].max() * 1000),
        min_px_mm=float(np.linalg.svd(jac, compute_uv=False).min() / 1000),
        x_px_mm=float(np.linalg.norm(jac[:, :, :, 0], axis=-1).min() / 1000),
        angle_deg=float(np.degrees(np.arcsin(incidence)).min()),
    )


def audit():
    for name, digest in PINS.items():
        if hashlib.sha256((ROOT / f"{name}.npz").read_bytes()).hexdigest() != digest:
            raise ValueError("unregistered evidence")
    with np.load(ROOT / "trace.npz", allow_pickle=False) as trace:
        steps = np.rint(trace["t"] / 0.002).astype(int)
        hold = (steps >= 6250) & (steps < 11250)
        np.testing.assert_array_equal(steps[hold], np.arange(6250, 11250))
        pos = trace["xpos"][hold]
        r = rotations(trace["xquat"][hold])
    result = paper(pos[:, 0], r[:, 0])
    result["min_bottom_mm"] = float(1000 * np.min(pos[:, 0, 2] - abs(r[:, 0, 2]) @ [0.175, 0.125, 0.100]))
    with np.load(ROOT / "model.npz", allow_pickle=False) as model:
        # Recorded body order: parcel, then link7 and two fingers per arm.
        owners = model["dual_geom_bodyid"]
        quat = rotations(model["dual_geom_quat"])
        for i, body in enumerate((9, 10, 11, 19, 20, 21), 1):
            ids = owners == body
            local = model["dual_geom_aabb"][ids]
            arm = quat[ids]
            center = model["dual_geom_pos"][ids] + (arm @ local[:, :3, None])[:, :, 0]
            z = r[:, i, 2]
            low = pos[:, i, 2, None] + z @ center.T - (abs(z[:, None, None, :] @ arm) @ local[:, 3:, None])[:, :, 0, 0]
            result[f"body_{body}_low_mm"] = float(low.min() * 1000)
    return result


if __name__ == "__main__":
    print(json.dumps(audit(), indent=2))
