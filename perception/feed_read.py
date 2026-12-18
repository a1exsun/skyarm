"""Transfer cameras. Only the public exposure and curtain receipt enter localization."""

import math

import numpy as np

from perception import decoder, top_read

CAMERAS = {f"scan_{i}_{j}": (x, y) for i, x in enumerate((0.0, -0.30)) for j, y in enumerate((0.0, -0.18, 0.18))}


def pixel(x, y, d, f):
    return [round(639.5 + x * f / d), round(399.5 - y * f / d)]


def locate(frame, receipt, step):
    """Return the only requested lens or None. Rejected receipts cannot trigger a scan."""
    bounds = np.asarray(receipt.get("bounds"))
    if (
        receipt.get("status") != "stopped"
        or bounds.shape != (4,)
        or bounds.dtype.kind not in "fi"
        or not np.isfinite(bounds).all()
    ):
        return dict(lens=None, reasons=["arrival_unconfirmed"], pose=None, associated=[])
    click = pixel(bounds[:2].mean(), bounds[2:].mean(), 1.27, top_read.FOCAL["feed_top"])
    wide = top_read.review(frame, click, receipt, step)
    pose = wide["pose"]
    reasons = [r for r in wide["reasons"] if r != "none"]
    lens = None
    if pose and not reasons and wide["matched"]:
        lens = min(CAMERAS, key=lambda name: math.dist(CAMERAS[name], (pose["x"], pose["y"])))
    return dict(lens=lens, pose=pose, reasons=reasons, wide=wide, associated=[])


def associate(request, frame):
    """Consume the immediate next shot without a physics step, using the same localization."""
    lens = request["lens"]
    if lens not in CAMERAS or request["reasons"]:
        raise ValueError("no scan requested")
    wide = request["wide"]
    if (
        frame["camera"] != lens
        or frame["shot"] != wide["shot"] + 1
        or not abs(frame["t"] - (wide["geometry_step"] + 1) * 0.002) < 1e-8
        or not abs(frame["focal"] - top_read.FOCAL["read_top"]) < 1e-6
    ):
        raise ValueError("unpaired exposure")
    x, y = CAMERAS[lens]
    pose = request["pose"]
    d = 1.4 - pose["height"]
    f = frame["focal"]
    u, v = pixel(pose["x"] - x, pose["y"] - y, d, f)
    rgb, depth = frame["rgb"], frame["depth"]
    if (
        type(rgb) is not np.ndarray
        or rgb.shape != (800, 1280, 3)
        or rgb.dtype != np.uint8
        or type(depth) is not np.ndarray
        or depth.shape != (800, 1280)
        or depth.dtype != np.float32
    ):
        raise ValueError("invalid exposure")
    mask = top_read._surface(depth, u, v, depth < 1.397)  # the parcel's footprint, as in top_read.inspect_frame
    read = decoder.decode(rgb, 0, "top")
    reasons = []
    if not mask.any() or not np.isfinite(depth).all() or np.any(depth <= 0) or abs(depth[v, u] - d) > 0.004:
        reasons.append("surface_mismatch")
    inside = []
    a = math.radians(pose["yaw"])
    for code in read["codes"]:
        corners = np.asarray(code["corners"])
        dx = x + (corners[:, 0] - 639.5) * d / f - pose["x"]
        dy = y + (399.5 - corners[:, 1]) * d / f - pose["y"]
        c, s = math.cos(a), math.sin(a)
        inside.append(
            bool(
                top_read.supported(mask, corners)
                and max(abs(c * dx + s * dy)) < pose["length"] / 2 - 0.002
                and max(abs(c * dy - s * dx)) < pose["width"] / 2 - 0.002
            )
        )
    if not all(inside):
        reasons.append("unassigned")
    if read["status"] != "ok":
        reasons.append(read["status"])
    if read["errors"]:
        reasons.append("damaged_candidate")
    if set(wide["read"]["texts"]) - set(read["texts"]):
        reasons.append("disagreement")
    return request | dict(
        reasons=reasons, associated=[] if reasons else read["texts"], read=read, inside=inside, shot=frame["shot"]
    )
