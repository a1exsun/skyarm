"""Fixed side-mounted lens. All distances in metres unless explicitly labelled."""

import numpy as np

W, H, F = 2880, 1024, 13200.0
EYE = np.array([0.300, -0.402, 0.001])
FORWARD = np.array([0, 0.402, 0.124]) / np.hypot(0.402, 0.124)
CAM = np.array([[1, 0, 0], np.cross([1, 0, 0], FORWARD), FORWARD])
SUPPORT = np.array([[0.27, -0.540, -0.350], [0.33, -0.402, 0.026]])


def bounds(pos, orientation, boxes):
    """Rotate local geom AABBs into conservative world bounds."""
    center = pos + (orientation @ boxes[:, :3, None])[:, :, 0]
    span = (abs(orientation) @ boxes[:, 3:, None])[:, :, 0]
    return center - span, center + span


def gap(low, high, volume):
    """Positive if at least one separating world axis exists for every box."""
    return float(np.max(np.maximum(low - volume[1], volume[0] - high), axis=1).min())


def projection(center, rotation, low, high):
    local = np.array([[x, y, -0.1001] for x in (-0.035, 0.035) for y in (-0.035, 0.035)])
    points = center + local @ rotation.T
    rays = points - EYE
    depth = rays @ FORWARD
    distance = rays @ rotation[:, 2]
    if min(distance) <= 0 or min(depth) <= 0 or min(points[:, 1]) <= -0.36:
        raise ValueError("back-facing or invalid rays")
    uv = F * (rays @ CAM[:2].T) / depth[:, None]
    margin = np.min([W / 2, H / 2] - abs(uv))
    entry = EYE + rays * ((-0.36 - EYE[1]) / rays[:, 1, None])
    cone = np.vstack((points, EYE))
    clearance = gap(low, high, [cone.min(axis=0), cone.max(axis=0)])
    # Perspective >= f / ray length times orthogonal tangent projection.
    # The maximum ray length on the entire convex sheet occurs at a corner.
    scale = F * min(distance) / np.max(np.sum(rays**2, axis=1)) / 1000
    return dict(
        margin_px=float(margin),
        belt_entry_mm=float(entry[:, 2].min() * 1000),
        arm_gap_mm=clearance * 1000,
        weak_px_mm=float(scale),
        bar_px=float(scale * 70 * 3 / 512),
        qr_px=float(scale * 70 * 10 / 512),
    )
