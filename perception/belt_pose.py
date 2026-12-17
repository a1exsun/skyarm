"""Single registered feed_top observation. Geometry only, no grasp authorization."""

import math

import numpy as np

FOCAL = 400 / math.tan(math.pi / 8)


def _box(x, y):
    """Minimum area in the belt plane. Refine the one-degree search locally."""

    def search(angles):
        best = math.inf
        for angle in angles:
            c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
            u, v = x * c + y * s, y * c - x * s
            a, b = np.ptp(u), np.ptp(v)
            if a * b < best:
                best = a * b
                i, j = u.min() + a / 2, v.min() + b / 2
                result = (c * i - s * j, s * i + c * j, a, b, angle)
        return result

    coarse = search(range(90))[-1]
    cx, cy, a, b, angle = search(coarse + np.arange(-20, 21) / 20)
    if b > a:
        a, b, angle = b, a, angle + 90
    return cx, cy, a, b, (angle + 90) % 180 - 90


def estimate(rgb, depth, focal):
    """Return SI lengths and yaw in degrees. A rectangle may span several touching articles."""
    if (
        type(rgb) is not np.ndarray
        or rgb.shape != (800, 1280, 3)
        or rgb.dtype != np.uint8
        or type(depth) is not np.ndarray
        or depth.shape != (800, 1280)
        or depth.dtype != np.float32
        or type(focal) is not float
        or abs(focal - FOCAL) > 1e-6
        or not math.isfinite(focal)
    ):
        raise ValueError("expected native feed_top calibration and registered RGB-D")
    if not np.isfinite(depth).all() or np.any(depth <= 0):
        return {"reasons": ["missing_depth"]}
    rows, cols = np.nonzero(depth < 1.397)
    d = depth[rows, cols].astype(float)
    x, y = (cols - 639.5) * d / focal, (399.5 - rows) * d / focal
    keep = (abs(y) <= 0.36) & (abs(x) <= 0.70)
    x, y, z = x[keep], y[keep], 1.4 - d[keep]
    if len(z) < 100:
        return {"reasons": ["insufficient_surface"]}
    height = z.max()
    top = z >= height - 0.002
    pitch = (1.4 - height) / focal
    cx, cy, a, b, yaw = _box(x[top], y[top])
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    u, v = (x - cx) * c + (y - cy) * s, (y - cy) * c - (x - cx) * s
    # Count expected pixel centres, avoiding an extra full pixel on both rotated edges.
    r, k = rows[keep][top], cols[keep][top]
    gx = (np.arange(k.min(), k.max() + 1) - 639.5) * pitch - cx
    gy = (399.5 - np.arange(r.min(), r.max() + 1)[:, None]) * pitch - cy
    inside = (abs(gx * c + gy * s) <= a / 2 + 1e-9) & (abs(gy * c - gx * s) <= b / 2 + 1e-9)
    observed = inside[r - r.min(), k - k.min()].sum()
    fill = observed / max(1, inside.sum())
    reasons = []
    if fill < 0.98 or np.max(abs(u)) > a / 2 + 0.004 or np.max(abs(v)) > b / 2 + 0.004:
        reasons.append("nonplanar_or_occluded")
        cx, cy, a, b, yaw = _box(x, y)
    gap = 0.36 - np.max(abs(y)) - pitch
    if (
        gap < 0.010
        or np.max(abs(x)) > 0.69
        or np.any((rows[keep] == 0) | (rows[keep] == 799) | (cols[keep] == 0) | (cols[keep] == 1279))
    ):
        reasons.append("boundary")
    if height > b + pitch * 2:
        reasons.append("upright")
    if height < 0.025:
        reasons.append("thin")
    if b < 10 * pitch:
        reasons.append("undersampled")
    return dict(
        x=float(cx),
        y=float(cy),
        height=float(height),
        length=float(a + pitch),
        width=float(b + pitch),
        yaw=float(yaw),
        period=90 if a - b < 2 * pitch else 180,
        edge_m=float(gap),
        pitch_m=float(pitch),
        top_fill=float(fill),
        reasons=reasons,
        identity="unverified",
    )
