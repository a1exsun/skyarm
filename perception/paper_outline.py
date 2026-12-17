"""Horizontal square parcels, public pose and native narrow depth only. SI units."""

import math

import numpy as np

from perception import belt_pose, paper_coverage

OFFSET = 0.100
AXES = paper_coverage.OVERLAP
SIGNS = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])


def rotation(yaw):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return np.array([[c, s], [-s, c]])


def bounds(pose, axis, h):
    if h not in (800, 1000) or axis not in AXES:
        raise ValueError("uncalibrated camera")
    d = 1.4 - pose["height"]
    center = np.array([pose["x"] - OFFSET, pose["y"] - axis])
    half = np.array([pose["length"], pose["width"]]) / 2
    if not (0.95 < d < 1.397 and np.isfinite([*center, *half, pose["yaw"]]).all() and min(half) > 0.01):
        raise ValueError("invalid pose")
    f = h / 2 / math.tan(math.radians(11.5 / 2))
    rot = rotation(pose["yaw"])
    guard = 0.0035 + 2 * np.linalg.norm(half + 0.001) * math.sin(math.radians(0.5))
    outer = half + guard
    corners = center + (SIGNS * outer) @ rot
    margin = np.min([0.8 * h, h / 2] - abs(corners) * f * 1.001 / (d - 0.0025)) - 2.5
    scale = 1.001 * d / (d - 0.0025) - 1
    extra = np.max(np.linalg.norm(corners, axis=1)) * scale + math.sqrt(0.5) * d / f
    hull = center + (SIGNS * (outer + extra)) @ rot
    pixels = hull * [f / d, -f / d] + np.array([0.8 * h - 0.5, h / 2 - 0.5])
    radius = 0.0091875 * 0.999 * f / (d + 0.0025)
    return pixels, float(margin), d, f, float(radius)


def choose(pose, h):
    return max(((axis, bounds(pose, axis, h)[1]) for axis in AXES), key=lambda row: row[1])


def fit(mask):
    """Extrema per occupied scanline suffice for every enclosing rectangle."""
    rows = np.flatnonzero(mask.any(axis=1))
    left = mask[rows].argmax(axis=1)
    right = mask.shape[1] - 1 - mask[rows, ::-1].argmax(axis=1)
    cx, cy, a, b, yaw = belt_pose._box(np.r_[left, right], np.tile(rows, 2))
    return np.array([cx, cy]) + (SIGNS * [a / 2, b / 2]) @ rotation(yaw)


def connected(mask):
    # Every occupied scanline of a convex face is one run, touching the next.
    rows = np.flatnonzero(mask.any(axis=1))
    if len(rows) < 2 or np.any(np.diff(rows) != 1):
        return False
    section = mask[rows]
    lo = section.argmax(axis=1)
    hi = mask.shape[1] - 1 - section[:, ::-1].argmax(axis=1)
    return bool(np.all(section.sum(axis=1) == hi - lo + 1) and np.all(lo[1:] <= hi[:-1]) and np.all(hi[1:] >= lo[:-1]))


def supports(poly, n, b, depth, d, f):
    try:
        q = np.asarray(poly, float)
        if q.shape != (4, 2):
            return False
        paper_coverage.edges(q)
        return bool(np.min(q @ n.T - b) >= 0.002 * f / d and paper_coverage.visible(q, depth, d, 2))
    except ValueError:
        return False


def inspect(pose, axis, depth, read, wide_texts):
    if type(depth) is not np.ndarray or depth.dtype != np.float32 or depth.shape not in ((800, 1280), (1000, 1600)):
        raise ValueError("native axial depth required")
    hull, margin, d, f, radius = bounds(pose, axis, len(depth))
    result = dict(margin_px=margin, radius_px=radius, support=[], associated=[], reasons=[])
    reasons = result["reasons"]
    x, y = np.floor(hull.min(axis=0)).astype(int) - 1
    a, b = np.ceil(hull.max(axis=0)).astype(int) + 2
    if margin < 0 or min(x, y) < 0 or a > depth.shape[1] or b > depth.shape[0]:
        reasons.append("coverage")
        return result
    z = depth[y:b, x:a]
    normals, intercept = paper_coverage.edges(hull)
    u, v = np.arange(x, a), np.arange(y, b)[:, None]
    region = np.ones_like(z, dtype=bool)
    border = np.zeros_like(region)
    for (nx, ny), bias in zip(normals, intercept, strict=True):
        dist = nx * u + ny * v - bias
        region &= dist >= 0
        border |= dist <= 1
    if not np.isfinite(z[region]).all() or np.any(z[region] < d - 0.002):
        reasons.append("foreground_or_invalid")
        return result
    mask = region & (abs(z - d) <= 0.002)
    if np.any(mask & border) or not connected(mask):
        reasons.append("broken_outline")
        return result
    face = fit(mask) + [x, y]
    try:
        n, bias = paper_coverage.edges(face)
    except ValueError:
        reasons.append("degenerate")
        return result
    result["outline"] = face.tolist()
    unknown = float(np.max(bias - hull @ n.T) + math.sqrt(0.5))
    result["unknown_px"] = unknown
    if unknown >= radius:
        reasons.append("unknown_edge")
    if not paper_coverage.visible(face, depth, d, 0):
        reasons.append("interior_gap")
    result["support"] = [supports(code["corners"], n, bias, depth, d, f) for code in read["codes"]]
    if result["support"] != [True] or read["status"] != "ok" or read["errors"]:
        reasons.append("unsupported_or_not_single")
    elif read["texts"] != [read["codes"][0]["text"]] or set(wide_texts) - set(read["texts"]):
        reasons.append("disagreement")
    if not reasons:
        result["associated"] = read["texts"]
    return result
