"""Public horizontal top-face projection. No actuation or private fixture inputs."""

import math

import numpy as np

OLD = (0.0, -0.18, 0.18)
OVERLAP = (0.0, -0.16, 0.16, -0.28, 0.28)


def projection(pose, axis, height):
    """Pixel-centre coordinates, guarded margin in pixels and measured top depth."""
    if height not in (800, 1000) or axis not in OLD + OVERLAP:
        raise ValueError("invalid calibration")
    center = np.array([pose["x"], pose["y"] - axis])
    half = np.array([pose["length"], pose["width"]]) / 2
    depth = 1.4 - pose["height"]
    angle = math.radians(pose["yaw"])
    if not (0.95 <= depth < 1.397 and np.isfinite([*center, *half, angle]).all() and min(half) > 0.004):
        raise ValueError("invalid surface")
    c, s = math.cos(angle), math.sin(angle)
    rotation = np.array([[c, s], [-s, c]])
    signs = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
    radius = np.linalg.norm(half + 0.001)
    guard = 0.003 + 2 * radius * math.sin(math.radians(0.5))
    focal = height / 2 / math.tan(math.radians(11.5 / 2))
    edge = np.array([0.8 * height, height / 2])
    enlarged = center + (signs * (half + guard)) @ rotation
    margin = np.min(edge - abs(enlarged) * focal / (depth - 0.002)) - 2
    polygon = edge - 0.5 + (center + (signs * half) @ rotation) * [focal, -focal] / depth
    return polygon, float(margin), depth, focal


def choose(pose, axes, height):
    """Negative margin means no lens guarantees coverage, even the best one."""
    if axes not in (OLD, OVERLAP):
        raise ValueError("unknown camera bank")
    return max(((axis, projection(pose, axis, height)[1]) for axis in axes), key=lambda row: row[1])


def edges(poly):
    delta = np.roll(poly, -1, axis=0) - poly
    length = np.linalg.norm(delta, axis=1)
    if poly.shape != (4, 2) or not np.isfinite(poly).all() or min(length) < 1:
        raise ValueError("invalid polygon")
    normals = delta[:, ::-1] * [-1, 1] / length[:, None]
    b = np.sum(normals * poly, axis=1)
    opposite = np.sum(normals * np.roll(poly, -2, axis=0), axis=1) - b
    if np.all(opposite < 0):
        return -normals, -b
    if not np.all(opposite > 0):
        raise ValueError("nonconvex polygon")
    return normals, b


def visible(poly, depth, d, pad):
    """Intersect edge half-planes at native pixel centres, including the specified border."""
    n, b = edges(poly)
    x, y = np.maximum(0, np.floor(poly.min(axis=0) - pad).astype(int))
    right, bottom = np.minimum(depth.shape[::-1], np.ceil(poly.max(axis=0) + pad).astype(int) + 1)
    if x >= right or y >= bottom:
        return False
    u, v = np.arange(x, right), np.arange(y, bottom)[:, None]
    mask = np.ones((bottom - y, right - x), bool)
    for (nx, ny), offset in zip(n, b, strict=True):
        mask &= nx * u + ny * v >= offset - pad
    z = depth[y:bottom, x:right][mask]
    return bool(z.size and np.all(abs(z - d) <= 0.002))


def inspect(pose, axis, depth, read, wide_texts):
    if type(depth) is not np.ndarray or depth.dtype != np.float32 or depth.shape not in ((800, 1280), (1000, 1600)):
        raise ValueError("invalid depth")
    face, margin, d, f = projection(pose, axis, len(depth))
    covered = margin >= 0
    whole = covered and visible(face, depth, d, 0)
    n, b = edges(face)
    support = []
    for code in read["codes"]:
        quad = np.asarray(code["corners"], float)
        try:
            if quad.shape != (4, 2):
                raise ValueError("missing corners")
            edges(quad)
            inside = np.min(quad @ n.T - b) >= 0.002 * f / d
            in_frame = np.all((quad >= 2) & (quad < np.array(depth.shape[::-1]) - 2))
            support.append(bool(inside and in_frame and visible(quad, depth, d, 2)))
        except ValueError:
            support.append(False)
    unique = (
        whole
        and support == [True]
        and not read["errors"]
        and read["status"] == "ok"
        and read["texts"] == [read["codes"][0]["text"]]
        and set(wide_texts) <= set(read["texts"])
    )
    return dict(
        margin_px=margin, covered=covered, visible=whole, support=support, associated=read["texts"] if unique else []
    )
