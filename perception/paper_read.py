"""Native second exposure only. Same depth and ownership rules as the frozen 800-row reader."""

import math

import numpy as np

from perception import decoder, feed_read


def _surface(depth, u, v):
    selected = np.zeros_like(depth, dtype=bool)
    if not 3 <= u < 1597 or not 3 <= v < 997 or not 0.95 <= depth[v, u] < 1.397:
        return selected
    valid = abs(depth - depth[v, u]) <= 0.002
    if not valid[v - 3 : v + 4, u - 3 : u + 4].all():
        return selected
    # Visit each horizontal run just once, with four-neighbour connectivity.
    stack = [(u, v)]
    while stack:
        x, y = stack.pop()
        if not valid[y, x]:
            continue
        left = np.flatnonzero(~valid[y, :x])
        right = np.flatnonzero(~valid[y, x:])
        a = left[-1] + 1 if len(left) else 0
        b = x + right[0] if len(right) else 1600
        valid[y, a:b] = False
        selected[y, a:b] = True
        for r in (y - 1, y + 1):
            if 0 <= r < 1000:
                section = valid[r, a:b]
                stack.extend((a + i, r) for i in np.flatnonzero(section & ~np.r_[False, section[:-1]]))
    return selected


def supported(mask, corners):
    xy = np.asarray(corners)
    x, y = np.floor(xy.min(axis=0)).astype(int)
    a, b = np.ceil(xy.max(axis=0)).astype(int)
    return bool(2 <= x < a < 1598 and 2 <= y < b < 998 and mask[y - 2 : b + 3, x - 2 : a + 3].all())


def high(request, frame):
    """Consume the second narrow exposure without a physics step, using the same localization."""
    lens = request["lens"]
    if lens not in feed_read.CAMERAS or request["reasons"]:
        raise ValueError("no scan requested")
    wide = request["wide"]
    if (
        frame["camera"] != lens
        or frame["shot"] != wide["shot"] + 2
        or not abs(frame["t"] - (wide["geometry_step"] + 1) * 0.002) < 1e-8
        or not abs(frame["focal"] - 500 / math.tan(math.radians(11.5 / 2))) < 1e-6
    ):
        raise ValueError("unpaired exposure")
    x, y = feed_read.CAMERAS[lens]
    pose = request["pose"]
    d = 1.4 - pose["height"]
    f = frame["focal"]
    u, v = round(799.5 + (pose["x"] - x) * f / d), round(499.5 - (pose["y"] - y) * f / d)
    rgb, depth = frame["rgb"], frame["depth"]
    if (
        type(rgb) is not np.ndarray
        or rgb.shape != (1000, 1600, 3)
        or rgb.dtype != np.uint8
        or type(depth) is not np.ndarray
        or depth.shape != (1000, 1600)
        or depth.dtype != np.float32
    ):
        raise ValueError("invalid exposure")
    mask = _surface(depth, u, v)
    read = decoder.decode(rgb, 0, "top")
    reasons = []
    if not mask.any() or not np.isfinite(depth).all() or np.any(depth <= 0) or abs(depth[v, u] - d) > 0.002:
        reasons.append("surface_mismatch")
    inside = []
    a = math.radians(pose["yaw"])
    for code in read["codes"]:
        corners = np.asarray(code["corners"])
        dx = x + (corners[:, 0] - 799.5) * d / f - pose["x"]
        dy = y + (499.5 - corners[:, 1]) * d / f - pose["y"]
        c, s = math.cos(a), math.sin(a)
        inside.append(
            bool(
                supported(mask, corners)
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
