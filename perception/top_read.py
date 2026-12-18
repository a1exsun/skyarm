"""One native exposure. Surface association is not an identity or grasp permit."""

import math

import numpy as np

from perception import decoder
from perception.belt_pose import _box

FOCAL = {name: 400 / math.tan(math.radians(fovy / 2)) for name, fovy in (("feed_top", 45), ("read_top", 11.5))}


def _surface(depth, u, v, valid=None):
    """Connected region around the click: the flat face it lands on, or any region given by valid."""
    selected = np.zeros_like(depth, dtype=bool)
    if not 3 <= u < 1277 or not 3 <= v < 797 or not 0.95 <= depth[v, u] < 1.397:
        return selected
    valid = abs(depth - depth[v, u]) <= 0.002 if valid is None else valid.copy()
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
        b = x + right[0] if len(right) else 1280
        valid[y, a:b] = False
        selected[y, a:b] = True
        for r in (y - 1, y + 1):
            if 0 <= r < 800:
                section = valid[r, a:b]
                stack.extend((a + i, r) for i in np.flatnonzero(section & ~np.r_[False, section[:-1]]))
    return selected


def top_face(depth, u, v, footprint=None):
    """The flat face under (u, v); on a round top, the highest 2 mm band of the parcel's footprint instead."""
    mask = _surface(depth, u, v)
    if not mask.any():
        footprint = _surface(depth, u, v, depth < 1.397) if footprint is None else footprint
        if footprint.any():
            mask = footprint & (depth <= depth[footprint].min() + 0.002)
    return mask


def _pose(mask, depth, focal, top=None):
    """Footprint pose of mask; height and pixel scale from the top face (default: the mask itself)."""
    top = mask if top is None else top
    r, c = np.nonzero(mask)
    if len(r) < 100 or not top.any():
        return None, ["no_surface"]
    d = float(np.median(depth[top]))
    pitch = d / focal
    x, y = (c - 639.5) * pitch, (399.5 - r) * pitch
    cx, cy, length, w, yaw = _box(x, y)
    a = math.radians(yaw)
    cos, sin = math.cos(a), math.sin(a)
    gx = (np.arange(c.min(), c.max() + 1) - 639.5) * pitch - cx
    gy = (399.5 - np.arange(r.min(), r.max() + 1)[:, None]) * pitch - cy
    area = ((abs(gx * cos + gy * sin) <= length / 2 + 1e-9) & (abs(gy * cos - gx * sin) <= w / 2 + 1e-9)).sum()
    fill = len(r) / max(1, int(area))
    reasons = []
    if fill < 0.85:  # bags bulge at the edges; a stack or a neighbour still breaks the rectangle
        reasons.append("incomplete")
    if min(r.min(), c.min(), 799 - r.max(), 1279 - c.max()) < 3 or max(abs(y)) > 0.35 or x.max() > 0.08:
        reasons.append("boundary")
    return dict(
        x=float(cx),
        y=float(cy),
        height=1.4 - d,
        length=float(length + pitch),
        width=float(w + pitch),
        yaw=float(yaw),
        period=90 if length - w < 2 * pitch else 180,
        fill=fill,
        bounds=[float(k) for k in (x.min(), x.max(), y.min(), y.max())],
    ), reasons


def supported(mask, corners):
    xy = np.asarray(corners)
    x, y = np.floor(xy.min(axis=0)).astype(int)
    a, b = np.ceil(xy.max(axis=0)).astype(int)
    return bool(2 <= x < a < 1278 and 2 <= y < b < 798 and mask[y - 2 : b + 3, x - 2 : a + 3].all())


def inspect_frame(rgb, depth, focal, click):
    if (
        type(rgb) is not np.ndarray
        or rgb.shape != (800, 1280, 3)
        or rgb.dtype != np.uint8
        or type(depth) is not np.ndarray
        or depth.shape != (800, 1280)
        or depth.dtype != np.float32
        or type(focal) is not float
        or not any(abs(focal - k) < 1e-6 for k in FOCAL.values())
        or type(click) is not list
        or len(click) != 2
        or not all(type(k) is int for k in click)
        or not 0 <= click[0] < 1280
        or not 0 <= click[1] < 800
    ):
        raise ValueError("invalid calibrated observation")
    read = decoder.decode(rgb, 0, "top")
    footprint = _surface(depth, *click, depth < 1.397)  # anything 3 mm above the belt, for curved parcels too
    mask = top_face(depth, *click, footprint)
    pose, reasons = _pose(footprint, depth, focal, mask)
    if not np.isfinite(depth).all() or np.any(depth <= 0):
        reasons.append("missing_depth")
    inside = [supported(mask, code["corners"]) for code in read["codes"]]
    if not all(inside):
        reasons.append("unassigned")
    if read["status"] != "ok":
        reasons.append(read["status"])
    if read["errors"]:
        reasons.append("damaged_candidate")
    return dict(
        click=click,
        pose=pose,
        read=read,
        inside=inside,
        reasons=reasons,
        associated=read["texts"] if not reasons else [],
    )


def review(frame, click, receipt, step):
    """Call immediately after a transfer curtain sample, with the same trigger and receipt."""
    if (
        type(step) is not int
        or step < 0
        or step % 10
        or frame["camera"] != "feed_top"
        or not abs(frame["t"] - (step + 1) * 0.002) < 1e-8
        or not abs(frame["focal"] - FOCAL["feed_top"]) < 1e-6
    ):
        raise ValueError("not a synchronized feed exposure")
    result = inspect_frame(frame["rgb"], frame["depth"], frame["focal"], click)
    fields = {"status", "speed", "target", "center", "velocity", "bounds"}
    valid = type(receipt) is dict and set(receipt) == fields and receipt["status"] == "stopped"
    if valid:
        bounds = np.asarray(receipt["bounds"])
        valid = (
            all(
                type(receipt[key]) in (float, int, np.float64) and math.isfinite(receipt[key])
                for key in ("speed", "velocity", "center", "target")
            )
            and receipt["speed"] == 0
            and -0.40 <= receipt["target"] <= 0.0
            and bounds.shape == (4,)
            and bounds.dtype.kind in "fi"
            and np.isfinite(bounds).all()
            and abs(receipt["velocity"]) <= 0.01
            and abs(receipt["center"] - receipt["target"]) <= 0.02
            and abs(receipt["center"] - bounds[:2].mean()) < 1e-7
            and result["pose"] is not None
            and max(abs(bounds - result["pose"]["bounds"])) <= 0.010
        )
    if not valid:
        result["reasons"].append("arrival_unconfirmed")
        result["associated"] = []
    result.update(shot=frame["shot"], geometry_step=step, matched=bool(valid))
    return result
