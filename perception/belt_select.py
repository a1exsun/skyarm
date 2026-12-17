"""Point selection and independent opposed-curtain agreement, never an actuator permit."""

import numpy as np

from perception.belt_pose import FOCAL, estimate


def _components(depth):
    """Flood connected horizontal runs, keeping the input depth untouched."""
    row, col = np.nonzero(depth < 1.397)
    scale = depth[row, col] / FOCAL
    inside = (abs((col - 639.5) * scale) <= 0.7) & (abs((399.5 - row) * scale) <= 0.36)
    mask = np.zeros_like(depth, dtype=bool)
    mask[row[inside], col[inside]] = True
    rows, edges = np.nonzero(np.diff(np.pad(mask, ((0, 0), (1, 1))), axis=1))
    runs = {}
    for r, (a, b) in zip(rows[::2], edges.reshape(-1, 2), strict=True):
        runs.setdefault(int(r), set()).add((int(a), int(b)))
    for row in runs:
        while runs[row]:
            stack = [(row, *runs[row].pop())]
            pixels = []
            while stack:
                r, a, b = stack.pop()
                pixels.extend(range(r * 1280 + a, r * 1280 + b))
                for n in (r - 1, r + 1):
                    for i, j in tuple(runs.get(n, ())):
                        if i < b and j > a:
                            runs[n].remove((i, j))
                            stack.append((n, i, j))
            if len(pixels) >= 100:
                yield np.divmod(np.array(pixels), 1280)


def clicks(depth):
    """Development surrogate only. Emit every visible component, including upstream."""
    result = []
    for r, c in _components(depth):
        i = np.argmin((r - r.mean()) ** 2 + (c - c.mean()) ** 2)
        result.append([int(c[i]), int(r[i])])
    return result


def _curtain(receipt):
    if type(receipt) is not dict or set(receipt) != {"status", "distances"} or receipt["status"] != "stopped":
        return None
    return _bounds(receipt["distances"], 161, 0.0)


def _bounds(distances, columns, target):
    try:
        d = np.asarray(distances)
    except (ValueError, TypeError):
        return None
    if (
        d.shape != (2, columns)
        or d.dtype.kind not in "if"
        or not np.isfinite(d).all()
        or np.any((d != -1) & ((d < 0) | (d > 0.718)))
    ):
        return None
    if np.any((d[0] >= 0) != (d[1] >= 0)):
        return None
    hit = np.flatnonzero(d[0] >= 0)
    cuts = np.flatnonzero(np.diff(hit) > 1)
    if len(cuts):
        j = cuts[-1]
        if hit[j + 1] - hit[j] < 4:
            return None
        hit = hit[j + 1 :]
    if len(hit) < 5 or hit[0] == 0 or hit[-1] == columns - 1 or abs(hit[0] + hit[-1] - 220 - round(target * 400)) > 8:
        return None
    if np.any(d[:, hit].sum(axis=0) > 0.718):
        return None
    return np.array([(hit[0] - 110) * 0.005, (hit[-1] - 110) * 0.005, d[0, hit].min() - 0.359, 0.359 - d[1, hit].min()])


def select(rgb, depth, focal, click, receipt):
    """click is native [column,row]. Confirmation only compares silhouettes."""
    return _select(rgb, depth, focal, click, _curtain(receipt))


def _ramp_bounds(receipt):
    fields = {"status", "speed", "target", "center", "velocity", "distances"}
    if type(receipt) is not dict or set(receipt) != fields or receipt["status"] != "stopped":
        return None
    for field in ("speed", "target", "center", "velocity"):
        value = receipt[field]
        if type(value) not in (int, float, np.float64) or not np.isfinite(value):
            return None
    target = receipt["target"]
    if target not in (0.0, 0.30) or receipt["speed"] != 0 or abs(receipt["velocity"]) > 0.01:
        return None
    bounds = _bounds(receipt["distances"], 231, target)
    if bounds is None or abs(bounds[:2].mean() - receipt["center"]) > 1e-8:
        return None
    return bounds


def select_ramp(rgb, depth, focal, click, receipt):
    """231 beams only. Require a current RampGate receipt plus synchronous distances."""
    return _select(rgb, depth, focal, click, _ramp_bounds(receipt))


def _select(rgb, depth, focal, click, curtain):
    if type(click) is not list or len(click) != 2 or not all(type(v) is int for v in click):
        raise ValueError("integer [column,row] required")
    u, v = click
    if not (0 <= u < 1280 and 0 <= v < 800):
        raise ValueError("outside sensor")
    if type(depth) is not np.ndarray or depth.shape != (800, 1280) or depth.dtype != np.float32:
        raise ValueError("native depth required")
    result = dict(click=click, pose=None, confirmed=False, reasons=["background"])
    if not np.isfinite(depth).all() or np.any(depth <= 0):
        result["reasons"] = ["missing_depth"]
        return result
    for r, c in _components(depth):
        if not np.any((r == v) & (c == u)):
            continue
        isolated = np.full_like(depth, 1.4)
        isolated[r, c] = depth[r, c]
        pose = estimate(rgb, isolated, focal)
        reasons = pose["reasons"].copy()
        interior = np.count_nonzero((abs(r - v) <= 3) & (abs(c - u) <= 3)) == 49
        if not interior:
            reasons.append("click_boundary")
        scale = depth[r, c] / focal
        x, y = (c - 639.5) * scale, (399.5 - r) * scale
        bounds = np.array([x.min(), x.max(), y.min(), y.max()])
        match = curtain is not None and bool(np.max(abs(bounds - curtain)) <= 0.01)
        if not match:
            reasons.append("arrival_unconfirmed")
        return dict(click=click, pose=pose, confirmed=interior and match, reasons=reasons)
    return result


def synchronized(t, geometry_t):
    return (
        type(t) is float and type(geometry_t) is float and 0 <= geometry_t < t and abs(t - geometry_t - 0.002) <= 1e-8
    )
