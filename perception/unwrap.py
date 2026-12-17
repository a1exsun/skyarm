"""One trigger, two measured RGB-D arrays. No scene inputs or cross-frame state."""

import json

import numpy as np

from perception import decoder, instances


def unit(v):
    length = np.linalg.norm(v)
    if length < 1e-8:
        raise ValueError("degenerate")
    return v / length


def basis(axis):
    up = np.array([0.0, 0.0, 1.0])
    vertical = unit(up - axis * axis[2])
    return np.stack([vertical, np.cross(vertical, axis)])


def fit(points):
    stats = {"points": len(points)}
    if len(points) < 160:
        return "small", stats, None
    origin = points.mean(axis=0)
    centered = points - origin
    values, vectors = np.linalg.eigh(centered.T @ centered / len(points))
    if values[0] < 4:
        return "flat", stats, None
    if values[2] < 4 * values[1]:
        return "short", stats, None
    axis = vectors[:, -1]
    try:
        plane = basis(axis)
        xy = centered @ plane.T
        abc, _, rank, _ = np.linalg.lstsq(
            np.column_stack([2 * xy, np.ones(len(xy))]), np.sum(xy**2, axis=1), rcond=None
        )
        if rank < 3:
            raise ValueError("degenerate")
        centre = origin + abc[:2] @ plane
        radius = np.sqrt(max(0, abc[2] + abc[:2] @ abc[:2]))
        for _ in range(6):
            plane = basis(axis)
            xy = (points - centre) @ plane.T
            axial = (points - centre) @ axis
            radial = np.linalg.norm(xy, axis=1)
            if radial.min() < 1e-8:
                raise ValueError("degenerate")
            n = xy / radial[:, None]
            design = np.column_stack([n, n * axial[:, None], np.ones(len(points))])
            delta, _, rank, _ = np.linalg.lstsq(design, radial - radius, rcond=None)
            if rank < 5:
                raise ValueError("degenerate")
            centre += delta[:2] @ plane
            axis = unit(axis + delta[2:4] @ plane)
            centre += axis * ((origin - centre) @ axis)
            radius += delta[4]
        plane = basis(axis)
    except (ValueError, np.linalg.LinAlgError):
        return "degenerate", stats, None
    xy = (points - centre) @ plane.T
    axial = (points - centre) @ axis
    residual = np.abs(np.linalg.norm(xy, axis=1) - radius)
    angles = np.sort(np.arctan2(xy[:, 1], xy[:, 0]))
    arc = 360 - np.degrees(np.diff(np.r_[angles, angles[0] + 2 * np.pi]).max())
    rms = np.sqrt(np.mean(residual**2))
    p95 = np.percentile(residual, 95)
    stats.update(
        radius=float(radius),
        axis=axis.tolist(),
        centre=centre.tolist(),
        span=float(np.ptp(axial)),
        arc=float(arc),
        rms=float(rms),
        p95=float(p95),
    )
    for reason, passed in (
        ("radius", 8 <= radius <= 180),
        ("span", np.ptp(axial) >= 4 * radius),
        ("residual", rms <= 1.2 and p95 <= 2),
        ("arc", arc >= 90),
    ):
        if not passed:
            return reason, stats, None
    return "accepted", stats, (centre, axis, radius, axial.min(), axial.max())


def sample(points, normals, axis, depth, oblique):
    """Map to native pixel centres, rejecting occlusions, grazing angles and insufficient scale."""
    s, c = np.sin(instances.TILT), np.cos(instances.TILT)
    eye = np.array([0, -950, 900]) if oblique else np.array([0, 0, 1100])
    camera = np.array([[1, 0, 0], [0, -s, c], [0, -c, -s]]) if oblique else np.diag([1, -1, -1])
    p = (points - eye) @ camera
    z = p[:, 2]
    uv = p[:, :2] / np.maximum(z[:, None], 1)
    x, y = np.floor((uv + 0.5) * instances.SIZE).astype(int).T
    ok = (z > 0) & (x >= 0) & (y >= 0) & (x < instances.SIZE) & (y < instances.SIZE)
    ok &= np.sum((eye - points) * normals, axis=1) > 0
    native = np.where(ok, y * instances.SIZE + x, 0)
    observed = depth.ravel()[native]
    ok &= (observed > 0) & (abs(observed - z) <= 1.5)

    # Differential of perspective projection in an orthonormal tangent frame.
    def derivative(tangent):
        v = tangent @ camera
        return (v[..., :2] - uv * v[..., 2:]) * instances.SIZE / np.maximum(z[:, None], 1)

    a = derivative(axis)
    b = derivative(np.cross(normals, axis))
    aa, bb, ab = (np.sum(t, axis=1) for t in (a * a, b * b, a * b))
    scale = np.sqrt(np.maximum(0, (aa + bb - np.hypot(aa - bb, 2 * ab)) / 2))
    return native, np.where(ok & (scale >= 0.60), scale, 0)


def flatten(model, top, top_depth, side, side_depth):
    centre, axis, radius, lo, hi = model
    width = int(np.floor((hi - lo) * 2)) + 1
    height = int(np.ceil(4 * np.pi * radius))
    if width * height > 2_000_000:
        raise ValueError("grid")
    source = np.full((height, width), -1, np.int32)
    strip = np.full(source.shape, 127, np.uint8)
    direction = basis(axis)
    for start in range(0, height, 32):
        block = source[start : start + 32]
        y, x = np.indices(block.shape).reshape(2, -1)
        angle = np.pi - (start + y + 0.5) * 2 * np.pi / height
        normals = np.column_stack([np.cos(angle), np.sin(angle)]) @ direction
        points = centre + normals * radius + (lo + x[:, None] / 2) * axis
        best = np.zeros(len(x))
        for k, (image, depth) in enumerate(((top, top_depth), (side, side_depth))):
            native, scale = sample(points, normals, axis, depth, k)
            use = scale > best
            best[use] = scale[use]
            block.ravel()[use] = native[use] + k * image.size
            strip[start : start + 32].ravel()[use] = image.ravel()[native[use]]
    return strip, source


def complete(corners, source):
    x, y = np.floor(np.min(corners, axis=0)).astype(int)
    u, v = np.ceil(np.max(corners, axis=0)).astype(int)
    return bool(
        0 <= x < u < source.shape[1] and 0 <= y < v < source.shape[0] and np.all(source[y : v + 1, x : u + 1] >= 0)
    )


def infer(top, top_depth, side, side_depth):
    ids, base = instances.assign(top, top_depth, side, side_depth)
    assigned = base["assigned"].copy()
    trials = []
    strips = {}
    for group in range(1, int(ids.max()) + 1):
        y, x = np.nonzero(ids == group)
        x, y = x * instances.STRIDE, y * instances.STRIDE
        points = np.column_stack(instances.backproject(x, y, top_depth[y, x].astype(float), False))
        reason, stats, model = fit(points)
        trial = dict(group=group, reason=reason, **stats)
        trials.append(trial)
        if model is None:
            continue
        try:
            strip, source = flatten(model, top, top_depth, side, side_depth)
        except ValueError as exc:
            if str(exc) != "grid":
                raise
            trial["reason"] = "grid"
            continue
        read = decoder.decode(strip, None, None)
        strips[f"pixels_{group}"] = strip
        strips[f"source_{group}"] = source
        trial["read"] = read
        for code in read["codes"]:
            code["complete"] = complete(code["corners"], source)
            if code["complete"]:
                text = code["text"]
                assigned[text] = group if assigned.get(text, group) == group else 0
    return ids, dict(baseline=base, trials=trials, assigned=assigned), strips


def main():
    out = instances.ROOT / "unwrap"
    if out.resolve() != out:
        raise ValueError("linked output")
    out.mkdir()
    for index in range(28):
        top, top_depth, side, side_depth = instances.read_packet(instances.ROOT / "input" / f"{index:02d}.npz")
        ids, result, strips = infer(top, top_depth, side, side_depth)
        np.savez_compressed(out / f"{index:02d}.npz", ids=ids, **strips)
        (out / f"{index:02d}.json").write_text(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
