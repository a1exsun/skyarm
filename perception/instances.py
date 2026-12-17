"""Single-trigger instance attribution from registered public camera measurements."""

import json
import pathlib

import numpy as np

from perception import decoder

ROOT = pathlib.Path(__file__).resolve().parent / "out/dual"
SIZE = 1600
STRIDE = 4
TILT = np.radians(42)


def components(depth):
    """Four connected neighbours, with an axial depth discontinuity gate."""
    d = depth[::STRIDE, ::STRIDE].astype(int)
    y = (SIZE / 2 - 0.5 - np.arange(d.shape[0]) * STRIDE)[:, None] * d / SIZE
    keep = (d > 0) & (d <= 1096) & (abs(y) < 348)
    ids = np.zeros_like(d, dtype=np.int32)
    serial = 0
    h, w = d.shape
    for i, j in zip(*np.nonzero(keep), strict=True):
        if not keep[i, j]:
            continue
        stack = [(int(i), int(j))]
        keep[i, j] = False
        points = []
        while stack:
            a, b = stack.pop()
            points.append((a, b))
            for r, c in ((a - 1, b), (a + 1, b), (a, b - 1), (a, b + 1)):
                if 0 <= r < h and 0 <= c < w and keep[r, c] and abs(d[r, c] - d[a, b]) <= 8:
                    keep[r, c] = False
                    stack.append((r, c))
        if len(points) >= 100:
            serial += 1
            ids[tuple(np.array(points).T)] = serial
    return ids


def backproject(x, y, d, oblique):
    # Coordinates in mm relative to the belt centre below the overhead camera.
    right = (x + 0.5 - SIZE / 2) * d / SIZE
    up = (SIZE / 2 - y - 0.5) * d / SIZE
    if oblique:
        s, c = np.sin(TILT), np.cos(TILT)
        return right, -950 + c * d + s * up, 900 - s * d + c * up
    return right, up, 1100 - d


def vote(corners, depth, oblique, top_depth, ids):
    a, b, c, d = np.asarray(corners, float)
    s, t = np.meshgrid(np.linspace(0.2, 0.8, 5), np.linspace(0.2, 0.8, 5))
    u, v = s.reshape(-1, 1), t.reshape(-1, 1)
    x, y = np.floor((1 - v) * ((1 - u) * a + u * b) + v * ((1 - u) * d + u * c)).astype(int).T
    inside = (x >= 0) & (x < SIZE) & (y >= 0) & (y < SIZE)
    x, y = x[inside], y[inside]
    dist = depth[y, x].astype(float)
    wx, wy, wz = backproject(x, y, dist, oblique)
    z = 1100 - wz
    scale = SIZE / np.maximum(z, 1)
    j = np.rint((SIZE / 2 - 0.5 + wx * scale) / STRIDE).astype(int)
    i = np.rint((SIZE / 2 - 0.5 - wy * scale) / STRIDE).astype(int)
    ok = (dist > 0) & (z > 0) & (i >= 0) & (i < ids.shape[0]) & (j >= 0) & (j < ids.shape[1])
    i, j = i[ok], j[ok]
    close = abs(top_depth[i * STRIDE, j * STRIDE] - z[ok]) <= 10
    counts = np.bincount(ids[i[close], j[close]], minlength=1)
    counts[0] = 0
    return int(counts.argmax()) if counts.max() >= 20 else 0


def assign(top, top_depth, side, side_depth):
    reads = [decoder.decode(top, None, None), decoder.decode(side, None, None)]
    ids = components(top_depth)
    votes = {}
    for oblique, read in enumerate(reads):
        for code in read["codes"]:
            code["instance"] = vote(code["corners"], side_depth if oblique else top_depth, oblique, top_depth, ids)
            votes.setdefault(code["text"], set()).add(code["instance"])
    result = {text: min(groups) if len(groups) == 1 else 0 for text, groups in votes.items()}
    return ids, dict(reads=reads, assigned=result)


def read_packet(path):
    if ROOT.resolve() != ROOT or path.resolve() != path or path.parent != ROOT / "input":
        raise ValueError("linked or foreign packet")
    keys = ("top", "top_depth", "side", "side_depth")
    with np.load(path, allow_pickle=False) as packet:
        if sorted(packet.files) != sorted(keys):
            raise ValueError("unexpected input")
        arrays = tuple(packet[k] for k in keys)
        for image, kind in zip(arrays, (np.uint8, np.uint16) * 2, strict=True):
            if image.shape != (SIZE, SIZE) or image.dtype != kind:
                raise ValueError("invalid image")
        return arrays


def main():
    if ROOT.resolve() != ROOT:
        raise ValueError("linked root")
    out = ROOT / "prediction"
    out.mkdir()
    for index in range(28):
        top, top_depth, side, side_depth = read_packet(ROOT / "input" / f"{index:02d}.npz")
        ids, result = assign(top, top_depth, side, side_depth)
        np.save(out / f"{index:02d}.npy", ids, allow_pickle=False)
        (out / f"{index:02d}.json").write_text(json.dumps(result))


if __name__ == "__main__":
    main()
