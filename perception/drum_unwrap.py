"""Unwrap one anonymous native image with registered axial depth and public focal length."""

import json
import pathlib

import numpy as np

from perception import decoder, unwrap

ROOT = pathlib.Path(__file__).resolve().parent / "out/drum_pair"
SIZE = 1600


def sample(points, normals, axis, depth, focal):
    # In camera coordinates, x right, y up and z towards the viewer.
    camera = np.diag([1.0, -1.0, -1.0])
    p = points @ camera
    z = p[:, 2]
    uv = p[:, :2] / np.maximum(z[:, None], 1)
    x, y = np.floor(uv * focal + SIZE / 2).astype(int).T
    ok = (z > 0) & (x >= 0) & (y >= 0) & (x < SIZE) & (y < SIZE) & (np.sum(points * normals, axis=1) < 0)
    native = np.where(ok, y * SIZE + x, 0)
    observed = depth.ravel()[native]
    ok &= (observed > 0) & (abs(observed - z) <= 1.5)

    def derivative(tangent):
        v = tangent @ camera
        return (v[..., :2] - uv * v[..., 2:]) * focal / np.maximum(z[:, None], 1)

    a, b = derivative(axis), derivative(np.cross(normals, axis))
    aa, bb, ab = (np.sum(t, axis=1) for t in (a * a, b * b, a * b))
    scale = np.sqrt(np.maximum(0, (aa + bb - np.hypot(aa - bb, 2 * ab)) / 2))
    return np.where(ok & (scale >= 0.60), native, -1)


def flatten(model, gray, depth, focal):
    centre, axis, radius, lo, hi = model
    width = int(np.floor((hi - lo) * 2)) + 1
    height = int(np.ceil(4 * np.pi * radius))
    if width * height > 2_000_000:
        return None, None
    direction = unwrap.basis(axis)
    source = np.full((height, width), -1, np.int32)
    for start in range(0, height, 32):
        block = source[start : start + 32]
        y, x = np.indices(block.shape).reshape(2, -1)
        phase = np.pi - (start + y + 0.5) * 2 * np.pi / height
        normals = np.column_stack([np.cos(phase), np.sin(phase)]) @ direction
        points = centre + normals * radius + (lo + x[:, None] / 2) * axis
        block[:] = sample(points, normals, axis, depth, focal).reshape(block.shape)
    strip = np.full(source.shape, 127, np.uint8)
    ok = source >= 0
    strip[ok] = gray.ravel()[source[ok]]
    return strip, source


def infer(gray, depth, focal):
    y, x = np.nonzero(depth[::4, ::4])
    x, y = x * 4, y * 4
    z = depth[y, x].astype(float)
    points = np.column_stack([(x + 0.5 - SIZE / 2) * z / focal, (SIZE / 2 - y - 0.5) * z / focal, -z])
    reason, stats, model = unwrap.fit(points)
    result = dict(reason=reason, stats=stats, accepted=[])
    if model is None:
        return result, {}
    strip, source = flatten(model, gray, depth, focal)
    if strip is None:
        result["reason"] = "grid"
        return result, {}
    read = decoder.decode(strip, None, None)
    result["read"] = read
    for code in read["codes"]:
        if unwrap.complete(code["corners"], source):
            result["accepted"].append(code["text"])
    return result, dict(strip=strip, source=source)


def read_packet(path):
    if path.resolve() != path or path.parent != ROOT / "input":
        raise ValueError("invalid path")
    with np.load(path, allow_pickle=False) as packet:
        if sorted(packet.files) != ["depth", "focal", "gray"]:
            raise ValueError("invalid fields")
        gray, depth, focal = packet["gray"], packet["depth"], packet["focal"]
        if (
            gray.shape != (SIZE, SIZE)
            or gray.dtype != np.uint8
            or depth.shape != gray.shape
            or depth.dtype != np.uint16
        ):
            raise ValueError("invalid image")
        if (
            focal.shape != ()
            or focal.dtype != np.float64
            or not np.isfinite(focal)
            or float(focal) not in (1600.0, 4096.0)
        ):
            raise ValueError("invalid focal")
        return gray, depth, float(focal)


def main():
    out = ROOT / "prediction"
    if out.resolve() != out:
        raise ValueError("linked path")
    out.mkdir()
    for index in range(26):
        gray, depth, focal = read_packet(ROOT / "input" / f"{index:02d}.npz")
        result, arrays = infer(gray, depth, focal)
        np.savez_compressed(out / f"{index:02d}.npz", **arrays)
        (out / f"{index:02d}.json").write_text(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
