"""Fixed calibration, whole-frame pixel processing. No plant or previous read inputs."""

import hashlib
import io
import json
from pathlib import Path

import numpy as np
from PIL import Image

from perception import decoder

PUBLIC = Path("perception/out/under_scan/public")
OUT = Path("perception/out/under_rectify")
W, H, F = 2880, 1024, 13200.0
EYE = np.array([300.0, -402.0, 1.0])
FORWARD = np.array([0.0, 402.0, 124.0]) / np.hypot(402.0, 124.0)
CAM = np.array([[1.0, 0.0, 0.0], np.cross([1.0, 0.0, 0.0], FORWARD), FORWARD])


def mapping():
    corners = np.array([[x / F, y / F, 1.0] for x in (-W / 2, W / 2) for y in (-H / 2, H / 2)])
    rays = corners @ CAM
    if np.min(rays[:, 2]) <= 0:
        raise ValueError("unbounded footprint")
    points = (EYE + rays * (124 / rays[:, 2:]))[:, :2] * 10
    start = np.floor(points.min(axis=0)).astype(int)
    width, height = np.ceil(points.max(axis=0)).astype(int) - start
    if width * height > 1500000:
        raise ValueError("mapping budget")
    source = np.full((height, width), -1, dtype=np.int32)
    x = (np.arange(width) + start[0] + 0.5) / 10 - EYE[0]
    for row in range(0, height, 32):
        block = source[row : row + 32]
        y = (np.arange(len(block))[:, None] + row + start[1] + 0.5) / 10 - EYE[1]
        z = FORWARD[1] * y + FORWARD[2] * 124
        u = np.floor(W / 2 + F * x / z).astype(int)
        v = np.floor(H / 2 - F * (CAM[1, 1] * y + CAM[1, 2] * 124) / z).astype(int)
        block[:] = np.where((u >= 0) & (u < W) & (v >= 0) & (v < H), v * W + u, -1)
    return source, start.tolist()


def stretch(gray):
    lo, hi = int(gray.min()), int(gray.max())
    if hi == lo:
        return gray
    lut = np.rint((np.arange(256) - lo) * 255 / (hi - lo)).clip(0, 255).astype(np.uint8)
    return lut[gray]


def rectify(gray, source):
    result = gray.ravel()[source]
    result[source < 0] = 127
    return result


def supported(corners, source):
    xy = np.asarray(corners)
    x, y = np.floor(xy.min(axis=0)).astype(int)
    right, bottom = np.ceil(xy.max(axis=0)).astype(int)
    h, w = source.shape
    return bool(0 <= x <= right < w and 0 <= y <= bottom < h and (source[y : bottom + 1, x : right + 1] >= 0).all())


def infer(rgb, source):
    gray = np.asarray(Image.fromarray(rgb).convert("L"))
    light = stretch(gray)
    outputs = {}
    for name in ("light", "plane", "both"):
        pixels = light if name == "light" else rectify(gray if name == "plane" else light, source)
        read = decoder.decode(pixels, 0, "under")
        outputs[name] = dict(
            sha256=hashlib.sha256(pixels).hexdigest(),
            read=read,
            accepted=[c["text"] for c in read["codes"] if name == "light" or supported(c["corners"], source)],
        )
    return outputs


def main():
    source, start = mapping()
    OUT.mkdir()
    np.save(OUT / "source.npy", source, allow_pickle=False)
    (OUT / "grid.json").write_text(
        json.dumps(dict(start=start, shape=source.shape, sha256=hashlib.sha256(source).hexdigest()))
    )
    with (OUT / "reads.jsonl").open("x") as stream:
        for i in reversed(range(5)):
            path = PUBLIC / f"{i:02}.png"
            if path.resolve() != path.absolute() or path.stat().st_size > 10 * 2**20:
                raise ValueError("invalid source")
            raw = path.read_bytes()
            with Image.open(io.BytesIO(raw)) as image:
                if image.mode != "RGB" or image.size != (W, H) or image.format != "PNG":
                    raise ValueError("not a native frame")
                rgb = np.array(image)
            record = dict(sha256=hashlib.sha256(raw).hexdigest(), runs=infer(rgb, source))
            print(json.dumps(record, allow_nan=False), file=stream)


if __name__ == "__main__":
    main()
