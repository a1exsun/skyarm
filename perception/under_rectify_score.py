"""Offline provenance check, independent of the estimator."""

import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path("perception/out/under_rectify")
BASE = Path("perception/out/under_scan")


def pinned(path, digest):
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError("changed evidence")
    return data


def verify(source):
    if source.shape != (1126, 1050) or source.dtype != np.int32:
        raise ValueError("grid")
    # Direct rational form of the fixed plane-to-camera map in tenths of mm.
    x = np.arange(1050) - 524.5
    for row in range(0, 1126, 32):
        part = source[row : row + 32]
        y = np.arange(len(part))[:, None] + row + 3528.5
        denom = 402 * y + 124 * 1240
        u = np.floor(1440 + 13200 * x * np.hypot(402, 124) / denom)
        v = np.floor(512 + 13200 * (124 * y - 402 * 1240) / denom)
        expected = np.where((u >= 0) & (u < 2880) & (v >= 0) & (v < 1024), v * 2880 + u, -1)
        np.testing.assert_array_equal(part, expected)


def provenance(code, source):
    xy = np.array(code["corners"])
    x, y = np.floor(xy.min(axis=0)).astype(int)
    a, b = np.ceil(xy.max(axis=0)).astype(int)
    h, w = source.shape if source is not None else (1024, 2880)
    if not 0 <= x <= a < w or not 0 <= y <= b < h:
        return dict(valid=False)
    if source is None:
        return dict(valid=True, unique=int((a - x + 1) * (b - y + 1)), corners=code["corners"])
    sub = source[y : b + 1, x : a + 1]
    if sub.min() < 0:
        return dict(valid=False)
    ij = np.rint(xy).astype(int)
    offsets = source[ij[:, 1], ij[:, 0]]
    return dict(
        valid=True, unique=int(np.unique(sub).size), corners=np.column_stack((offsets % 2880, offsets // 2880)).tolist()
    )


def verdict(texts, expected):
    if len(texts) > 1:
        return "conflict"
    if not texts:
        return "miss" if expected else "negative"
    if not expected:
        return "false_positive"
    return "correct" if texts == [expected] else "wrong"


def main():
    baseline = json.loads(
        pinned(Path("perception/under_scores.json"), "a0f6a8ef5c20f55720b3e78cb0e851296c3517644b0a9204e9f5fe3dc4b3076d")
    )
    original = list(
        map(
            json.loads,
            pinned(
                BASE / "predictions.jsonl", "859e4822d3dc7fedd400086d73efa5b6f7e827521a8bcd9d079f6bcda8808843"
            ).splitlines(),
        )
    )
    source = np.load(ROOT / "source.npy", allow_pickle=False)
    verify(source)
    grid = json.loads((ROOT / "grid.json").read_text())
    if grid != {"start": [2475, -492], "shape": [1126, 1050], "sha256": hashlib.sha256(source).hexdigest()}:
        raise ValueError("source manifest")
    rows = []
    raw = (ROOT / "reads.jsonl").read_bytes()
    for i, (prior, read, record) in enumerate(
        zip(baseline, reversed(original), reversed(list(map(json.loads, raw.splitlines()))), strict=True)
    ):
        path = BASE / "public" / f"{i:02}.png"
        pinned(path, read["sha256"])
        if (
            read != prior["read"]
            or read["sha256"] != record["sha256"]
            or set(record["runs"]) != {"light", "plane", "both"}
        ):
            raise ValueError("unpaired predictions")
        with Image.open(path) as image:
            gray = np.asarray(image.convert("L"))
        low, high = map(int, (gray.min(), gray.max()))
        lut = (
            np.array([round((k - low) * 255 / (high - low)) if high > low else k for k in range(256)])
            .clip(0, 255)
            .astype(np.uint8)
        )
        runs = record["runs"]
        runs["native"] = dict(read=read, accepted=read["texts"])
        union = set()
        for name, item in runs.items():
            index = source if name in ("plane", "both") else None
            pixels = lut[gray] if name in ("light", "both") else gray
            if index is not None:
                pixels = np.where(index >= 0, pixels.ravel()[index], np.uint8(127))
            if name != "native" and item["sha256"] != hashlib.sha256(pixels).hexdigest():
                raise ValueError("changed pixels")
            codes = item["read"]["codes"]
            item["sources"] = [provenance(c, index) for c in codes]
            if item["accepted"] != [c["text"] for c, p in zip(codes, item["sources"], strict=True) if p["valid"]]:
                raise ValueError("unsupported detection")
            union.update(item["accepted"])
            item["result"] = verdict(sorted(set(item["accepted"])), prior["expected"])
        rows.append(
            dict(
                **record,
                expected=prior["expected"],
                union=sorted(union),
                result=verdict(sorted(union), prior["expected"]),
            )
        )
    with (ROOT / "scores.json").open("x") as stream:
        print(json.dumps(dict(grid=grid, reads=hashlib.sha256(raw).hexdigest(), rows=rows), indent=2), file=stream)


if __name__ == "__main__":
    main()
