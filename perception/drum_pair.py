"""Offline pairing and provenance audit. No decoding or prediction imports."""

import csv
import hashlib
import json
import pathlib
import sys

import numpy as np
from PIL import Image

from perception import drum_calibration as d
from perception import mixed_sensor as m

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE / "out/drum_pair"
BASE = "db07c1fe32bb3ee8bf52a2080ecb55d542ce525211e78e00fe80aa1104d074c3"
READS = "c3e55cd78156e4a6138d821faaf58adae10e32493041d94da13799ffc1a0e1c5"


def digest(path):
    if path.resolve() != path:
        raise ValueError("linked input")
    return hashlib.sha256(path.read_bytes()).digest()


def frozen():
    path = HERE / "drum_calibration.csv"
    if digest(path).hex() != BASE:
        raise ValueError("changed baseline")
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    records = [d.OUT / f"{i:02d}.json" for i in range(26)]
    if hashlib.sha256(b"".join(map(digest, records))).hexdigest() != READS:
        raise ValueError("changed readings")
    for i, (r, record) in enumerate(zip(rows, records, strict=True)):
        frame = d.OUT / f"{i:02d}.png"
        raw = json.loads(record.read_text())
        if (
            int(r["frame"]) != i
            or digest(frame).hex() != r["png_sha256"]
            or raw["texts"] != r["texts"].split()
            or raw["status"] != r["status"]
        ):
            raise ValueError("frame pairing")
        yield i, r, raw, frame


def reconstruct(r, texture):
    eye, forward, up = d.camera(int(r["angle"]))
    focal = float(r["focal"])
    if focal not in (1600.0, 4096.0):
        raise ValueError("focal")
    gray = np.full((m.N, m.N), 60, np.uint8)
    depth = np.zeros(gray.shape, np.uint16)
    texel = np.full(gray.shape, -1, np.int32)
    offsets = (np.arange(m.N) + 0.5 - m.N / 2) / focal
    for start in range(0, m.N, 32):
        rows = slice(start, start + 32)
        rays = np.broadcast_to(forward - offsets[rows, None, None] * up, (len(offsets[rows]), m.N, 3)).copy()
        rays[:, :, 2] = offsets
        z, uv = m.cylinder(eye, rays, d.R, d.HALF)
        valid = np.isfinite(z)
        depth[rows][valid] = np.rint(z[valid] * 1000).astype(np.uint16)
        gray[rows][valid] = 145
        ink = (np.abs(uv) < m.SIDE / 2).all(axis=-1)
        x, y = ((uv[ink] * [1, -1] / m.SIDE + 0.5) * 512).astype(int).T
        gray[rows][ink] = texture[y, x]
        texel[rows][ink] = y * 512 + x
    return gray, depth, texel


def prepare():
    path = m.DUAL / "audit/cells_47_2.png"
    if digest(path).hex() != d.DIGEST:
        raise ValueError("changed print")
    with Image.open(path) as im:
        original = np.asarray(im.convert("L"))
    out = ROOT / "input"
    private = ROOT / "audit"
    if ROOT.resolve() != ROOT:
        raise ValueError("linked output")
    ROOT.mkdir()
    out.mkdir()
    private.mkdir()
    hashes = []
    for i, r, _, frame in frozen():
        texture = np.full_like(original, 255) if r["kind"] == "blank" else original
        gray, depth, texel = reconstruct(r, texture)
        with Image.open(frame) as image:
            if image.mode != "L" or not np.array_equal(gray, np.asarray(image)):
                raise ValueError("gray mismatch")
        packet = out / f"{i:02d}.npz"
        values = dict(gray=gray, depth=depth, focal=np.array(float(r["focal"])))
        np.savez_compressed(packet, **values)
        with np.load(packet, allow_pickle=False) as data:
            if sorted(data.files) != sorted(values):
                raise ValueError("extra field")
            for key, value in values.items():
                if data[key].dtype != value.dtype or not np.array_equal(data[key], value):
                    raise ValueError("packet mismatch")
        material = private / f"{i:02d}.npy"
        np.save(material, texel, allow_pickle=False)
        hashes.append([digest(packet).hex(), digest(material).hex()])
    (private / "pairs.json").write_text(json.dumps(hashes))


def region(code, source, texel):
    x, y = np.floor(np.min(code["corners"], axis=0)).astype(int)
    u, w = np.ceil(np.max(code["corners"], axis=0)).astype(int)
    height, width = source.shape
    if not (0 <= x < u < width and 0 <= y < w < height):
        raise ValueError("candidate outside image")
    block = source[y : w + 1, x : u + 1]
    valid = block[block >= 0]
    material = texel.ravel()[valid]
    col = (material % 512 - 111) // 10
    row = (material // 512 - 121) // 10
    active = (col >= 4) & (col < 25) & (row >= 4) & (row < 25)
    return dict(
        text=code["text"],
        pixels=block.size,
        missing=block.size - len(valid),
        unique=len(np.unique(valid)),
        active=int(active.sum()),
        modules=len(np.unique((row * 29 + col)[active])),
    )


def audit():
    private = ROOT / "audit"
    pred = ROOT / "prediction"
    hashes = json.loads((private / "pairs.json").read_text())
    rows = []
    evidence = []
    for i, r, raw, _ in frozen():
        packet = ROOT / "input" / f"{i:02d}.npz"
        material = private / f"{i:02d}.npy"
        if hashes[i] != [digest(packet).hex(), digest(material).hex()]:
            raise ValueError("changed packet")
        result = json.loads((pred / f"{i:02d}.json").read_text())
        texel = np.load(material, allow_pickle=False)
        read = result.get("read", dict(codes=[], status="rejected", texts=[]))
        with np.load(packet, allow_pickle=False) as data, np.load(pred / f"{i:02d}.npz", allow_pickle=False) as arrays:
            gray, depth = data["gray"], data["depth"]
            if result["reason"] == "accepted":
                src, strip = arrays["source"], arrays["strip"]
                good = src >= 0
                if src.min() < -1 or src.max() >= gray.size or np.any(strip[~good] != 127):
                    raise ValueError("invalid source map")
                if np.any(depth.ravel()[src[good]] == 0) or not np.array_equal(strip[good], gray.ravel()[src[good]]):
                    raise ValueError("invalid source pixels")
            else:
                src = np.empty((0, 0), int)
            accepted = []
            for method, codes, source in (
                ("native", raw["codes"], np.arange(gray.size).reshape(gray.shape)),
                ("strip", read["codes"], src),
            ):
                for code in codes:
                    item = region(code, source, texel)
                    evidence.append(dict(frame=i, method=method, **item))
                    if method == "strip" and not item["missing"]:
                        accepted.append(code["text"])
            if accepted != result["accepted"]:
                raise ValueError("acceptance mismatch")
            combined = sorted(set(raw["texts"] + accepted))
            rows.append(
                dict(
                    frame=i,
                    kind=r["kind"],
                    focal=r["focal"],
                    angle=r["angle"],
                    native=r["status"],
                    native_texts=r["texts"],
                    fit=result["reason"],
                    rms=result["stats"].get("rms", ""),
                    strip=read["status"],
                    raw_texts=" ".join(read["texts"]),
                    accepted=" ".join(accepted),
                    combined=" ".join(combined),
                    supported=int((src >= 0).sum()),
                    missing=int((src < 0).sum()),
                    packet_sha256=hashes[i][0],
                )
            )
    for name, table in (("results", rows), ("sources", evidence)):
        with (ROOT / f"{name}.csv").open("x") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(table[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(table)


if __name__ == "__main__":
    {"prepare": prepare, "audit": audit}[sys.argv[1]]()
