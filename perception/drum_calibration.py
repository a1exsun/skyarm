"""Offline isolated cylinder calibration. No motion, station, cropping or unwrapping."""

import csv
import hashlib
import json
import pathlib

import numpy as np
from PIL import Image

from perception import mixed_sensor as m
from perception import visibility as v

OUT = pathlib.Path(__file__).resolve().parent / "out/drum_calibration"
R = 0.030
DIST = 1.10
HALF = 0.210
ANGLES = (0, 10, -10, 20, -20, 30, -30, 40, -40, 60, -60)
FOCALS = (1600, 4096)
DIGEST = "e939ffc5dedbf2f5ab6809b2461a72e663adb6c97f5be182d7ca2814f6ac14c9"


def camera(angle):
    s, c = np.sin(np.radians(angle)), np.cos(np.radians(angle))
    outward = np.array([s, c, 0.0])
    return (DIST + R) * outward, -outward, np.array([c, -s, 0.0])


def capture(angle, focal, texture):
    """All native rays in bounded row blocks. The separate first-hit map is audit-only."""
    eye, forward, up = camera(angle)
    gray = np.full((m.N, m.N), 60, np.uint8)
    texel = np.full(gray.shape, -1, np.int32)
    offsets = (np.arange(m.N) + 0.5 - m.N / 2) / focal
    for start in range(0, m.N, 32):
        rows = slice(start, start + 32)
        rays = np.broadcast_to(forward - offsets[rows, None, None] * up, (len(offsets[rows]), m.N, 3)).copy()
        rays[:, :, 2] = offsets
        depth, uv = m.cylinder(eye, rays, R, HALF)
        gray[rows][np.isfinite(depth)] = 145
        paper = (np.abs(uv) < m.SIDE / 2).all(axis=-1)
        x, y = ((uv[paper] * [1, -1] / m.SIDE + 0.5) * 512).astype(int).T
        gray[rows][paper] = texture[y, x]
        texel[rows][paper] = y * 512 + x
    return gray, texel


def project(angle, focal, uv):
    """Exact projection of fixed material coordinates, with a separate front-facing flag."""
    u, b = uv[..., 0], uv[..., 1] / R - np.radians(angle)
    depth = DIST + R - R * np.cos(b)
    xy = m.N / 2 + focal * np.stack([u, -R * np.sin(b)], axis=-1) / depth[..., None]
    return xy, (DIST + R) * np.cos(b) > R


def outline(angle, focal, bottom, top, half_width):
    # Extrema along a circular arc occur at the radial meridian, tangencies or endpoints.
    tangent = np.arccos(R / (DIST + R))
    turns = [np.radians(angle) + k * np.pi for k in (-1, 0, 1)]
    candidates = [bottom, top, *[np.clip(R * (t + a), bottom, top) for t in turns for a in (0, tangent, -tangent)]]
    uv = np.column_stack([np.full(len(candidates), half_width), candidates])
    xy, front = project(angle, focal, uv)
    return bool(np.any((xy < 0) | (xy >= m.N))), bool(not front.all())


def metrics(angle, focal, texel):
    y, x = np.nonzero(texel >= 0)
    cells = v.module(texel[y, x])
    keep = cells >= 0
    ids = cells[keep]
    area = np.bincount(ids, minlength=841)

    def occupied(coord):
        pairs = np.unique(ids * m.N + coord[keep])
        return np.bincount(pairs // m.N, minlength=841)

    rows, cols = occupied(y), occupied(x)
    corners = v.CENTRES[:, None, :] + v.PITCH / 2 * np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
    xy, front = project(angle, focal, corners)
    edges = np.linalg.norm(xy - np.roll(xy, 1, axis=1), axis=-1).min(axis=1)
    edges[~front.all(axis=1)] = 0
    paper_clip, paper_back = outline(angle, focal, -m.SIDE / 2, m.SIDE / 2, m.SIDE / 2)
    result = dict(cylinder_clip=focal * HALF / DIST >= m.N / 2, paper_clip=paper_clip, paper_back=paper_back)
    for name, mask in (("core", v.CORE), ("quiet", ~v.CORE)):
        points = corners[mask].reshape(-1, 2)
        clip, back = outline(angle, focal, points[:, 1].min(), points[:, 1].max(), points[:, 0].max())
        for key, value in dict(
            hit=int((area[mask] > 0).sum()),
            min_area=int(area[mask].min()),
            min_rows=int(rows[mask].min()),
            min_cols=int(cols[mask].min()),
            min_edge=round(float(edges[mask].min()), 4),
            clip=clip,
            back=back,
        ).items():
            result[f"{name}_{key}"] = value
    return result


def run():
    path = m.DUAL / "audit/cells_47_2.png"
    if path.resolve() != path or hashlib.sha256(path.read_bytes()).hexdigest() != DIGEST:
        raise ValueError("frozen print changed")
    original = v.paper(path)
    blank = np.full_like(original, 255)
    jobs = [(f, a, "marked") for f in FOCALS for a in ANGLES]
    jobs.extend((f, a, kind) for f in FOCALS for a, kind in ((0, "blank"), (180, "back")))
    if OUT.resolve() != OUT:
        raise ValueError("linked output")
    OUT.mkdir()
    (OUT / "plan.json").write_text(json.dumps(jobs))
    with (OUT / "results.csv").open("x") as stream:
        for i, (focal, angle, kind) in enumerate(jobs):
            texture = blank if kind == "blank" else original
            gray, texel = capture(angle, focal, texture)
            read = m.decode_pixels(gray)
            image = OUT / f"{i:02d}.png"
            Image.fromarray(gray).save(image)
            (OUT / f"{i:02d}.json").write_text(json.dumps(read))
            row = dict(
                frame=i,
                kind=kind,
                focal=focal,
                angle=angle,
                status=read["status"],
                texts=" ".join(read["texts"]),
                errors=len(read["errors"]),
                ms=read["ms"],
                correct=read["texts"] == ([m.CODES["drum"]] if kind == "marked" else []),
                **metrics(angle, focal, texel),
                png_sha256=hashlib.sha256(image.read_bytes()).hexdigest(),
            )
            if i == 0:
                writer = csv.DictWriter(stream, fieldnames=list(row), lineterminator="\n")
                writer.writeheader()
            writer.writerow(row)
            stream.flush()
            print(i, angle, read["status"], flush=True)


if __name__ == "__main__":
    run()
