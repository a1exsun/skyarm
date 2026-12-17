"""Offline, zero-thickness triangular shell versus oriented cargo box. SI units."""

import argparse
import hashlib
import json
from itertools import product
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np


def dot(a, b):
    return np.einsum("...i,...i->...", a, b)


def winding(triangles, point):
    a, b, c = np.moveaxis(triangles - point, -2, 0)
    x, y, z = [np.sqrt(dot(v, v)) for v in (a, b, c)]
    angle = np.arctan2(dot(a, np.cross(b, c)), x * y * z + dot(a, b) * z + dot(b, c) * x + dot(c, a) * y)
    return angle.sum(axis=-1) / (2 * np.pi)


def intrusion(triangles, half):
    """13 separating axes, in box frame. Exclude tangency by a 1 nm inset."""
    h = half - 1e-9
    mask = np.all((triangles.min(axis=-2) <= h) & (triangles.max(axis=-2) >= -h), axis=-1)
    t = triangles[mask]
    a, b, c = t.transpose(1, 0, 2)
    normal = np.cross(b - a, c - a)
    keep = abs(dot(normal, a)) <= abs(normal) @ h
    for edge in (b - a, c - b, a - c):
        for axis in np.eye(3):
            v = np.cross(edge, axis)
            projection = np.einsum("nki,ni->nk", t, v)
            radius = abs(v) @ h
            keep &= (projection.min(axis=1) <= radius) & (projection.max(axis=1) >= -radius)
    mask[mask] = keep
    return mask


def distance(triangles, point):
    """Minimum point-to-triangle distance, testing face projections and edges."""
    a, b, c = triangles.transpose(1, 0, 2)
    normal = np.cross(b - a, c - a)
    inside = np.ones(len(a), bool)
    best = np.inf
    for start, end in ((a, b), (b, c), (c, a)):
        v = end - start
        w = point - start
        inside &= dot(np.cross(v, w), normal) >= 0
        t = np.clip(dot(w, v) / dot(v, v), 0, 1)
        best = min(best, np.linalg.norm(w - t[:, None] * v, axis=1).min())
    plane = abs(dot(normal, point - a)) / np.sqrt(dot(normal, normal))
    return float(min(best, plane[inside].min(initial=np.inf)))


def edge_evidence(triangles, half):
    """Partition the positive-y, positive-z long edge at triangle crossings."""
    a, b, c = triangles.transpose(1, 0, 2)
    normal = np.cross(b - a, c - a)
    p = half * np.array([-1, 1, 1])
    v = half - p
    den = dot(normal, v)
    u = np.divide(dot(normal, a - p), den, out=np.zeros(len(a)), where=abs(den) > 1e-16)
    points = p + u[:, None] * v
    mask = (u > 0) & (u < 1)
    for i, j in ((a, b), (b, c), (c, a)):
        mask &= dot(np.cross(j - i, points - i), normal) >= -1e-18
    cuts = sorted({0.0, 1.0, *map(float, u[mask])})
    outside = []
    for lo, hi in zip(cuts[:-1], cuts[1:], strict=True):
        mid = p + v * ((lo + hi) / 2)
        if abs(winding(triangles, mid)) < 0.5:
            outside.append(
                dict(
                    start=lo,
                    end=hi,
                    length_mm=(hi - lo) * v[0] * 1000,
                    midpoint_distance_mm=distance(triangles, mid) * 1000,
                )
            )
    return dict(
        corners=[float(winding(triangles, np.array(x) * half)) for x in product([-1, 1], repeat=3)],
        cuts={str(i): float(u[i]) for i in np.flatnonzero(mask)},
        outside=outside,
    )


def local(nodes, p, q):
    if np.max(abs(dot(q, q) - 1)) > 1e-8:
        raise ValueError("nonunit orientation")
    r = nodes - p[:, None]
    xyz = -q[:, None, 1:]
    turn = 2 * np.cross(xyz, r)
    return r + q[:, None, :1] * turn + np.cross(xyz, turn)


def box(tree):
    geoms = tree.findall(".//body[@name='cargo']/geom")
    sizes = np.array([np.fromstring(g.get("size"), sep=" ") for g in geoms])
    centers = np.array([np.fromstring(g.get("pos", "0 0 0"), sep=" ") for g in geoms])
    if not geoms or any(
        g.get("type") != "box" or {"quat", "euler", "axisangle", "xyaxes", "zaxis"} & set(g.keys()) for g in geoms
    ):
        raise ValueError("unsupported cargo")
    h = (centers + sizes).max(axis=0)
    if not np.allclose((centers - sizes).min(axis=0), -h, rtol=0, atol=1e-9) or not np.isclose(
        np.prod(sizes, axis=1).sum(), h.prod(), rtol=1e-8, atol=0
    ):
        raise ValueError("incomplete box")
    for i in range(len(geoms)):
        if np.any(np.all(abs(centers[i + 1 :] - centers[i]) < sizes[i + 1 :] + sizes[i] - 1e-9, axis=1)):
            raise ValueError("overlapping partition")
    return h


def scan(path):
    xml = path.with_suffix(".xml")
    tree = ET.parse(xml)
    half = box(tree)
    faces = np.fromstring(tree.find(".//flex").get("element"), sep=" ", dtype=int).reshape(-1, 3)
    edges = np.vstack([faces[:, [i, (i + 1) % 3]] for i in range(3)])
    if sorted(map(tuple, edges)) != sorted(map(tuple, edges[:, ::-1])) or len(set(map(tuple, edges))) != len(edges):
        raise ValueError("open shell")
    with np.load(path, allow_pickle=False) as d:
        j = list(d["body_names"]).index("cargo")
        times = d["t"]
        nodes = local(d["nodes"], d["xpos"][:, j], d["xquat"][:, j])
        contacts = d["contacts"]
        cargo_ids = [
            list(d["geom_names"]).index(g.get("name"))
            for g in tree.findall(".//body[@name='cargo']/geom")
            if g.get("name")
        ]
    dt = float(tree.find("option").get("timestep"))
    if (
        len(nodes) != len(times)
        or not np.isfinite(nodes).all()
        or not np.allclose(times, np.arange(len(times)) * dt, rtol=0, atol=1e-9)
    ):
        raise ValueError("bad frames")
    errors = {}
    center = []
    for start in range(0, len(nodes), 128):
        tri = nodes[start : start + 128, faces]
        hits = intrusion(tri, half)
        center.extend((np.flatnonzero(abs(winding(tri, np.zeros(3)) - 1) > 1e-5) + start).tolist())
        for frame in np.flatnonzero(hits.any(axis=1)):
            errors[int(start + frame)] = np.flatnonzero(hits[frame]).tolist()
    failures = sorted(set(errors) | set(center))
    intervals = []
    for i, ids in errors.items():
        if intervals and intervals[-1][1] + 1 == i and intervals[-1][2] == ids:
            intervals[-1][1] = i
        else:
            intervals.append([i, i, ids])
    summary = dict(
        steps=len(nodes),
        step_ms=dt * 1000,
        half_mm=(1000 * half).tolist(),
        first=failures[0] if failures else None,
        failed_steps=len(failures),
        center_errors=center,
        faces=sorted({f for hit in errors.values() for f in hit}),
        hits=intervals,
        sha256={},
    )
    for p in (xml, path):
        with p.open("rb") as f:
            summary["sha256"][p.name] = hashlib.file_digest(f, "sha256").hexdigest()
    frame = round(0.631 / dt)
    if frame < len(nodes):
        evidence = edge_evidence(nodes[frame, faces], half)
        c = contacts[(contacts[:, 0] == frame) & np.isin(contacts[:, 1:3], cargo_ids).any(axis=1)]
        evidence["contacts"] = [[int(max(x[3:5])), float(-x[5] * 1000)] for x in c if -1 in x[1:3]]
        summary["at631ms"] = evidence
    return summary


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("paths", type=Path, nargs="+")
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    for path in args.paths:
        r = scan(path)
        print(path, r["first"], r["failed_steps"], r["steps"], r["faces"], flush=True)
        (args.output / f"{path.parent.name}_{path.stem}.json").write_text(json.dumps(r, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
