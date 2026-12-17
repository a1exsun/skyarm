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


def fit_shape(nodes):
    """Best proper alignment to the first material positions, even for planar inputs."""
    rel = nodes - nodes.mean(axis=1, keepdims=True)
    u, _, vt = np.linalg.svd(rel.transpose(0, 2, 1) @ rel[0])
    u[:, :, -1] *= np.linalg.det(u @ vt)[:, None]
    R = u @ vt
    diff = rel @ R - rel[0]
    return np.sqrt(dot(diff, diff).mean(axis=1)) * 1000, R


def bend(nodes, faces):
    """Separate curvature from in-plane strain, translation and rotation."""
    if len(nodes) == 0 or not np.isfinite(nodes).all():
        raise ValueError("empty or invalid material trace")
    rel = nodes - nodes.mean(axis=1, keepdims=True)
    _, s, vt = np.linalg.svd(rel, full_matrices=False)
    if np.any(s[:, 1] < 1e-10):
        raise ValueError("collapsed sheet")
    z = np.einsum("tki,ti->tk", rel, vt[:, -1]) * 1000
    adjacent = []
    edges = {}
    for i, face in enumerate(faces):
        for a, b in zip(face, np.roll(face, 1), strict=True):
            pair = tuple(sorted((a, b)))
            if pair in edges:
                adjacent.append((edges[pair], i))
            edges[pair] = i
    if not adjacent:
        raise ValueError("no hinges")
    a, b, c = (nodes[:, faces[:, j]] for j in range(3))
    n = np.cross(b - a, c - a)
    area2 = np.linalg.norm(n, axis=2)
    if np.any(area2 < 1e-12):
        raise ValueError("degenerate face")
    n /= area2[:, :, None]
    i, j = np.array(adjacent).T
    cos = dot(n[:, i], n[:, j])
    angles = np.degrees(np.arccos(np.clip(cos, -1, 1)))
    i, j = np.array(list(edges)).T
    length = np.linalg.norm(nodes[:, i] - nodes[:, j], axis=2)
    rms, _ = fit_shape(nodes)
    return dict(
        plane_rms_mm=np.sqrt(np.mean(z * z, axis=1)),
        span_mm=np.ptp(z, axis=1),
        shape_rms_mm=rms,
        angle_change_deg=abs(angles - angles[0]).max(axis=1),
        strain_pct=100 * abs(length / length[0] - 1).max(axis=1),
    )


def segment_triangle(p, q, tri):
    """Proper intersection. Used for initial clearance, alongside feature distances."""
    a, b, c = tri.transpose(1, 0, 2)
    n = np.cross(b - a, c - a)
    v = q - p
    den = dot(n, v)
    t = np.divide(dot(n, a - p), den, out=np.zeros_like(den), where=abs(den) > 1e-16)
    hit = p + t[:, None] * v
    ok = (t > 0) & (t < 1)
    for x, y in ((a, b), (b, c), (c, a)):
        ok &= dot(np.cross(y - x, hit - x), n) >= -1e-18
    return ok


def clearance(first, second):
    """Distance of two triangle soups at initial pose before subtracting collision radii."""

    def edges(tri):
        return np.concatenate([tri[:, [i, (i + 1) % 3]] for i in range(3)], axis=0)

    best = np.inf
    for a, b in ((first, second), (second, first)):
        for p in np.unique(a.reshape(-1, 3), axis=0):
            best = min(best, distance(b, p))
        for p, q in edges(a):
            if segment_triangle(p, q, b).any():
                return 0.0
    # Remaining minimum may lie in the interiors of two skew edges.
    c, d = edges(second).transpose(1, 0, 2)
    v = d - c
    for a, b in edges(first):
        u = b - a
        n = np.cross(u, v)
        denom = dot(n, n)
        valid = denom > 1e-24
        x = dot(np.cross(c - a, v), n)
        y = dot(np.cross(c - a, u), n)
        valid &= (x >= 0) & (x <= denom) & (y >= 0) & (y <= denom)
        if valid.any():
            best = min(best, (abs(dot(c - a, n)[valid]) / np.sqrt(denom[valid])).min())
    return float(best)


def crossed(outer, inner, outer_faces, inner_faces):
    """Center-surface intersections only, independent of the recorded contact distances."""
    hits = []
    for start in range(0, len(inner), 32):
        shell = outer[start : start + 32, outer_faces]
        sheet = inner[start : start + 32, inner_faces]
        bad = abs(winding(shell, inner[start : start + 32, 0, None, None, :]) - 1) > 1e-5
        low, high = shell.min(axis=2), shell.max(axis=2)
        lo, hi = sheet.min(axis=2), sheet.max(axis=2)
        mask = np.ones((len(shell), len(outer_faces), len(inner_faces)), bool)
        for k in (2, 0, 1):
            mask &= (low[:, :, None, k] <= hi[:, None, :, k]) & (high[:, :, None, k] >= lo[:, None, :, k])
        frame, x, y = np.nonzero(mask)
        if len(frame):
            a, b = shell[frame, x], sheet[frame, y]
            for src, dst in ((a, b), (b, a)):
                for i in range(3):
                    found = segment_triangle(src[:, i], src[:, (i + 1) % 3], dst)
                    bad[frame[found]] = True
        hits.extend((np.flatnonzero(bad) + start).tolist())
    return hits


def layer_scan(path):
    xml = path.with_suffix(".xml")
    tree = ET.parse(xml)
    meshes = tree.findall(".//flex")
    if [m.get("name") for m in meshes] != ["outer", "inner"]:
        raise ValueError("unexpected flex order")
    first, second = [np.fromstring(m.get("element"), sep=" ", dtype=int).reshape(-1, 3) for m in meshes]
    r, s = [float(m.get("radius")) for m in meshes]
    with np.load(path, allow_pickle=False) as data:
        nodes = data["nodes"]
        t = data["t"]
        contacts = data["contacts"]
        speed = data["speed"]
        names = list(data["body_names"])
        pos = data["xpos"]
        quat = data["xquat"]
    if not np.allclose(t, np.arange(len(t)) * 0.0005, atol=1e-9, rtol=0) or not np.all(speed == 0.5):
        raise ValueError("clock or belt")
    if nodes.shape != (3000, 105, 3) or len(t) != len(nodes) or not np.isfinite(contacts).all():
        raise ValueError("invalid sample count or contacts")
    outer, inner = nodes[:, :70], nodes[:, 70:]
    for mesh, points in zip(meshes, (outer, inner), strict=True):
        ids = [names.index(k) for k in mesh.get("body").split()]
        if len(ids) == 1:
            coords = local(points, pos[:, ids[0]], quat[:, ids[0]])
            ref = np.fromstring(mesh.get("vertex"), sep=" ").reshape(-1, 3)
        else:
            coords = points
            ref = pos[:, ids]
        if not np.allclose(coords, ref, rtol=0, atol=1e-9):
            raise ValueError("material track mismatch")
    gap = clearance(outer[0, first], inner[0, second]) - r - s
    outer_rms, R = fit_shape(outer)
    rel = inner.mean(axis=1) - outer.mean(axis=1)
    local_rel = np.einsum("ti,tij->tj", rel, R)
    metrics = bend(inner, second)
    metrics["slip_mm"] = np.linalg.norm(local_rel - local_rel[0], axis=1) * 1000
    metrics["outer_rms_mm"] = outer_rms
    peak = int(metrics["plane_rms_mm"].argmax())
    ridge = inner.mean(axis=1)[:, 0]
    first_contact = contacts[contacts[:, 0] == 0]
    errors = crossed(outer, inner, first, second)
    reaches = np.flatnonzero(ridge >= 0.15)
    i = int(np.argmin(abs(ridge + 0.035)))
    if not ridge.min() <= -0.035 <= ridge.max():
        raise ValueError("missing common station")
    result = dict(
        frames=len(t),
        gap_mm=1000 * gap,
        initial_clear=bool(gap > 0 and not (first_contact[:, 5] < 0).any() and 0 not in errors),
        before={k: v[200:400].mean() for k, v in metrics.items()},
        rigid_inner=len(meshes[1].get("body").split()) == 1,
        peak_contact_frame=int(contacts[contacts[:, 5].argmin(), 0]),
        intersections=errors,
        outer_mm=((np.ptp(outer[0], axis=0) + 2 * r) * 1000).tolist(),
        inner_mm=((np.ptp(inner[0], axis=0) + 2 * s) * 1000).tolist(),
        mass_g=sum(float(b.get("mass")) for b in tree.findall(".//inertial")) * 1000,
        initial_contacts=len(first_contact),
        peak_overlap_mm=-1000 * contacts[:, 5].min(),
        peak_time_s=t[peak],
        station_time_s=t[i],
        station_x_mm=1000 * ridge[i],
        end_x_mm=1000 * ridge[-1],
        arrival_s=t[reaches[0]] if len(reaches) else None,
        peak_x_mm=ridge[peak] * 1000,
        peak={k: v[peak] for k, v in metrics.items()},
        maximum={k: v.max() for k, v in metrics.items()},
        station={k: v[i] for k, v in metrics.items()},
        last={k: v[-1] for k, v in metrics.items()},
        sha256={},
    )
    for p in (xml, path):
        with p.open("rb") as f:
            result["sha256"][p.name] = hashlib.file_digest(f, "sha256").hexdigest()
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--layers", action="store_true")
    parser.add_argument("output", type=Path)
    parser.add_argument("paths", type=Path, nargs="+")
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    for path in args.paths:
        if args.layers:
            r = layer_scan(path)
            print(path, r["gap_mm"], r["peak"], len(r["intersections"]))
        else:
            r = scan(path)
            print(path, r["first"], r["failed_steps"], r["steps"], r["faces"], flush=True)
        (args.output / f"{path.parent.name}_{path.stem}.json").write_text(json.dumps(r, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
