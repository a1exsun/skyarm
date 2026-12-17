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
    return float(point_face(triangles, point).min())


def point_face(triangles, point):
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
        best = np.minimum(best, np.linalg.norm(w - t[:, None] * v, axis=1))
    plane = abs(dot(normal, point - a)) / np.sqrt(dot(normal, normal))
    return np.minimum(best, np.where(inside, plane, np.inf))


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


def nearest_pair(left, right):
    """Evaluate all triangle pairs, including shared-edge ties. Coordinates in mm."""
    a, b = left.repeat(len(right), axis=0), np.tile(right, (len(left), 1, 1))
    best = np.full(len(a), np.inf)

    def update(d):
        np.minimum(best, d, out=best)

    for src, dst in ((a, b), (b, a)):
        x, y, z = dst.transpose(1, 0, 2)
        n = np.cross(y - x, z - x)
        for i in range(3):
            p = src[:, i]
            inside = np.ones(len(a), bool)
            for start, end in ((x, y), (y, z), (z, x)):
                v = end - start
                w = p - start
                inside &= dot(np.cross(v, w), n) >= 0
                scale = np.clip(dot(v, w) / dot(v, v), 0, 1)
                diff = w - scale[:, None] * v
                update(dot(diff, diff))
            update(np.where(inside, dot(p - x, n) ** 2 / dot(n, n), np.inf))
            best[segment_triangle(p, src[:, (i + 1) % 3], dst)] = 0
    for i, j in product(range(3), repeat=2):
        p, q = a[:, i], b[:, j]
        u, v = a[:, (i + 1) % 3] - p, b[:, (j + 1) % 3] - q
        normal = np.cross(u, v)
        den = dot(normal, normal)
        m = dot(np.cross(q - p, v), normal)
        n = dot(np.cross(q - p, u), normal)
        ok = (den > 1e-24) & (m >= 0) & (m <= den) & (n >= 0) & (n <= den)
        update(np.divide(dot(q - p, normal) ** 2, den, out=np.full(len(a), np.inf), where=ok))
    return np.sqrt(best.reshape(len(left), len(right)))


def frame_info(nodes, faces, radii, record, indices):
    outer, inner = [nodes[f] for f in faces]
    i, j = indices
    gaps = nearest_pair(outer, inner)
    p = record[7:] * 1000
    return dict(
        global_mm=gaps.min(),
        global_pairs=np.argwhere(gaps <= gaps.min() + 1e-8).tolist(),
        global_overlap_mm=sum(radii) - gaps.min(),
        pair_mm=gaps[i, j],
        pair_overlap_mm=sum(radii) - gaps[i, j],
        shared_mm=nearest_pair(outer[[i]], outer[[j]])[0, 0],
        point_mm=p.tolist(),
        point_to_outer_i=distance(outer[[i]], p),
        point_to_outer_j=distance(outer[[j]], p),
        point_to_inner_j=distance(inner[[j]], p),
        point_to_inner_min=distance(inner, p),
    )


def fingerprints(*files):
    hashes = {}
    for p in files:
        with p.open("rb") as f:
            hashes[p.name] = hashlib.file_digest(f, "sha256").hexdigest()
    return hashes


def checked_indices(values, limits):
    if len(values) != len(limits) or not all(
        np.isfinite(x) and 0 <= x < limit and x == int(x) for x, limit in zip(values, limits, strict=True)
    ):
        raise ValueError("invalid contact index")
    return tuple(int(x) for x in values)


def match_trace(raw, extra):
    for key, a in raw.items():
        b = extra[key]
        if a.dtype != b.dtype or not np.array_equal(a, b):
            raise ValueError(f"witness differs at {key}")


def identity_check(witness, d, result, tree, layers, ids):
    xml = witness.with_suffix(".xml")
    hashes = fingerprints(witness, xml)
    if hashes[xml.name] != result["sha256"][xml.name]:
        raise ValueError("witness XML differs")
    with np.load(witness, allow_pickle=False) as z:
        match_trace(d, z)
        w = {k: z[k] for k in z.files if k not in d}
    names = list(d["body_names"])
    meshes = tree.findall(".//flex")
    bodies = []
    for mesh in meshes:
        indices = [names.index(n) for n in mesh.get("body").split()]
        bodies.extend(indices if len(indices) > 1 else indices * (len(mesh.get("vertex").split()) // 3))
    count = len(ids[0])
    offset = len(meshes[0].get("body").split())
    match_trace(
        dict(
            flex_names=np.array(layers, dtype=w["flex_names"].dtype),
            flex_elem=np.concatenate(ids).astype(w["flex_elem"].dtype),
        ),
        w,
    )
    for key, expected in dict(
        flex_elemadr=[0, count],
        flex_elemdataadr=[0, 3 * count],
        flex_elemnum=list(map(len, ids)),
        flex_vertadr=[0, offset],
        flex_vertbodyid=bodies,
        flex_radius=[float(m.get("radius")) for m in meshes],
    ).items():
        if not np.array_equal(w[key], expected):
            raise ValueError(f"bad compiled {key}")
    c = d["contacts"]
    force = w["contact_force"]
    if not np.array_equal(force[:, 0], c[:, 6]):
        raise ValueError("normal force differs")
    mass = float(tree.find(f"./worldbody/body[@name='{meshes[1].get('body')}']/inertial").get("mass"))
    dt = float(tree.find("option").get("timestep"))
    i, j = result["faces"]
    vertices = [ids[0][i], ids[0][j], ids[1][j] + offset]
    for f in result["frames"]:
        row, k = f["row"], f["frame"]
        block = np.flatnonzero(c[:, 0] == k)
        if not np.array_equal(w["contact_index"][block], np.arange(len(block))):
            raise ValueError("bad contact order")
        basis = w["contact_frame"]
        world = np.einsum("ij,ijk->ik", force[block, :3], basis[block])
        sign = (w["contact_flex"][block] == 1) @ np.array([-1, 1])
        total = sign @ world
        inferred = mass * ((d["qvel"][k + 1, -6:-3] - d["qvel"][k, -6:-3]) / dt + [0, 0, 9.81])
        flex = checked_indices(w["contact_flex"][row], (2, 2))
        f.update(
            flex=flex,
            vert=w["contact_vert"][row].tolist(),
            index=int(w["contact_index"][row]),
            normal=basis[row, 0].tolist(),
            local_force=force[row].tolist(),
            world_N=world[int(w["contact_index"][row])].tolist(),
            inner_total_N=total.tolist(),
            inner_inferred_N=inferred.tolist(),
            balance_error_N=float(np.linalg.norm(total - inferred)),
        )
        if f["vert"] == [-1, -1]:
            residual = []
            for side, (layer, elem) in enumerate(zip(flex, (i, j), strict=True)):
                checked_indices([elem], [len(ids[layer])])
                tri = d["nodes"][k, ids[layer][[elem]] + w["flex_vertadr"][layer]]
                delta = (c[row, 5] / 2 + w["flex_radius"][layer]) * (2 * side - 1)
                residual.append(1000 * distance(tri, c[row, 7:] + delta * basis[row, 0]))
            f["surface_center_error_mm"] = residual
    both = (w["contact_flex"] >= 0).all(axis=1)
    vertex = (w["contact_vert"] >= 0).any(axis=1)
    same = w["contact_flex"][:, 0] == w["contact_flex"][:, 1]
    return dict(
        same_layer_faces=int((both & same & ~vertex).sum()),
        vertex_contacts=int((both & vertex).sum()),
        distinct_layer_faces=int((both & ~same & ~vertex).sum()),
        sha256=hashes,
        matched=sorted(d),
        vertices=[a.tolist() for a in vertices],
        body_ids=[w["flex_vertbodyid"][a].tolist() for a in vertices],
        mass_kg=mass,
    )


def contact_audit(path, witness=None):
    xml = path.with_suffix(".xml")
    tree = ET.parse(xml)
    meshes = tree.findall(".//flex")
    layers = [m.get("name") for m in meshes]
    radii = [float(m.get("radius")) * 1000 for m in meshes]
    shapes = [np.fromstring(m.get("vertex"), sep=" ").reshape(-1, 3) for m in meshes]
    ids = [np.fromstring(m.get("element"), sep=" ", dtype=int).reshape(-1, 3) for m in meshes]
    if layers != ["outer", "inner"] or any(
        (f < 0).any() or (f >= len(v)).any() for f, v in zip(ids, shapes, strict=True)
    ):
        raise ValueError("invalid mesh")
    faces = [ids[0], ids[1] + len(shapes[0])]
    with np.load(path, allow_pickle=False) as raw:
        d = dict(raw)
    c = d["contacts"]
    peak = int(c[:, 5].argmin())
    t, i, j = checked_indices(c[peak, [0, 3, 4]], (len(d["nodes"]), len(ids[0]), min(map(len, ids))))
    if not np.isfinite(c).all() or not np.all(c[peak, 1:3] == -1) or t < 3 or t + 4 >= len(d["nodes"]):
        raise ValueError("peak incompatible with two-layer diagnostic")
    dt = float(tree.find("option").get("timestep"))
    nodes = d["nodes"] * 1000
    names = list(d["body_names"])
    outer_ids = [names.index(k) for k in meshes[0].get("body").split()]
    inner = names.index(meshes[1].get("body"))
    measured = local(d["nodes"][:, len(outer_ids) :], d["xpos"][:, inner], d["xquat"][:, inner])
    q = d["qpos"]
    v = d["qvel"]
    xyz = np.array(
        [np.fromstring(tree.find(f"./worldbody/body[@name='{names[k]}']").get("pos"), sep=" ") for k in outer_ids]
    )
    errors = dict(
        outer_mm=1000 * abs(d["nodes"][:, : len(outer_ids)] - d["xpos"][:, outer_ids]).max(),
        inner_mm=1000 * abs(measured - shapes[1]).max(),
        slide_mm=1000 * abs(q[:, :-7].reshape(-1, len(xyz), 3) + xyz - d["xpos"][:, outer_ids]).max(),
        free_mm=1000 * abs(q[:, -7:-4] - d["xpos"][:, inner]).max(),
        quat=abs(q[:, -4:] - d["xquat"][:, inner]).max(),
        velocity_mm=1000 * abs(np.diff(q[:, :-4], axis=0) - v[1:, :-3] * dt).max(),
        clock_s=abs(d["t"] - np.arange(len(nodes)) * dt).max(),
    )
    if not all(np.isfinite(e) and e < 1e-7 for e in errors.values()):
        raise ValueError("frame mismatch")
    subset = np.flatnonzero((c[:, 1] == -1) & (c[:, 2] == -1) & (c[:, 3] == i) & (c[:, 4] == j))
    result = dict(
        sha256=fingerprints(path, xml),
        peak_frame=t,
        peak_time_s=d["t"][t],
        radii_mm=radii,
        faces=[i, j],
        outer_i=ids[0][i].tolist(),
        outer_j=ids[0][j].tolist(),
        inner_j=ids[1][j].tolist(),
        errors=errors,
        frames=[],
        peak_point_shift=[],
    )
    for k in range(t - 3, t + 4):
        candidates = subset[c[subset, 0] == k]
        if not len(candidates):
            raise ValueError("missing paired record")
        row = int(candidates[c[candidates, 5].argmin()])
        info = frame_info(nodes[k], faces, radii, c[row], (i, j))
        result["frames"].append(
            dict(frame=k, row=row, count=len(candidates), depth_mm=-1000 * c[row, 5], force_N=c[row, 6], **info)
        )
        result["peak_point_shift"].append(distance(nodes[k, faces[1]], c[peak, 7:] * 1000))
    if witness:
        result["identity"] = identity_check(witness, d, result, tree, layers, ids)
    return result


def level_control(path, source):
    """Require an identical XML except for one removed ridge, plus matched drive and initial state."""
    ref = source / path.name
    xml = ref.with_suffix(".xml")
    root = ET.parse(xml)
    world = root.find("worldbody")
    world.remove(world.find("geom[@name='ridge']"))
    if ET.tostring(root.getroot()) != ET.tostring(ET.parse(path.with_suffix(".xml")).getroot()):
        raise ValueError("unmatched geometry")
    with np.load(ref, allow_pickle=False) as a, np.load(path, allow_pickle=False) as b:
        for key in ("t", "speed", "stroke"):
            if not np.array_equal(a[key], b[key]):
                raise ValueError("unmatched drive")
        for key in ("qpos", "qvel", "nodes"):
            if not np.array_equal(a[key][0], b[key][0]):
                raise ValueError("unmatched initial state")
    return fingerprints(ref, xml)


def single_option(original, candidate, choice):
    options = {"base": {}, "cg": {"solver": "CG"}, "dense": {"jacobian": "dense"}, "tight": {"ccd_tolerance": "1e-10"}}
    root = ET.fromstring(original)
    option = root.find("option")
    for key, value in options[choice].items():
        if key in option.attrib:
            raise ValueError("expected implicit baseline")
        option.set(key, value)
    if ET.tostring(root) != ET.tostring(ET.fromstring(candidate)):
        raise ValueError("unexpected XML difference")


def point_audit(nodes, faces, pairs, radii):
    """Point-to-midface residual relative to the midpoint of the two offset surfaces."""
    raw = pairs[:, [0, 3, 4]]
    if (
        not np.isfinite(pairs).all()
        or (raw < 0).any()
        or (raw != np.floor(raw)).any()
        or (raw >= [len(nodes), len(faces[0]), len(faces[1])]).any()
    ):
        raise ValueError("invalid pair")
    result = []
    suspect = np.zeros(len(pairs), bool)
    for side, face in enumerate(faces):
        delta = []
        for start in range(0, len(pairs), 8192):
            block = pairs[start : start + 8192]
            t, i = block[:, [0, 3 + side]].astype(int).T
            tri = nodes[t[:, None], face[i]]
            delta.append(1000 * abs(point_face(tri, block[:, 7:]) - abs(radii[side] + block[:, 5] / 2)))
        err = np.concatenate(delta)
        suspect |= err > 1
        worst = int(err.argmax())
        result.append(dict(max_mm=err[worst], over_mm=int((err > 1).sum()), row=pairs[worst].tolist()))
    alternatives = []
    for row in pairs[suspect]:
        t, i, j = row[[0, 3, 4]].astype(int)
        tests = []
        for a, b in product(range(2), repeat=2):
            if i >= len(faces[a]) or j >= len(faces[b]):
                continue
            left, right = nodes[t, faces[a][[i]]], nodes[t, faces[b][[j]]]
            delta = max(
                abs(distance(tri, row[7:]) - abs(radii[layer] + row[5] / 2)) for tri, layer in ((left, a), (right, b))
            )
            tests.append([a, b, 1000 * delta, 1000 * (radii[a] + radii[b] - clearance(left, right))])
        alternatives.append(dict(row=row.tolist(), assignments=tests))
    return result, alternatives


def prefix_check(ledger, ref, faces, radii):
    rows = [json.loads(line) for line in ledger.read_text().splitlines()]
    with np.load(ref, allow_pickle=False) as data:
        q, v, nodes, c = (data[name] for name in ("qpos", "qvel", "nodes", "contacts"))
    t = 1742
    sig = hashlib.sha256(q[t].tobytes() + v[t].tobytes()).hexdigest()
    choices = {"base": (1e-6, 35), "iterations": (1e-6, 140), "tolerance": (1e-10, 35)}
    out = {}
    for row in rows:
        if row["status"] != "prefix":
            continue
        name = row["stem"]
        if name in out or name not in choices:
            raise ValueError("duplicate or unknown prefix")
        window = row["window"]
        if (
            row["state"] != sig
            or (row["tolerance"], row["iterations"]) != choices[name]
            or [x["frame"] for x in window] != list(range(t - 3, t + 5))
        ):
            raise ValueError("bad prefix")
        for item in window:
            k = item["frame"]
            if name == "tolerance" and k >= t:
                continue
            group = c[c[:, 0] == k]
            (hit,) = item["pair"]
            (idx,) = checked_indices([hit["index"]], [len(group)])
            if (
                len(group) != item["ncon"]
                or item["peak_mm"] != -1000 * group[:, 5].min()
                or not np.array_equal(group[idx, 1:], [-1, -1, 126, 38, hit["dist"], hit["force"][0], *hit["pos"]])
            ):
                raise ValueError("baseline contact mismatch")
        (hit,) = window[3]["pair"]
        point = np.array(hit["pos"])
        out[name] = dict(
            hit=hit,
            n=window[3]["ncon"],
            peak_mm=window[3]["peak_mm"],
            distances_mm=[1000 * distance(nodes[t, f[[i]]], point) for f, i in zip(faces, [126, 38], strict=True)],
        )
    if out.keys() != choices.keys():
        raise ValueError("missing probe")
    return dict(
        state=sig,
        sha256=fingerprints(ledger),
        runs=out,
        overlap_mm=1000 * (sum(radii) - clearance(nodes[t, faces[0][[126]]], nodes[t, faces[1][[38]]])),
    )


def ccd_check(path, ref, prefix=None):
    xml = path.with_suffix(".xml")
    original = ref.with_suffix(".xml")
    single_option(original.read_bytes(), xml.read_bytes(), "tight")
    meshes = ET.parse(xml).findall(".//flex")
    radii = [float(m.get("radius")) for m in meshes]
    faces = [np.fromstring(m.get("element"), sep=" ", dtype=int).reshape(-1, 3) for m in meshes]
    faces[1] += 70
    result = layer_scan(path)
    result["baseline"] = fingerprints(ref, original)
    if prefix:
        result["prefix"] = prefix_check(prefix, ref, faces, radii)
    with np.load(path, allow_pickle=False) as data, np.load(ref, allow_pickle=False) as base:
        match_trace({k: base[k] for k in ("t", "stroke", "speed", "body_names", "geom_names")}, data)
        for key in ("qpos", "qvel", "nodes", "xpos", "xquat"):
            if not np.array_equal(data[key][0], base[key][0]):
                raise ValueError("initial state mismatch")
        c = data["contacts"]
        nodes = data["nodes"]
        old = base["contacts"]
        result["baseline_count"] = len(old)
        result["baseline_peak_mm"] = -1000 * old[:, 5].min()
    pairs = c[(c[:, 1] == -1) & (c[:, 2] == -1)]
    residual, result["suspects"] = point_audit(nodes, faces, pairs, radii)
    peak = pairs[pairs[:, 5].argmin()]
    frames = {int(peak[0]), result["peak_contact_frame"], 1742, *(int(x["row"][0]) for x in residual)}
    samples = []
    for k in sorted(frames):
        gaps = nearest_pair(*(1000 * nodes[k, f] for f in faces))
        row = pairs[pairs[:, 0] == k]
        hit = row[row[:, 5].argmin()]
        samples.append(
            dict(
                frame=k,
                deepest=hit.tolist(),
                pair_mm=1000 * sum(radii) - gaps[int(hit[3]), int(hit[4])],
                global_mm=1000 * sum(radii) - gaps.min(),
                closest=np.argwhere(gaps <= gaps.min() + 1e-8).tolist(),
            )
        )
    result.update(count=len(c), pair_count=len(pairs), point_errors=residual, pair_peak=peak.tolist(), samples=samples)
    return result


def matrix_check(path, ref):
    xml = path.with_suffix(".xml")
    source = ref.with_suffix(".xml")
    single_option(source.read_bytes(), xml.read_bytes(), path.stem)
    tree = ET.parse(xml)
    meshes = tree.findall(".//flex")
    faces = [np.fromstring(m.get("element"), sep=" ", dtype=int).reshape(-1, 3) for m in meshes]
    radii = [float(m.get("radius")) for m in meshes]
    mass = np.array([float(b.find("inertial").get("mass")) for b in tree.findall("./worldbody/body")])
    with np.load(path, allow_pickle=False) as z, np.load(ref, allow_pickle=False) as old:
        if path.stem == "base":
            match_trace(old, z)
        match_trace({k: old[k] for k in ("speed", "t", "stroke", "body_names", "geom_names")}, z)
        for key in ("qpos", "qvel", "xpos", "xquat", "nodes"):
            if not np.array_equal(old[key][0], z[key][0]):
                raise ValueError("matrix initial state")
        for key, expected in dict(
            flex_names=["outer", "inner"],
            flex_elem=np.concatenate(faces),
            flex_vertadr=[0, 70],
            flex_radius=radii,
            flex_vertbodyid=np.arange(1, 106),
        ).items():
            if not np.array_equal(z[key], expected):
                raise ValueError(key)
        faces[1] += 70
        nodes = z["nodes"]
        if not np.array_equal(nodes, z["xpos"][:, 1:]):
            raise ValueError("node identity")
        c = z["contacts"]
        block = (c[:, 1] == -1) & (c[:, 2] == -1)
        if not (z["contact_flex"][block] == [0, 1]).all() or not (z["contact_vert"][block] == -1).all():
            raise ValueError("contact identity")
        residual, suspects = point_audit(nodes, faces, c[block], radii)
        offsets = np.searchsorted(c[:, 0], np.arange(len(nodes) + 1))
        keep = []
        index = z["contact_index"]
        for k, (a, b) in enumerate(zip(offsets[:-1], offsets[1:], strict=True)):
            if b > a:
                if not np.array_equal(index[a:b], np.arange(b - a)) or not (c[a:b, 0] == k).all():
                    raise ValueError("frame indices")
                keep.extend([a + c[a:b, 5].argmin(), a + c[a:b, 6].argmax()])
        full = np.arange(offsets[2411], offsets[2412])
        ids = z["kept_rows"]
        if not np.array_equal(np.union1d(keep, full), ids) or not np.array_equal(z["kept_force"][:, 0], c[ids, 6]):
            raise ValueError("missing peak")
        pick = np.isin(ids, full)
        digest = hashlib.sha256(z["kept_frame"][pick].tobytes() + z["kept_force"][pick].tobytes()).hexdigest()
        if digest != z["frame_sha256"][2411]:
            raise ValueError("frame hash")

        def metrics(data):
            inner = data["nodes"][:, 70:]
            rms = bend(inner, faces[1] - 70)["plane_rms_mm"]
            arrival = np.flatnonzero(inner[:, :, 0].mean(1) >= 0.15)
            contacts = data["contacts"]
            totals = np.bincount(contacts[:, 0].astype(int), weights=contacts[:, 6], minlength=len(inner))
            momentum = np.einsum("j,ijk->ik", mass, data["qvel"].reshape(-1, len(mass), 3))
            return rms, arrival, totals, momentum

        rms, a, n, p = metrics(z)
        r0, a0, n0, p0 = metrics(old)
        islands = z["islands"]
        cap = islands[islands[:, 2] >= 100]
        unknown = (
            (islands[:, 2] > 0)
            & (islands[:, 2] < 100)
            & (islands[:, 3] >= 1e-8)
            & ((islands[:, 4] <= 0) | (islands[:, 4] >= 1e-8))
        )
        rows = c[full]
        target = rows[(rows[:, 3] == 58) & (rows[:, 4] == 19)]
        deviations = 1000 * np.linalg.norm(nodes - old["nodes"], axis=2)
        target_errors, _ = point_audit(nodes, faces, target, radii)
        return dict(
            target_errors_mm=[r["max_mm"] for r in target_errors],
            target_overlap_mm=1000 * (sum(radii) - clearance(nodes[2411, faces[0][[58]]], nodes[2411, faces[1][[19]]])),
            node_peak=np.unravel_index(deviations.argmax(), deviations.shape)[0].item(),
            node_index=np.unravel_index(deviations.argmax(), deviations.shape)[1].item(),
            sha256=fingerprints(path, xml, ref, source),
            count=len(c),
            pairs=int(block.sum()),
            kept=len(ids),
            peak_mm=-1000 * c[:, 5].min(),
            caps=cap.tolist(),
            unknown=int(unknown.sum()),
            rms_mm=rms.max(),
            bend_frame=int(rms.argmax()),
            bend_delta_mm=abs(rms.max() - r0.max()),
            crossing=int(a[0]) if len(a) else None,
            crossing_delta_ms=abs(int(a[0] - a0[0])) * 0.5 if len(a) else None,
            normal_peak_N=n.max(),
            normal_frame=int(n.argmax()),
            peak_fraction=abs(n.max() / n0.max() - 1),
            momentum_delta_ns=np.linalg.norm(p - p0, axis=1).max(),
            node_delta_mm=deviations.max(),
            point_errors=residual,
            suspect_count=len(suspects),
            target=target.tolist(),
            frame_sha256=digest,
        )


def contact_weights(tri, p):
    """Closest point in the closed triangle, including its edges."""
    v = tri[1:] - tri[0]
    gram = v @ v.T
    if np.linalg.det(gram) <= 0:
        raise ValueError("degenerate triangle")
    uv = np.linalg.solve(gram, v @ (p - tri[0]))
    w = np.array([1 - uv.sum(), *uv])
    if w.min() >= 0:
        return w
    edges = np.roll(tri, -1, axis=0) - tri
    t = np.clip(dot(p - tri, edges) / dot(edges, edges), 0, 1)
    i = np.linalg.norm(tri + t[:, None] * edges - p, axis=1).argmin()
    w[:] = 0
    w[i] = 1 - t[i]
    w[(i + 1) % 3] = t[i]
    return w


def contact_moment(points, fn, retained):
    arm = points[1] - points[0]
    result = dict(bound_Nmm=1000 * np.linalg.norm(arm) * fn * np.hypot(1, 0.38))
    if retained is None:
        return result
    basis, load = retained
    world = load[:3] @ basis
    result.update(
        local=load.tolist(),
        normal_N=(fn * basis[0]).tolist(),
        world_N=world.tolist(),
        normal_Nmm=(1000 * np.cross(arm, fn * basis[0])).tolist(),
        total_Nmm=(1000 * np.cross(arm, world)).tolist(),
    )
    return result


def retained_forces(c, ids, bases, forces, k, digest):
    expected = []
    offsets = np.searchsorted(c[:, 0], np.arange(int(c[-1, 0]) + 2))
    for a, b in zip(offsets[:-1], offsets[1:], strict=True):
        if b > a:
            expected.extend([a + c[a:b, 5].argmin(), a + c[a:b, 6].argmax()])
    full = np.flatnonzero(c[:, 0] == k)
    if (
        not len(full)
        or ids.dtype.kind not in "iu"
        or not np.array_equal(np.union1d(expected, full), ids)
        or not np.array_equal(forces[:, 0], c[ids, 6])
    ):
        raise ValueError("misaligned forces")
    select = np.isin(ids, full)
    if hashlib.sha256(bases[select].tobytes() + forces[select].tobytes()).hexdigest() != digest:
        raise ValueError("frame digest")
    return dict(zip(ids, zip(bases, forces, strict=True), strict=True))


def load_check(path):
    xml = path.with_suffix(".xml")
    frozen = json.loads((Path(__file__).parent / "enclosure" / f"matrix_pb01_{path.stem}.json").read_text())
    hashes = fingerprints(path, xml)
    if any(frozen["sha256"][key] != value for key, value in hashes.items()):
        raise ValueError("not frozen pb01")
    tree = ET.parse(xml)
    dt = float(tree.find("option").get("timestep"))
    weight = 9.81 * sum(float(x.get("mass")) for x in tree.findall(".//inertial"))
    meshes = tree.findall(".//flex")
    faces = [np.fromstring(m.get("element"), sep=" ", dtype=int).reshape(-1, 3) for m in meshes]
    faces[1] += 70
    radii = [float(m.get("radius")) for m in meshes]
    k = 2411
    with np.load(path, allow_pickle=False) as z:
        nodes, c = z["nodes"], z["contacts"]
        kept = retained_forces(c, z["kept_rows"], z["kept_frame"], z["kept_force"], k, frozen["frame_sha256"])
        pair = np.flatnonzero((c[:, 1:3] == -1).all(axis=1))
        if not (z["contact_flex"][pair] == [0, 1]).all() or not (z["contact_vert"][pair] == -1).all():
            raise ValueError("layer order")
    _, suspects = point_audit(nodes, faces, c[pair], radii)
    bad = []
    for sample in suspects:
        row = sample["row"]
        a, b = np.searchsorted(c[:, 0], [row[0], row[0] + 1])
        (idx,) = np.flatnonzero((c[a:b] == row).all(axis=1))
        bad.append(int(a + idx))
    if len(bad) != frozen["suspect_count"]:
        raise ValueError("changed selection")

    def series(indices):
        return np.bincount(c[indices, 0].astype(int), weights=c[indices, 6], minlength=len(nodes))

    all_n, layer, flag = series(slice(None)), series(pair), series(bad)
    records = []
    full = []
    for r in sorted(set(bad) | set(pair[c[pair, 0] == k].tolist())):
        row = c[r]
        t, i, j = checked_indices(row[[0, 3, 4]], (len(nodes), len(faces[0]), len(faces[1])))
        fn = row[6]
        tris = [nodes[t, faces[0][i]], nodes[t, faces[1][j]]]
        weights = np.array([contact_weights(tri, row[7:]) for tri in tris])
        projections = np.einsum("ij,ijk->ik", weights, tris)
        err = abs(np.linalg.norm(projections - row[7:], axis=1) - abs(np.array(radii) + row[5] / 2)) * 1000
        if (err.max() > 1) != (r in bad):
            raise ValueError("projection disagreement")
        info = contact_moment(projections, fn, kept.get(r))
        if t == k:
            info["side_Nmm"] = (
                1000 * np.cross(projections - row[7:], np.array([[-1], [1]]) * info["world_N"])
            ).tolist()
            if not np.allclose(np.sum(info["side_Nmm"], axis=0), info["total_Nmm"], rtol=0, atol=1e-12):
                raise ValueError("moment mismatch")
            full.append(info)
        if r in bad or (t == k and (i, j) == (58, 19)):
            detail = dict(
                row=r,
                frame=t,
                faces=[i, j],
                error_mm=err.tolist(),
                weights=weights.tolist(),
                recorded_mm=(1000 * row[7:]).tolist(),
                points_mm=(1000 * projections).tolist(),
                fn_N=fn,
                weight_ratio=fn / weight,
                frame_ratio=fn / all_n[t],
                layer_ratio=fn / layer[t],
                impulse_ratio=fn / all_n.sum(),
                layer_impulse_ratio=fn / layer.sum(),
                **info,
            )
            if r in bad:
                records.append(detail)
            if t == k and (i, j) == (58, 19):
                target = detail
    totals = {
        key: np.sum([item[key] for item in full], axis=0).tolist()
        for key in ("normal_N", "world_N", "normal_Nmm", "total_Nmm", "side_Nmm")
    }

    def peak(values):
        idx = int(values.argmax())
        return [idx, values[idx]]

    return dict(
        sha256=hashes,
        weight_N=weight,
        records=records,
        peak_N=peak(flag),
        peak_ratio=peak(np.divide(flag, all_n, out=np.zeros_like(flag), where=all_n > 0)),
        peak_layer_ratio=peak(np.divide(flag, layer, out=np.zeros_like(flag), where=layer > 0)),
        impulses_Ns=[dt * x.sum() for x in (flag, all_n, layer)],
        impulse_ratio=flag.sum() / all_n.sum(),
        layer_impulse_ratio=flag.sum() / layer.sum(),
        frame2411=dict(
            count=len(full),
            target=target,
            vector_ratio=np.linalg.norm(target["world_N"]) / np.linalg.norm(totals["world_N"]),
            **totals,
        ),
    )


def grid_clock(t, dt):
    if dt not in (0.0005, 0.001) or len(t) != round(1.5 / dt) or not np.array_equal(t, np.arange(len(t)) * dt):
        raise ValueError("grid clock")
    return round(0.001 / dt)


def grid_coordinates(xy, faces, targets):
    """Interpolate in the undeformed sheet, retaining triangle connectivity."""
    a, b, c = xy[faces].transpose(1, 0, 2)
    matrix = np.stack([b - a, c - a], axis=2)
    weights = np.zeros((len(targets), len(xy)))
    for i, target in enumerate(targets):
        uv = np.linalg.solve(matrix, (target - a)[..., None])[..., 0]
        w = np.column_stack([1 - uv.sum(axis=1), uv])
        valid = np.flatnonzero(w.min(axis=1) >= -1e-9)
        if not len(valid):
            raise ValueError("outside material domain")
        j = valid[0]
        weights[i, faces[j]] = w[j]
    return weights


def grid_model(root, nx, ny):
    bodies = root.findall("./worldbody/body")
    xyz = np.array([np.fromstring(b.get("pos"), sep=" ") for b in bodies])
    mass = np.array([float(b.find("inertial").get("mass")) for b in bodies])
    sites = {b.find("site").get("name"): i for i, b in enumerate(bodies)}
    n = nx * ny
    if len(xyz) != 3 * n or not np.allclose(mass, [0.03 / (2 * n)] * (2 * n) + [0.15 / n] * n, rtol=0, atol=1e-14):
        raise ValueError("node masses")
    for b in bodies:
        axes = np.array([np.fromstring(j.get("axis"), sep=" ") for j in b.findall("joint") if j.get("type") == "slide"])
        if not np.array_equal(axes, np.eye(3)):
            raise ValueError("unexpected joint")
    meshes = root.findall(".//flex")
    faces = [np.fromstring(m.get("element"), sep=" ", dtype=int).reshape(-1, 3) for m in meshes]
    radii = [float(m.get("radius")) for m in meshes]
    if radii != [0.0005, 0.0085] or list(map(len, faces)) != [4 * n - 4, 2 * (nx - 1) * (ny - 1)]:
        raise ValueError("grid faces")
    spans = []
    edges = {}
    for f, offset, size in zip(faces, [0, 2 * n], [2 * n, n], strict=True):
        if f.min() < 0 or f.max() >= size:
            raise ValueError("grid indices")
        spans.append(((np.ptp(xyz[offset : offset + size], axis=0) + 2 * radii[len(spans)]) * 1000).tolist())
        for a, b in zip(f.ravel() + offset, np.roll(f, 1, axis=1).ravel() + offset, strict=True):
            key = tuple(sorted([a, b]))
            edges[key] = edges.get(key, 0) + 1
    if any(v != 2 for (a, b), v in edges.items() if a < 2 * n) or sum(v == 1 for v in edges.values()) != 2 * (
        nx + ny - 2
    ):
        raise ValueError("grid boundary")
    expected = set(edges)
    for i, j in product(range(nx), range(ny)):
        k = 2 * n + i * ny + j
        if i + 2 < nx:
            expected.add((k, k + 2 * ny))
        if j + 2 < ny:
            expected.add((k, k + 2))
    energy = np.zeros((2, 2))
    lengths = [[], []]
    for spring in root.findall("./tendon/spatial"):
        a, b = sorted(sites[s.get("site")] for s in spring.findall("site"))
        expected.remove((a, b))
        side = int(a >= 2 * n)
        length = np.linalg.norm(xyz[a] - xyz[b])
        lengths[side].append(length * 1000)
        stretched = (xyz[a] - xyz[b]) * (1 + 0.01 * np.eye(3)[:2])
        extension = np.maximum(0, np.linalg.norm(stretched, axis=1) - length * [1.003, 1][side])
        energy[side] += 0.5 * [250, 900][side] * extension**2
        rest = np.fromstring(spring.get("springlength"), sep=" ")
        if (
            float(spring.get("stiffness")) != [250, 900][side]
            or float(spring.get("damping")) != 0.16
            or not np.allclose(rest, length * np.array([[0.997, 1.003], [1, 1]][side]), rtol=0, atol=2e-11)
        ):
            raise ValueError("spring law")
    if expected:
        raise ValueError("missing springs")
    summary = dict(
        nodes=len(xyz),
        faces=list(map(len, faces)),
        energy_1pct_mJ=(energy * 1000).tolist(),
        spans_mm=spans,
        springs=[[len(x), min(x), max(x)] for x in lengths],
        mass_g=[1000 * mass[: 2 * n].sum(), 1000 * mass[2 * n :].sum()],
        gap_mm=1000 * (clearance(xyz[faces[0]], xyz[2 * n + faces[1]]) - sum(radii)),
    )
    return xyz, mass, faces, radii, summary


def grid_case(path, nx, ny, dt):
    xml = path.with_suffix(".xml")
    root = ET.parse(xml)
    if float(root.find("option").get("timestep")) != dt:
        raise ValueError("unexpected timestep")
    xyz, mass, faces, radii, report = grid_model(root, nx, ny)
    n = nx * ny
    with np.load(path, allow_pickle=False) as z:
        t = z["t"]
        stride = grid_clock(t, dt)
        nodes = z["nodes"]
        v = z["qvel"].reshape(nodes.shape)
        q = z["qpos"].reshape(nodes.shape)
        if (
            not np.isfinite(v).all()
            or np.any(v[0])
            or np.any(q[0])
            or not np.array_equal(z["xpos"][:, 1:], nodes)
            or not np.allclose(q + xyz, nodes, atol=1e-12, rtol=0)
        ):
            raise ValueError("material track")
        for key, val in dict(
            speed=np.full(len(t), 0.5),
            stroke=np.zeros(len(t)),
            flex_elem=np.concatenate(faces),
            flex_radius=radii,
            flex_vertadr=[0, 2 * n],
            flex_names=["outer", "inner"],
            flex_vertbodyid=np.arange(1, 3 * n + 1),
        ).items():
            if not np.array_equal(z[key], val):
                raise ValueError(key)
        c = z["contacts"]
        block = (c[:, 1:3] == -1).all(axis=1)
        if (
            not np.isfinite(c).all()
            or not (z["contact_flex"][block] == [0, 1]).all()
            or not (z["contact_vert"][block] == -1).all()
        ):
            raise ValueError("pair identity")
        if "contact_force" in z and not np.array_equal(z["contact_force"][:, 0], c[:, 6]):
            raise ValueError("contact force")
        frame = c[:, 0].astype(int)
        if not np.array_equal(frame, c[:, 0]) or frame.min() < 0 or frame.max() >= len(t) or np.any(np.diff(frame) < 0):
            raise ValueError("contact clock")
        if not np.array_equal(z["contact_index"], np.arange(len(c)) - np.searchsorted(frame, frame)):
            raise ValueError("contact rows")
        islands = z["islands"]
        report["warnings"] = z["warnings"].tolist() if "warnings" in z else None
    outer, inner = nodes[:, : 2 * n], nodes[:, 2 * n :]
    rms = bend(inner, faces[1])["plane_rms_mm"]
    center = inner.mean(1)
    reaches = np.flatnonzero(center[:, 0] >= 0.15)
    totals = np.bincount(c[:, 0].astype(int), weights=c[:, 6], minlength=len(t))
    errors, bad = point_audit(nodes, [faces[0], faces[1] + 2 * n], c[block], radii)
    pair_peak = c[block][c[block, 5].argmin()]
    checks = []
    for k in sorted({int(c[c[:, 5].argmin(), 0]), int(pair_peak[0]), *(int(x["row"][0]) for x in errors)}):
        gaps = nearest_pair(1000 * outer[k, faces[0]], 1000 * inner[k, faces[1]])
        checks.append([k, 1000 * sum(radii) - gaps.min()])
    report.update(
        geometry_samples=checks,
        pair_peak_mm=-1000 * pair_peak[5],
        depth_frame=int(c[c[:, 5].argmin(), 0]),
        normal_frame=int(totals.argmax()),
    )
    ids = np.array([i * ny + j for i, j in product([0, nx // 2, nx - 1], [0, ny // 2, ny - 1])])
    sample = np.concatenate([2 * ids, 2 * ids + 1, 2 * n + ids])
    points = nodes[:, sample]
    targets = np.array(list(product(np.linspace(-0.1465, 0.1465, 5), np.linspace(-0.1025, 0.1025, 3)))) + [-0.35, 0.03]
    interp = grid_coordinates(inner[0, :, :2], faces[1], targets)
    mapped = np.einsum("ij,tjk->tik", interp, inner)
    bag = np.einsum("i,tij->tj", mass, nodes) / mass.sum()
    report.update(
        sha256=fingerprints(path, xml),
        frames=len(t),
        contacts=len(c),
        pairs=int(block.sum()),
        off=len(bad),
        errors=errors,
        crossed=crossed(outer, inner, *faces),
        caps=np.unique(islands[islands[:, 2] >= 100, 0]).tolist(),
        depth_mm=-1000 * c[:, 5].min(),
        bend_mm=rms.max(),
        bend_s=t[rms.argmax()],
        arrival_s=t[reaches[0]] if len(reaches) else None,
        normal_N=totals.max(),
        end_inner_mm=(center[::stride][-1] * 1000).tolist(),
        end_bag_mm=(bag[::stride][-1] * 1000).tolist(),
    )
    return report, dict(
        t=t,
        initial=points[0],
        xyz=xyz,
        common=points - points[0],
        mapped=mapped - mapped[0],
        momentum=np.einsum("i,tij->tj", mass, v),
        rms=rms,
    )


def grid_pair(first, second):
    a, x = first
    b, y = second
    t, i, j = np.intersect1d(x["t"], y["t"], return_indices=True)
    if len(t) != min(len(x["t"]), len(y["t"])):
        raise ValueError("time mismatch")

    def delta(key):
        return np.linalg.norm(x[key][i] - y[key][j], axis=-1)

    d = delta("common")
    peak, point = np.unravel_index(d.argmax(), d.shape)
    return dict(
        samples=len(t),
        initial_mm=1000 * np.linalg.norm(x["initial"] - y["initial"], axis=1).max(),
        common_mm=1000 * d.max(),
        peak_s=t[peak],
        point=int(point),
        mapped_mm=1000 * delta("mapped").max(),
        momentum_ns=delta("momentum").max(),
        bend_mm=abs(a["bend_mm"] - b["bend_mm"]),
        instant_bend_mm=abs(x["rms"][i] - y["rms"][j]).max(),
        arrival_ms=None if None in (a["arrival_s"], b["arrival_s"]) else 1000 * abs(a["arrival_s"] - b["arrival_s"]),
        normal_fraction=abs(b["normal_N"] / a["normal_N"] - 1),
        inner_mm=np.linalg.norm(np.subtract(a["end_inner_mm"], b["end_inner_mm"])),
        bag_mm=np.linalg.norm(np.subtract(a["end_bag_mm"], b["end_bag_mm"])),
    )


GRID_LIMITS = dict(
    depth_mm=1.0, arrival_s=0.005, bend_mm=0.1, node_mm=2.0, peak_fraction=0.1, momentum_ns=0.01, end_mm=5.0
)


def grid_ledger(rows):
    names = ["fine1000", "coarse500", "coarse1000"]
    events = [("grid", "rules"), *((n, "planned") for n in names)]
    events.extend(product(names, ["started", "done"]))
    actual = [(r["stem"], r["status"]) for r in rows]
    if len(rows) < 4 or len(rows) > len(events) or rows[0]["limits"] != GRID_LIMITS:
        raise ValueError("invalid grid plan")
    if actual[-1][1] == "failed" and events[len(rows) - 1][1] == "done":
        actual[-1] = (actual[-1][0], "done")
    if actual != events[: len(actual)]:
        raise ValueError("unexpected grid events")


def grid_check(folder, base):
    ledger = folder / "ledger.jsonl"
    rows = [json.loads(line) for line in ledger.read_text().splitlines()]
    grid_ledger(rows)
    rules = rows[0]
    frozen = json.loads((Path(__file__).parent / "enclosure/matrix_pb01_base.json").read_text())["sha256"]
    if rules["base"] != frozen["base.npz"] or rules["base_xml"] != frozen["base.xml"]:
        raise ValueError("wrong baseline")
    results = {}
    attempts = {}
    xmls = {}
    for name, nx, ny, dt in [
        ("base", 7, 5, 0.0005),
        ("fine1000", 7, 5, 0.001),
        ("coarse500", 5, 3, 0.0005),
        ("coarse1000", 5, 3, 0.001),
    ]:
        path = base if name == "base" else folder / (name + ".npz")
        xml = path.with_suffix(".xml")
        expected = frozen
        if name != "base":
            group = [r for r in rows if r["stem"] == name]
            (plan,) = [r for r in group if r["status"] == "planned"]
            attempts[name] = [r["status"] for r in group]
            done = [r for r in group if r["status"] == "done"]
            if not done:
                attempts[name].append(group[-1].get("error", "incomplete"))
                continue
            if attempts[name] != ["planned", "started", "done"]:
                raise ValueError("duplicate attempt")
            expected = {xml.name: plan["xml_sha256"], path.name: done[0]["npz_sha256"]}
        if any(expected[k] != v for k, v in fingerprints(xml, path).items()):
            raise ValueError("archive mismatch")
        root = ET.parse(xml).getroot()
        root.find("option").set("timestep", ".0005")
        xmls[name] = ET.tostring(root)
        for b in root.findall("./worldbody/body"):
            root.find("worldbody").remove(b)
        root.remove(root.find("tendon"))
        for mesh in root.findall(".//flex"):
            for key in ("body", "element", "vertex"):
                del mesh.attrib[key]
        if name == "base":
            static = ET.tostring(root)
        elif ET.tostring(root) != static:
            raise ValueError("changed fixtures or contact parameters")
        results[name] = grid_case(path, nx, ny, dt)
        if name != "base":
            report = results[name][0]
            if report["warnings"] != done[0]["warnings"]:
                raise ValueError("warnings mismatch")
            report["compiled"] = {key: done[0][key] for key in ("nv", "sparse", "disableflags", "solref", "last_B")}
    ref = results["base"][1]["xyz"]
    sampled = np.concatenate(
        [ref[:70].reshape(7, 5, 2, 3)[:, ::2].reshape(7, 6, 3), ref[70:].reshape(7, 5, 3)[:, ::2]], axis=1
    )
    sampled = np.stack(
        [sampled[0], (sampled[1] + sampled[2]) / 2, sampled[3], (sampled[4] + sampled[5]) / 2, sampled[6]]
    )
    expected_xyz = np.concatenate([sampled[:, :6].reshape(-1, 3), sampled[:, 6:].reshape(-1, 3)])
    for name, (summary, data) in results.items():
        if name.startswith("coarse"):
            error = 1000 * abs(data["xyz"] - expected_xyz).max()
            if error > 1e-7:
                raise ValueError("coarse sampling")
            summary["initial_error_mm"] = error
    for report, _ in results.values():
        report["failures"] = [
            name
            for name, failed in dict(
                off_face=report["off"] > 0,
                depth=report["depth_mm"] > 1,
                iteration_cap=bool(report["caps"]),
                crossing=bool(report["crossed"]),
                warning=any(report["warnings"] or []),
                missed=report["arrival_s"] is None,
            ).items()
            if failed
        ]
    limits = dict(common_mm=2, bend_mm=0.1, arrival_ms=5, momentum_ns=0.01, normal_fraction=0.1, bag_mm=5, inner_mm=5)
    comparisons = {}
    for left, right in [
        ("base", "fine1000"),
        ("base", "coarse500"),
        ("base", "coarse1000"),
        ("fine1000", "coarse1000"),
        ("coarse500", "coarse1000"),
    ]:
        if left in results and right in results:
            if left.startswith("coarse") == right.startswith("coarse") and xmls[left] != xmls[right]:
                raise ValueError("not timestep only")
            metrics = grid_pair(results[left], results[right])
            metrics["outside"] = [
                key for key, limit in limits.items() if metrics[key] is None or metrics[key] > limit + 1e-12
            ]
            comparisons[left + "_" + right] = metrics
    return dict(
        ledger=fingerprints(ledger),
        attempts=attempts,
        cases={k: v[0] for k, v in results.items()},
        comparisons=comparisons,
    )


def main():
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--grid-base", type=Path)
    mode.add_argument("--loads", action="store_true")
    mode.add_argument("--layers", action="store_true")
    mode.add_argument("--contact", action="store_true")
    mode.add_argument("--matrix-ref", type=Path)
    mode.add_argument("--ccd-source", type=Path)
    parser.add_argument("--prefix-ledger", type=Path)
    parser.add_argument("--witness", type=Path)
    parser.add_argument("--ridge-source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("paths", type=Path, nargs="+")
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    for path in args.paths:
        prefix = ""
        if args.grid_base:
            prefix = ""
            r = grid_check(path, args.grid_base)
        elif args.loads:
            prefix = "load_"
            r = load_check(path)
        elif args.matrix_ref:
            prefix = "matrix_"
            r = matrix_check(path, args.matrix_ref)
        elif args.ccd_source:
            prefix = "ccd_"
            r = ccd_check(path, args.ccd_source / path.name, args.prefix_ledger)
        elif args.contact:
            prefix = "contact_"
            r = contact_audit(path, args.witness)
            print(path, r["frames"][3])
        elif args.layers:
            r = layer_scan(path)
            if args.ridge_source:
                r["ridge_sha256"] = level_control(path, args.ridge_source)
            print(path, r["gap_mm"], r["peak"], len(r["intersections"]))
        else:
            r = scan(path)
            print(path, r["first"], r["failed_steps"], r["steps"], r["faces"], flush=True)
        (args.output / f"{prefix}{path.parent.name}_{path.stem}.json").write_text(json.dumps(r, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
