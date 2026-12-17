"""Post-inference audit. Never imported by attribution or decoding code."""

import csv
import hashlib
import json
import pathlib

import numpy as np
from PIL import Image

from perception import mixed_sensor as m

HERE = pathlib.Path(__file__).resolve().parent
OUT = m.DUAL / "visibility"
PITCH = m.SIDE * 10 / 512
ROW, COL = np.indices((29, 29)).reshape(2, -1)
CORE = (COL >= 4) & (COL < 25) & (ROW >= 4) & (ROW < 25)
FINDERS = ((COL < 11) & (ROW < 11) & CORE, (COL >= 18) & (ROW < 11) & CORE, (COL < 11) & (ROW >= 18) & CORE)
CENTRES = (np.column_stack([111 + 10 * COL + 5, 121 + 10 * ROW + 5]) / 512 - 0.5) * [m.SIDE, -m.SIDE]
STATES = ("outside", "back", "occluded", "unsampled", "low", "adequate")


def verify():
    m.check_packets()
    lines = (HERE / "v3_frozen.sha256").read_text().splitlines()
    names = {f"unwrap/{i:02d}.{ext}" for i in range(28) for ext in ("json", "npz")}
    names.update(f"audit/cells_{k}_{i}.png" for k in (47, 101) for i in range(4))
    for line in lines:
        digest, name = line.split()
        names.remove(name)
        path = m.DUAL / name
        if path.resolve() != path or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError(name)
    if names:
        raise ValueError(names)


def paper(path):
    with Image.open(path) as image:
        gray = np.asarray(image.convert("L"))
    cells = gray[121:411, 111:401].reshape(29, 10, 29, 10)
    if gray.shape != (512, 512) or np.any(np.ptp(cells, axis=(1, 3))):
        raise ValueError("print grid")
    modules = cells[:, 0, :, 0].ravel()
    if np.any(modules[~CORE] != 255):
        raise ValueError("quiet zone")
    y, x = np.indices((7, 7))
    pattern = np.maximum(abs(x - 3), abs(y - 3)) == 2
    if any(not np.array_equal(modules[f].reshape(7, 7), pattern * 255) for f in FINDERS):
        raise ValueError("finder pattern")
    return gray


def module(texel):
    x = (texel % 512 - 111) // 10
    y = (texel // 512 - 121) // 10
    return np.where((x >= 0) & (x < 29) & (y >= 0) & (y < 29), 29 * y + x, -1)


def surface(name, xml, faces, data, step, dual):
    """Return material centres and local u,v derivatives in world units."""
    if name == "bag":
        xyz = np.full((len(COL), 3), np.nan)
        axes = np.empty((len(COL), 2, 3))
        for tri in faces:
            if not np.all(m.GRID[tri, 2] == 2):
                continue
            mat = np.column_stack([m.UV[tri], np.ones(3)])
            affine = np.linalg.solve(mat, data["nodes"][step, tri])
            points = np.column_stack([CENTRES, np.ones(len(COL))])
            inside = (points @ np.linalg.inv(mat) >= -1e-9).all(axis=1)
            xyz[inside] = points[inside] @ affine
            axes[inside] = affine[:2]
        if not np.isfinite(xyz).all():
            raise ValueError("material chart gap")
        return xyz, axes
    body = "box" if dual and name == "letter" else name
    k = list(data["body_names"]).index(body)
    rot = m.rotation(data["xquat"][step, k])
    centre = data["xpos"][step, k]
    geom = xml.find(f"worldbody/body[@name='{body}']/geom")
    size = np.fromstring(geom.get("size"), sep=" ")
    u, v = CENTRES.T
    axes = np.broadcast_to(np.eye(3)[:2], (len(COL), 2, 3)).copy()
    if name == "drum":
        r = size[0]
        angle = v / r
        xyz = np.column_stack([r * np.sin(angle), r * np.cos(angle), u])
        axes[:, 0] = [0, 0, 1]
        axes[:, 1] = np.column_stack([np.cos(angle), -np.sin(angle), np.zeros_like(u)])
    else:
        shift = (-0.044 if name == "box" else 0.044) if dual else 0
        xyz = np.column_stack([u + shift, v, np.full_like(u, size[2])])
    return centre + xyz @ rot, axes @ rot


def classify(xyz, axes, side, audit, name):
    s, c = np.sin(np.radians(42)), np.cos(np.radians(42))
    eye = np.array([-0.50, -0.95, 0.90]) if side else m.CAM
    camera = np.array([[1, 0, 0], [0, -s, c], [0, -c, -s]]) if side else np.diag([1, -1, -1])
    p = (xyz - eye) @ camera
    depth = p[:, 2]
    uv = p[:, :2] / depth[:, None]
    x, y = np.floor((uv + 0.5) * m.N).astype(int).T
    in_frame = (depth > 0) & (x >= 0) & (x < m.N) & (y >= 0) & (y < m.N)
    front = np.sum(np.cross(axes[:, 0], axes[:, 1]) * (eye - xyz), axis=1) > 0
    tangent = axes @ camera
    jac = (tangent[:, :, :2] - uv[:, None, :] * tangent[:, :, 2:]) * m.N * PITCH / depth[:, None, None]
    scale = np.linalg.svd(jac, compute_uv=False)[:, -1]
    code = list(m.CODES).index(name) + 1
    hits = module(audit["texel"][audit["paper"] == code])
    sampled = np.bincount(hits[hits >= 0], minlength=len(COL)) > 0
    near = np.zeros_like(front)
    near[in_frame] = audit["distance"][y[in_frame], x[in_frame]] < depth[in_frame] - 0.0015
    state = np.select([~in_frame, ~front, ~sampled & near, ~sampled, scale < 2.5], [0, 1, 2, 3, 4], default=5)
    return sampled, state


def summary(stem, name, view, hit, state, decoded):
    row = dict(
        packet=stem, paper=name, view=view, decoded=decoded, raw_core=int(hit[CORE].sum()), raw_all=int(hit.sum())
    )
    for region, mask in (("core", CORE), ("quiet", ~CORE)):
        for k, label in enumerate(STATES):
            row[region + "_" + label] = int((state[mask] == k).sum())
    for label, mask in zip(("tl", "tr", "bl"), FINDERS, strict=True):
        row[label + "_seen"] = int((state[mask] >= 4).sum())
        row[label + "_adequate"] = int((state[mask] == 5).sum())
    return row


def purity(stem, prediction, views, packet):
    rows = []
    with np.load(m.DUAL / "unwrap" / f"{stem}.npz", allow_pickle=False) as strips:
        for trial in prediction["trials"]:
            if trial["reason"] != "accepted":
                continue
            k = trial["group"]
            src = strips[f"source_{k}"]
            gray = strips[f"pixels_{k}"]
            if src.min() < -1 or src.max() >= 2 * m.N**2 or np.any(gray[src < 0] != 127):
                raise ValueError("invalid provenance")
            for index, view in enumerate(("top", "side")):
                mask = (src >= 0) & (src // m.N**2 == index)
                native = src[mask] % m.N**2
                if not np.array_equal(gray[mask], packet[view].ravel()[native]):
                    raise ValueError("source gray mismatch")
                audit = views[index]
                entity = audit["entity"].ravel()[native] == m.TAGS.index("drum")
                print_mask = audit["paper"].ravel()[native] == list(m.CODES).index("drum") + 1
                ids = module(audit["texel"].ravel()[native])
                qr = print_mask & (ids >= 0)
                core = qr & CORE[ids]
                rows.append(
                    dict(
                        packet=stem,
                        group=k,
                        view=view,
                        samples=len(native),
                        unique=len(np.unique(native)),
                        other=int((~entity).sum()),
                        bare=int((entity & ~print_mask).sum()),
                        paper_margin=int((print_mask & ~qr).sum()),
                        quiet=int((qr & ~core).sum()),
                        core=int(core.sum()),
                        finder=int((core & np.any(FINDERS, axis=0)[ids]).sum()),
                        core_modules=len(np.unique(ids[core])),
                        missing=int((src < 0).sum()) if index == 0 else "",
                    )
                )
    return rows


def compare(measured, original):
    if measured.dtype != original.dtype or not np.array_equal(measured, original):
        raise ValueError("sensor array mismatch")
    return hashlib.sha256(measured.tobytes()).hexdigest()


def run():
    verify()
    checks, rows, sources = [], [], []
    for start, key in ((0, "cells_47"), (14, "cells_101")):
        xml, faces, data, frames = m.load_record(key)
        textures = {name: paper(m.DUAL / "audit" / f"{key}_{k}.png") for k, name in enumerate(m.CODES)}
        upper = {name: np.zeros(len(COL), bool) for name in m.CODES}
        best = {name: np.zeros(len(COL), int) for name in m.CODES}
        for j, step in enumerate([*frames, frames[8 if start == 0 else 2]]):
            stem = f"{start + j:02d}"
            dual = j == 13
            prediction = json.loads((m.DUAL / "unwrap" / f"{stem}.json").read_text())
            views = []
            check = dict(packet=stem, step=step)
            with np.load(m.DUAL / "input" / f"{stem}.npz", allow_pickle=False) as packet:
                for index, view in enumerate(("top", "side")):
                    audit = {}
                    gray, depth, _ = m.observation(xml, faces, data, step, textures, dual, index, audit=audit)
                    check[view] = compare(gray, packet[view])
                    check[view + "_depth"] = compare(depth, packet[view + "_depth"])
                    views.append(audit)
                sources.extend(purity(stem, prediction, views, packet))
            checks.append(check)
            for name, text in m.CODES.items():
                xyz, axes = surface(name, xml, faces, data, step, dual)
                hits = []
                states = []
                for index, view in enumerate(("top", "side")):
                    hit, state = classify(xyz, axes, index, views[index], name)
                    hits.append(hit)
                    states.append(state)
                    decoded = text in prediction["baseline"]["reads"][index]["texts"]
                    rows.append(summary(stem, name, view, hit, state, decoded))
                union = hits[0] | hits[1]
                state = np.maximum(*states)
                rows.append(summary(stem, name, "sync", union, state, text in prediction["assigned"]))
                if not dual:
                    upper[name] |= union
                    best[name] = np.maximum(best[name], state)
            print(stem, flush=True)
        for name in m.CODES:
            rows.append(summary(key, name, "bound", upper[name], best[name], ""))
    OUT.mkdir()
    for name, table in (("checks", checks), ("modules", rows), ("sources", sources)):
        with (OUT / f"{name}.csv").open("x") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(table[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(table)


if __name__ == "__main__":
    run()
