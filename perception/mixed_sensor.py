"""Frozen mixed-feed sensor. Geometry is read from recordings, never stepped."""

import csv
import hashlib
import io
import json
import pathlib
import sys
import xml.etree.ElementTree as ET
from itertools import product

import numpy as np
from PIL import Image

from perception import decoder, labels

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent / "sim/out/mixed_feed/v2"
CAM = np.array([-0.5, 0, 1.1])
N = 1600
SIDE = 0.070
CODES = dict(box="SA18572643", bag="SA75298143", drum="SA28371564", letter="SA92174836")
TARGETS = ("box", "bag", "drum")
GRID = np.array(
    [p for p in product(range(5), range(4), range(3)) if any(i in (0, n) for i, n in zip(p, (4, 3, 2), strict=True))]
)
UV = (GRID[:, :2] - [2, 1.5]) * np.hypot([0.069, 0.048], 0.008)


def decode_pixels(rgb):
    return decoder.decode(rgb, None, None)


def load_record(key):
    frozen = json.loads((HERE / "mixed_inputs.json").read_text())[key]
    group, seed = key.split("_")
    stem = seed + "_soft_1000us"
    root = ROOT / group
    rows = [json.loads(s) for s in (root / "ledger.jsonl").read_text().splitlines()]
    plan, start, done = [r for r in rows if r["stem"] == stem and r["status"] != "audit"]
    if [plan["status"], start["status"], done["status"]] != ["planned", "started", "done"]:
        raise ValueError("unverified run")
    raw = {}
    for ext, row in (("xml", plan), ("npz", done)):
        name = stem + "." + ext
        path = root / name
        if path.resolve() != path:
            raise ValueError("linked input")
        raw[ext] = path.read_bytes()
        digest = hashlib.sha256(raw[ext]).hexdigest()
        if digest != row[ext + "_sha256"] or digest != frozen["sha256"][name]:
            raise ValueError(name)
    xml = ET.fromstring(raw["xml"])
    with np.load(io.BytesIO(raw["npz"]), allow_pickle=False) as archive:
        data = {k: archive[k] for k in ("body_names", "nodes", "xpos", "xquat", "t", "speed")}
    names = ["world", *[b.get("name") for b in xml.findall("worldbody/body")]]
    flex = xml.find("deformable/flex")
    faces = np.fromstring(flex.get("element"), sep=" ", dtype=int).reshape(-1, 3)
    if list(data["body_names"]) != names or flex.get("body").split() != [f"v{i}" for i in range(54)]:
        raise ValueError("node order")
    if faces.shape != (104, 3) or data["nodes"].shape != (frozen["steps"], 54, 3):
        raise ValueError("topology")
    top = GRID[:, 2] == 2
    rest = data["nodes"][0, top].reshape(5, 4, 3)
    for axis, spacing in enumerate((0.069, 0.048)):
        edges = np.linalg.norm(np.diff(rest, axis=axis), axis=-1)
        if not np.allclose(edges, np.hypot(spacing, 0.008)):
            raise ValueError("material dimensions")
    if not np.allclose(data["t"], np.arange(frozen["steps"]) * 0.001):
        raise ValueError("clock")
    if not np.allclose(data["speed"], plan["speed"]):
        raise ValueError("command speed")
    frames = (
        [20, 631]
        if frozen["first"] is not None
        else np.rint(np.arange(13) * 200 / float(data["speed"][0])).astype(int).tolist()
    )
    indices = [names.index(f"v{i}") for i in range(54)]
    if not np.allclose(data["nodes"][frames], data["xpos"][frames][:, indices]):
        raise ValueError("misaligned nodes")
    return xml, faces, data, frames


def rotation(q):
    cross = 2 * np.cross(q[1:], np.eye(3))
    return np.eye(3) + q[0] * cross + np.cross(q[1:], cross)


def cylinder(origin, direction, radius, half):
    """Closest positive side or end-cap intersection in drum coordinates."""
    if SIDE >= 2 * np.pi * radius or SIDE >= 2 * half:
        raise ValueError("print overlaps or overruns drum")
    a = np.sum(direction[..., :2] ** 2, axis=-1)
    b = direction[..., :2] @ origin[:2]
    c = origin[:2] @ origin[:2] - radius**2
    det = b * b - a * c
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (-b - np.sqrt(np.maximum(det, 0))) / a
        keep = (det >= 0) & (t > 0) & (np.abs(origin[2] + t * direction[..., 2]) <= half)
        depth = np.where(keep, t, np.inf)
        for z in (-half, half):
            cap = (z - origin[2]) / direction[..., 2]
            inside = np.sum((origin[:2] + cap[..., None] * direction[..., :2]) ** 2, axis=-1) <= radius**2
            depth = np.where((cap > 0) & inside, np.minimum(depth, cap), depth)
    p = origin + np.where(keep, t, 0)[..., None] * direction
    uv = np.stack([p[..., 2], radius * np.arctan2(p[..., 0], p[..., 1])], axis=-1)
    uv[~keep | (depth != t)] = np.inf
    return depth, uv


def intersection(matrix, rays, uv):
    weights = rays @ np.linalg.inv(matrix)
    total = weights.sum(axis=-1)
    valid = (weights >= -1e-10).all(axis=-1) & (total > 0)
    z = 1 / np.where(valid, total, 1)
    coords = None if uv is None else (weights @ uv) * z[..., None]
    return np.where(valid, z, np.inf), coords


class Sensor:
    def __init__(self, textures, dual=False, texel=None):
        self.texel = texel
        self.dual = dual
        self.tag = 0
        self.entities = np.zeros((N, N), np.uint8)
        self.textures = textures
        self.projected = dict.fromkeys(CODES, 0)
        self.gray = np.full((N, N), 60, np.uint8)
        self.depth = np.full((N, N), np.inf)
        self.owner = np.zeros((N, N), np.uint8)

    def patch(self, world):
        p = world - CAM
        if np.any(p[:, 2] >= 0):
            raise ValueError("geometry behind sensor")
        xy = N / 2 + p[:, :2] * [N, -N] / -p[:, 2:]
        x, y = np.maximum(0, np.floor(xy.min(axis=0)).astype(int))
        u, v = np.minimum(N, np.ceil(xy.max(axis=0)).astype(int))
        if x >= u or y >= v:
            return None
        j, i = np.mgrid[y:v, x:u]
        rays = np.stack([(i + 0.5) / N - 0.5, 0.5 - (j + 0.5) / N, -np.ones_like(i)], axis=-1)
        return (slice(y, v), slice(x, u)), rays

    def paint(self, region, z, uv, name):
        mask = z < self.depth[region]
        self.entities[region][mask] = self.tag
        self.depth[region][mask] = z[mask]
        self.gray[region][mask] = 145
        self.owner[region][mask] = 0
        if name in self.textures:
            on_paper = (np.abs(uv) < SIDE / 2).all(axis=-1)
            self.projected[name] += int((np.isfinite(z) & on_paper).sum())
            ink = mask & on_paper
            paper = self.textures[name]
            x, y = ((uv[ink] * [1, -1] / SIDE + 0.5) * len(paper)).astype(int).T
            self.gray[region][ink] = paper[y, x]
            self.owner[region][ink] = list(CODES).index(name) + 1
            if self.texel is not None:
                self.texel[region][ink] = y * len(paper) + x

    def triangle(self, world, uv=None, name=None):
        patch = self.patch(world)
        if patch is None:
            return
        region, rays = patch
        # Ray = sum_i w_i (vertex_i - camera); normalize weights for perspective-correct material coordinates.
        matrix = world - CAM
        if abs(np.linalg.det(matrix)) < 1e-14:
            return
        z, coords = intersection(matrix, rays, uv)
        self.paint(region, z, coords, name)

    def solid(self, centre, rot, kind, size, name):
        if kind == "cylinder":
            corners = np.array(list(product((-1, 1), repeat=3))) * size[[0, 0, 1]]
            patch = self.patch(centre + corners @ rot)
            if patch is not None:
                region, rays = patch
                z, uv = cylinder((CAM - centre) @ rot.T, rays @ rot.T, *size)
                self.paint(region, z, uv, name)
            return
        if kind != "box":
            raise ValueError(kind)
        if name in ("belt", "floor", "screen") and np.array_equal(rot, np.eye(3)):
            # The optical axis crosses the top rectangle. All visible points lie on that plane.
            depth = CAM[2] - centre[2] - size[2]
            t = ((np.arange(N) + 0.5) / N - 0.5) * depth
            xx = np.abs(CAM[0] + t - centre[0]) <= size[0]
            yy = np.abs(CAM[1] - t - centre[1]) <= size[1]
            mask = yy[:, None] & xx[None, :] & (depth < self.depth)
            self.entities[mask] = self.tag
            self.depth[mask] = depth
            self.owner[mask] = 0
            self.gray[mask] = 145
            return
        for axis in range(3):
            for sign in (-1, 1):
                if (CAM - centre) @ rot[axis] * sign <= size[axis]:
                    continue
                local = (
                    np.roll(np.array([[-1, -1, sign], [1, -1, sign], [1, 1, sign], [-1, 1, sign]]), axis - 2, axis=1)
                    * size
                )
                world = centre + local @ rot
                printed = name in ("box", "letter") and axis == 2 and sign == 1
                for tri in ([0, 1, 2], [0, 2, 3]):
                    if self.dual and printed and name == "box":
                        # Split the material domain at x=0. Two disjoint 70 mm prints on one solid.
                        for direction, code in ((-1, "box"), (1, "letter")):
                            patch = local[tri].copy()
                            patch[:, 0] = direction * np.maximum(direction * patch[:, 0], 0)
                            self.triangle(centre + patch @ rot, patch[:, :2] - [direction * 0.044, 0], code)
                    elif self.dual and name == "letter":
                        self.triangle(world[tri])
                    else:
                        self.triangle(world[tri], local[tri, :2] if printed else None, name if printed else None)


def capture(xml, faces, data, step, textures, control):
    sensor = Sensor(textures)
    world = xml.find("worldbody")
    for i, body in enumerate([world, *world.findall("body")]):
        rot = rotation(data["xquat"][step, i])
        for geom in body.findall("geom"):
            size = np.fromstring(geom.get("size"), sep=" ")
            pos = np.fromstring(geom.get("pos", "0 0 0"), sep=" ")
            centre = data["xpos"][step, i] + pos @ rot
            sensor.solid(centre, rot, geom.get("type"), size, geom.get("name"))
    nodes = data["nodes"][step]
    for tri in faces:
        printed = np.all(GRID[tri, 2] == 2)
        sensor.triangle(nodes[tri], UV[tri] if printed else None, "bag" if printed else None)
    if control == "blocked":
        sensor.solid(CAM - [0, 0, 0.25], np.eye(3), "box", np.array([0.2, 0.2, 0.01]), "screen")
    counts = np.bincount(sensor.owner.ravel(), minlength=len(CODES) + 1)
    return sensor.gray.copy(), dict(zip(CODES, counts[1:].tolist(), strict=True)), sensor.projected


def score(read, name):
    texts = set(read["texts"])
    return dict(
        hit=CODES[name] in texts,
        exclusive=texts == {CODES[name]},
        miss=CODES[name] not in texts,
        neighbor_only=len(texts) == 1 and CODES[name] not in texts and texts.issubset(CODES.values()),
        unknown=sorted(texts - set(CODES.values())),
        conflict=len(texts) > 1,
    )


def run(key):
    xml, faces, data, frames = load_record(key)
    out = HERE / "out" / "mixed_sensor" / key
    out.mkdir(parents=True)
    textures = {}
    for i, (name, text) in enumerate(CODES.items()):
        with Image.open(labels.make_label(out / f"paper{i}.png", text)) as image:
            textures[name] = np.asarray(image.convert("L"))
    jobs = [(i, "diagnostic" if key == "dev_47" else "normal") for i in frames]
    if key != "dev_47":
        jobs.extend((frames[2], kind) for kind in ("blank", "blocked"))
    (out / "plan.json").write_text(json.dumps(jobs))
    rows = []
    for step, control in jobs:
        paper = {name: np.full_like(t, 255) for name, t in textures.items()} if control == "blank" else textures
        rgb, visible, projected = capture(xml, faces, data, step, paper, control)
        read = decode_pixels(rgb)
        path = out / f"{len(rows):03d}.png"
        Image.fromarray(rgb).save(path)
        row = dict(step=step, control=control, visible=visible, projected=projected, read=read, frame=path.name)
        row["png_sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
        if control == "normal":
            row["scores"] = {name: score(read, name) for name in TARGETS}
        rows.append(row)
        with (out / "frames.jsonl").open("a") as stream:
            stream.write(json.dumps(row) + "\n")
    normal = [r for r in rows if r["control"] == "normal"]
    summary = {}
    for name in TARGETS if normal else ():
        stats = [r["scores"][name] for r in normal]
        summary[name] = dict(
            frames=len(stats),
            frame_counts={k: sum(bool(s[k]) for s in stats) for k in stats[0]},
            sample_hit=any(s["hit"] for s in stats),
            sample_exclusive=any(s["exclusive"] for s in stats),
        )
    (out / "summary.json").write_text(json.dumps(summary, indent=2))


DUAL = HERE / "out/dual"
TAGS = ("world", "box", "bag", "drum", "letter", "upright", "large", "cargo")


def observation(xml, faces, data, step, textures, dual, side, *, audit=None):
    texel = np.zeros((N, N), np.int32) if audit is not None else None
    sensor = Sensor(textures, dual, texel)
    s, c = np.sin(np.radians(42)), np.cos(np.radians(42))
    basis = np.array([[1, 0, 0], [0, s, -c], [0, c, s]]) if side else np.eye(3)
    eye = np.array([-0.50, -0.95, 0.90]) if side else CAM
    world = xml.find("worldbody")
    for i, body in enumerate([world, *world.findall("body")]):
        if not body.findall("geom"):
            continue
        sensor.tag = TAGS.index(body.get("name", "world"))
        rot = rotation(data["xquat"][step, i])
        for geom in body.findall("geom"):
            size = np.fromstring(geom.get("size"), sep=" ")
            pos = np.fromstring(geom.get("pos", "0 0 0"), sep=" ")
            centre = data["xpos"][step, i] + pos @ rot
            sensor.solid(
                (centre - eye) @ basis + CAM if side else centre, rot @ basis, geom.get("type"), size, geom.get("name")
            )
    sensor.tag = TAGS.index("bag")
    nodes = data["nodes"][step]
    if side:
        nodes = (nodes - eye) @ basis + CAM
    for tri in faces:
        printed = np.all(GRID[tri, 2] == 2)
        sensor.triangle(nodes[tri], UV[tri] if printed else None, "bag" if printed else None)
    depth = np.rint(np.where(np.isfinite(sensor.depth), sensor.depth, 0) * 1000).astype(np.uint16)
    if audit is not None:
        audit.update(entity=sensor.entities, paper=sensor.owner, texel=texel, distance=sensor.depth)
    return sensor.gray, depth, sensor.entities[::4, ::4].copy()


def dual_capture(key):
    if key not in ("cells_47", "cells_101"):
        raise ValueError(key)
    xml, faces, data, frames = load_record(key)
    out = DUAL / "input"
    private = DUAL / "audit"
    for folder in (out, private):
        if folder.resolve() != folder:
            raise ValueError("linked output")
        folder.mkdir(parents=True, exist_ok=True)
    textures = {}
    for i, (name, text) in enumerate(CODES.items()):
        with Image.open(labels.make_label(private / f"{key}_{i}.png", text)) as image:
            textures[name] = np.asarray(image.convert("L"))
    first = 0 if key == "cells_47" else 14
    for j, step in enumerate([*frames, frames[8 if first == 0 else 2]]):
        path = out / f"{first + j:02d}.npz"
        if path.exists():
            raise FileExistsError(path)
        top, top_depth, entities = observation(xml, faces, data, step, textures, j == 13, False)
        side, side_depth, _ = observation(xml, faces, data, step, textures, j == 13, True)
        np.save(private / f"{first + j:02d}.npy", entities, allow_pickle=False)
        with path.open("xb") as stream:
            np.savez_compressed(stream, top=top, top_depth=top_depth, side=side, side_depth=side_depth)
        print(first + j, step, flush=True)


def check_packets():
    with (HERE / "dual_scores.csv").open() as stream:
        frozen = list(csv.DictReader(stream))
    if len(frozen) != 28:
        raise ValueError("missing packet hashes")
    for index, row in enumerate(frozen):
        path = DUAL / "input" / f"{index:02d}.npz"
        if (
            path.resolve() != path
            or int(row["index"]) != index
            or hashlib.sha256(path.read_bytes()).hexdigest() != row["input_sha256"]
        ):
            raise ValueError("changed input")


def strip_audit(stem, result, bodies):
    private = DUAL / "unwrap"
    rows = []
    with (
        np.load(private / f"{stem}.npz", allow_pickle=False) as strips,
        np.load(DUAL / "input" / f"{stem}.npz", allow_pickle=False) as packet,
    ):
        ids = strips["ids"]
        if not np.array_equal(ids, np.load(DUAL / "prediction" / f"{stem}.npy", allow_pickle=False)):
            raise ValueError("baseline components changed")
        raw = np.concatenate([packet[k].ravel() for k in ("top", "side")])
        depth = np.concatenate([packet[k].ravel() for k in ("top_depth", "side_depth")])
        for trial in result["trials"]:
            group = trial["group"]
            hist = np.bincount(bodies[ids == group])
            purity = hist.max() / hist.sum()
            entity = TAGS[hist.argmax()] if purity >= 0.95 else "mixed"
            row = dict(
                packet=stem,
                group=group,
                entity=entity,
                purity=round(float(purity), 5),
                reason=trial["reason"],
                points=trial["points"],
                radius=trial.get("radius", ""),
                rms=trial.get("rms", ""),
                p95=trial.get("p95", ""),
                top=0,
                side=0,
                missing=0,
                status="",
                raw_texts="",
                complete_texts="",
            )
            if trial["reason"] == "accepted":
                pixels = strips[f"pixels_{group}"]
                src = strips[f"source_{group}"]
                mask = src >= 0
                if src.min() < -1 or src.max() >= raw.size or not np.all(pixels[~mask] == 127):
                    raise ValueError("invalid provenance")
                if not np.array_equal(pixels[mask], raw[src[mask]]) or np.any(depth[src[mask]] == 0):
                    raise ValueError("source pixel mismatch")
                read = trial["read"]
                row.update(
                    top=int(np.sum(mask & (src < raw.size // 2))),
                    side=int(np.sum(src >= raw.size // 2)),
                    missing=int(np.sum(~mask)),
                    status=read["status"],
                    raw_texts=" ".join(read["texts"]),
                    complete_texts=" ".join(c["text"] for c in read["codes"] if c["complete"]),
                )
            rows.append(row)
    return rows


def dual_audit(unwrapped=False):
    """Join immutable predictions with sampled entity IDs only after inference."""
    check_packets()
    details = []
    prediction = DUAL / "prediction"
    rows = []
    for index in range(28):
        stem = f"{index:02d}"
        result = json.loads((prediction / f"{stem}.json").read_text())
        components = np.load(prediction / f"{stem}.npy", allow_pickle=False)
        bodies = np.load(DUAL / "audit" / f"{stem}.npy", allow_pickle=False)
        if components.shape != bodies.shape or components.shape != (400, 400):
            raise ValueError("misaligned audit grid")
        if unwrapped:
            candidate = json.loads((DUAL / "unwrap" / f"{stem}.json").read_text())
            if candidate["baseline"]["assigned"] != result["assigned"]:
                raise ValueError("baseline assignment changed")
            details.extend(strip_audit(stem, candidate, bodies))
            result["assigned"] = candidate["assigned"]
        same = index % 14 == 13
        assigned = result["assigned"]
        first, second = (assigned.get(CODES[name], 0) for name in ("box", "letter"))
        pair = "uncertain" if not first or not second else "same" if first == second else "different"
        row = dict(
            index=index,
            source="cells_47" if index < 14 else "cells_101",
            control="same" if same else "normal",
            pair=pair,
            unknown=" ".join(sorted(set(assigned) - set(CODES.values()))),
        )
        for view, read in zip(("top", "side"), result["reads"], strict=True):
            row[view] = read["status"]
            row[view + "_texts"] = " ".join(read["texts"])
        for name, text in CODES.items():
            expected = "box" if same and name == "letter" else name
            group = assigned.get(text, 0)
            row[name + "_id"] = group
            row[name + "_purity"] = ""
            row[name + "_owner"] = ""
            if not group:
                row[name] = "uncertain" if text in assigned else "miss"
                continue
            hist = np.bincount(bodies[components == group])
            owner = TAGS[hist.argmax()]
            purity = hist.max() / hist.sum()
            row[name + "_purity"] = round(float(purity), 5)
            row[name + "_owner"] = owner
            row[name] = "mixed" if purity < 0.95 else "correct" if owner == expected else "wrong"
        row["input_sha256"] = hashlib.sha256((DUAL / "input" / f"{stem}.npz").read_bytes()).hexdigest()
        rows.append(row)
    if unwrapped:
        with (DUAL / "unwrap" / "fits.csv").open("x") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(details[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(details)
    with (DUAL / ("unwrap/scores.csv" if unwrapped else "scores.csv")).open("x") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    if sys.argv[1] == "verify-input":
        check_packets()
    elif sys.argv[1] == "audit-unwrap":
        dual_audit(True)
    elif sys.argv[1] == "audit":
        dual_audit()
    elif sys.argv[1] == "dual":
        dual_capture(sys.argv[2])
    else:
        run(sys.argv[1])
