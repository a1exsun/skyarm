"""Read recorded mixed-feed states. No simulator, replay, model compilation or frame edits."""

import argparse
import hashlib
import io
import itertools
import json
import re
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT.parent / "sim/out/mixed_feed"


# Seed, shot, first recorded millisecond, stride in ms, output frames at 24 fps.
CUTS = (
    (47, "queue", 0, 10, 30),
    (47, "drum", 318, 16, 30),
    (101, "bag", 0, 8, 24),
    (101, "queue", 200, 24, 24),
    (101, "drum", 821, 40, 30),
    (101, "queue", 2021, 40, 24),
)


def cut_frames(index, case):
    check(0 <= index < len(CUTS), "cut index")
    seed, shot, start, stride, count = CUTS[index]
    check(case == f"v2/cells/{seed}_soft_1000us", "wrong cut source")
    return [(shot, (start + k * stride) / 1000) for k in range(count)]


def caption(index, t):
    seed, _, _, stride, _ = CUTS[index]
    return f"{seed} 组   ·   {t:.3f} s   ·   {stride * 24 / 1000:.3f}×"


def check(valid, msg):
    if not valid:
        raise ValueError(msg)


def output(tag):
    out = ROOT / "out"
    check(out.resolve() == out and re.fullmatch(r"[a-zA-Z0-9_-]+", tag), "unsafe output")
    folder = out / tag
    folder.mkdir(exist_ok=False)
    return folder


def rot(q, v):
    u = q[..., 1:]
    cross = 2 * np.cross(u, v)
    return v + q[..., :1] * cross + np.cross(u, cross)


def vec(node, key, default=""):
    return np.array([float(v) for v in node.get(key, default).split()])


def read(case, hashes=None):
    path = SOURCE / case
    check(
        path != SOURCE and not Path(case).is_absolute() and path.resolve() == path and path.is_relative_to(SOURCE),
        "unsafe source",
    )
    raw = {}
    for ext in ("xml", "npz"):
        file = path.parent / (path.name + "." + ext)
        check(not file.is_symlink(), "linked input")
        raw[ext] = file.read_bytes()
    actual = {k: hashlib.sha256(v).hexdigest() for k, v in raw.items()}
    parts = path.relative_to(SOURCE).parts
    status = "pilot"
    if parts[0] == "aus_v1":
        table = SOURCE / "v2/frozen.sha256"
        check(table.resolve() == table, "linked hashes")
        expected = {line.split()[1]: line.split()[0] for line in table.read_text().splitlines()}
        check(all(expected.get(case + "." + k) == h for k, h in actual.items()), "v1 hash mismatch")
        status = "frozen"
    elif parts[:2] != ("v2", "pilot"):
        check(parts[0] == "v2", "unknown format")
        ledger = path.parent / "ledger.jsonl"
        check(ledger.resolve() == ledger, "linked ledger")
        entries = [json.loads(line) for line in ledger.read_text().splitlines()]
        validate_ledger(entries, path.name, actual)
        status = "ledger"
    if hashes is not None:
        check(actual == hashes, "changed recording")
    with np.load(io.BytesIO(raw["npz"]), allow_pickle=False) as archive:
        data = {
            k: archive[k]
            for k in ("t", "speed", "nodes", "xpos", "xquat", "geom_names", "body_names", "contacts", "spin", "stroke")
        }
    record = Record(case, actual, ET.fromstring(raw["xml"]), data)
    record.status = status
    return record


def validate_ledger(entries, name, hashes):
    rows = [e for e in entries if e["stem"] == name and e["status"] != "audit"]
    check([e["status"] for e in rows] == ["planned", "started", "done"], "missing or repeated run")
    check(rows[0]["xml_sha256"] == hashes["xml"] and rows[-1]["npz_sha256"] == hashes["npz"], "ledger mismatch")


def blocked(target, center, q, size):
    inv = q * [1, -1, -1, -1]
    offset = rot(inv, target - center)
    direction = rot(inv, np.array([0.0, -1.0, 0.0]))
    low, high = 0.0, 1 + target[1]
    for a, b, r in zip(offset, direction, size, strict=True):
        if abs(b) < 1e-10:
            if abs(a) > r:
                return False
            continue
        u, v = sorted(((-r - a) / b, (r - a) / b))
        low, high = max(low, u), min(high, v)
    return bool(low <= high)


def cell_extent(geoms, body):
    """Verify that all boxes tile one centered cuboid before probing its outer edges."""
    cells = {k: v for k, v in geoms.items() if k.startswith("cell_")}
    check(set(cells) == {f"cell_{i}_{j}" for i in range(6) for j in range(4)}, "cell grid")
    half = cells["cell_0_0"][2]
    for name, (owner, kind, size, offset) in cells.items():
        _, i, j = name.split("_")
        expected = half * [2 * int(i) - 5, 2 * int(j) - 3, 0]
        check(
            owner == body
            and kind == "box"
            and np.array_equal(half, size)
            and np.allclose(offset, expected, atol=1e-10, rtol=0),
            "cell layout",
        )
    return half * [6, 4, 1]


class Record:
    def __init__(self, case, hashes, xml, z):
        self.case, self.hashes, self.z = case, hashes, z
        self.t = z["t"]
        self.dt = float(xml.find("option").get("timestep"))
        n = len(self.t)
        check(self.dt > 0 and n > 1 and np.allclose(self.t, np.arange(n) * self.dt, atol=1e-10, rtol=0), "clock")
        for k in ("t", "speed", "nodes", "xpos", "xquat", "contacts", "spin", "stroke"):
            check(np.isfinite(z[k]).all() and (k == "contacts" or len(z[k]) == n), k)
        world = xml.find("worldbody")
        self.bodies = ["world"] + [b.get("name") for b in world.findall("body")]
        check(self.bodies == list(z["body_names"]) and len(set(self.bodies)) == len(self.bodies), "body order")
        check(
            z["xpos"].shape == (n, len(self.bodies), 3) and z["xquat"].shape == (n, len(self.bodies), 4), "pose shape"
        )
        check(np.max(abs(np.linalg.norm(z["xquat"], axis=2) - 1)) < 1e-7, "nonunit quaternion")
        self.geoms = {}
        for i, b in enumerate([world, *world.findall("body")]):
            for g in b.findall("geom"):
                name = g.get("name")
                check(
                    name not in self.geoms
                    and not {"quat", "fromto", "euler", "axisangle", "xyaxes", "zaxis"} & set(g.keys()),
                    "geom",
                )
                size = vec(g, "size")
                kind = g.get("type")
                check(
                    kind in ("box", "cylinder") and len(size) == (3 if kind == "box" else 2) and min(size) > 0, "size"
                )
                self.geoms[name] = (i, kind, size, vec(g, "pos", "0 0 0"))
        check(list(self.geoms) == list(z["geom_names"]), "geom order")
        flex = xml.find("deformable/flex")
        self.radius = float(flex.get("radius"))
        self.faces = vec(flex, "element").reshape(-1, 3)
        check(np.array_equal(self.faces, self.faces.astype(int)), "noninteger mesh")
        self.faces = self.faces.astype(int)
        rest = vec(flex, "vertex").reshape(-1, 3)
        nodes = z["nodes"]
        self.rigid = flex.get("body") == "shell"
        ids = [self.bodies.index(b) for b in flex.get("body").split()]
        check(nodes.shape == (n, len(rest), 3) and len(ids) in (1, len(rest)), "node count")
        check(self.faces.min() == 0 and self.faces.max() < len(rest), "bad vertex")
        edges = Counter((a, b) for tri in self.faces for a, b in zip(tri, np.roll(tri, -1), strict=True))
        check(all(a != b and count == 1 and edges[b, a] == 1 for (a, b), count in edges.items()), "open mesh")
        for start in range(0, n, 256):
            sl = slice(start, start + 256)
            expect = z["xpos"][sl, ids] + rot(z["xquat"][sl, ids], rest)
            check(np.max(abs(nodes[sl] - expect)) < 1e-8, "skin pose")
            triangles = nodes[sl][:, self.faces]
            a, b, d = triangles.transpose(2, 0, 1, 3)
            check(np.all(np.linalg.norm(np.cross(b - a, d - a), axis=-1) > 1e-12), "collapsed triangle")
        self.uv = rest_uv(nodes[0], self.faces)
        c = z["contacts"]
        check(c.ndim == 2 and c.shape[1] == 10 and len(c) > 0, "contact shape")
        check(np.array_equal(c[:, :5], c[:, :5].astype(int)) and np.all(np.diff(c[:, 0]) >= 0), "contact order")
        check(c[0, 0] >= 0 and c[-1, 0] < n and c[:, 6].min() >= -1e-8, "contact range")
        g, e = c[:, 1:3], c[:, 3:5]
        check(
            g.min() >= -1
            and g.max() < len(self.geoms)
            and e.min() >= -1
            and e.max() < len(self.faces)
            and np.array_equal(g == -1, e != -1),
            "contact ids",
        )
        self.travel = np.r_[0, np.cumsum(np.diff(self.t) * z["speed"][:-1])]
        centered = nodes - nodes.mean(1, keepdims=True)
        u, _, v = np.linalg.svd(centered.transpose(0, 2, 1) @ centered[0])
        fit = u @ v
        check(np.all(np.linalg.det(fit) > 0), "reflected fit")
        self.rms = np.sqrt(np.mean(np.sum((centered @ fit - centered[0]) ** 2, axis=2), axis=1)) * 1000
        if self.rigid:
            check(self.rms.max() < 1e-5, "rigid distortion")
        self.metrics = {
            "max_rms_mm": float(self.rms.max()),
            "max_depth_mm": float(max(0, -c[:, 5].min()) * 1000),
            "deepest_row": int(c[:, 5].argmin()),
            "deepest_contact": c[c[:, 5].argmin()].tolist(),
        }
        if "plate" in self.geoms:
            plate = list(self.geoms).index("plate")
            hits = c[(g == plate).any(1)]
            self.normal = np.bincount(hits[:, 0].astype(int), weights=hits[:, 6], minlength=n)
            hold = (self.t >= 1) & (self.t < 1.1)
            check(self.t[-1] >= 1.85, "short press")
            self.metrics["mean_N"] = float(self.normal[hold].mean())
        else:
            self.queue()

    def queue(self):
        if any(k.startswith("cell_") for k in self.geoms):
            self.metrics["cargo_half_m"] = cell_extent(self.geoms, self.bodies.index("cargo")).tolist()
            self.metrics["belt_width_m"] = float(2 * self.geoms["belt"][2][1])
            ids = list(self.geoms)
            c = self.z["contacts"]
            for rail in ("rail_l", "rail_r"):
                pair = [ids.index("drum"), ids.index(rail)]
                hits = c[np.all(np.sort(c[:, 1:3], axis=1) == sorted(pair), axis=1) & (c[:, 6] > 0)]
                self.metrics[rail + "_first"] = hits[0].tolist() if len(hits) else None
        body, _, (radius, half), _ = self.geoms["drum"]
        q = self.z["xquat"][:, body]
        x, y, a = (rot(q, v) for v in np.eye(3))
        self.roll = np.r_[0, np.cumsum(abs(np.sum(x[1:] * y[:-1], axis=1)))]
        pos = self.z["xpos"][:, body]
        self.over = (
            abs(pos[:, 1])
            + half * abs(a[:, 1])
            + radius * np.sqrt(np.maximum(0, 1 - a[:, 1] ** 2))
            - self.geoms["belt"][2][1]
        ) * 1000
        self.metrics.update(
            roll_rad=float(self.roll[-1]),
            spin_integral_rad=float(np.sum(abs(self.z["spin"])) * self.dt),
            peak_overhang_mm=float(max(0, self.over.max())),
            peak_frame=int(self.over.argmax()),
        )

    def crossings(self, i):
        if "cargo_half_m" in self.metrics:
            body = self.bodies.index("cargo")
            center, q = self.z["xpos"][i, body], self.z["xquat"][i, body]
            half = np.array(self.metrics["cargo_half_m"])
        else:
            center, q = self.pose(i, "cargo")
            half = self.geoms["cargo"][2]
        return edge_crossings(self.z["nodes"][i], self.faces, center, q, half)

    def pose(self, i, name):
        body, _, _, offset = self.geoms[name]
        q = self.z["xquat"][i, body]
        return self.z["xpos"][i, body] + rot(q, offset), q

    def frame(self, t):
        check(0 <= t <= self.t[-1], "outside recording")
        i = int(abs(self.t - t).argmin())
        c = self.z["contacts"]
        lo, hi = np.searchsorted(c[:, 0], [i, i + 1])
        result = dict(
            frame=i,
            t=float(self.t[i]),
            requested=t,
            travel_m=float(self.travel[i]),
            rms_mm=float(self.rms[i]),
            contact_slice=[int(lo), int(hi)],
            contacts=c[lo:hi].tolist(),
            poses={name: [x.tolist() for x in self.pose(i, name)] for name in self.geoms},
            nodes_sha256=hashlib.sha256(self.z["nodes"][i].tobytes()).hexdigest(),
        )
        if "plate" in self.geoms:
            result["normal_N"] = float(self.normal[i])
        else:
            result["letter_center_blocked"] = blocked(
                self.pose(i, "letter")[0], *self.pose(i, "box"), self.geoms["box"][2]
            )
            result.update(roll_rad=float(self.roll[i]), overhang_mm=float(max(0, self.over[i])))
        return result


def edge_crossings(vertices, faces, center, q, half):
    """Proper segment/face interior crossings only. Absence is not a containment proof."""
    corners = np.array(list(itertools.product((-1, 1), repeat=3))) * half
    world = center + rot(q, corners)
    a, b, c = vertices[faces].transpose(1, 0, 2)
    hits = []
    for i, j in itertools.combinations(range(8), 2):
        if i ^ j not in (1, 2, 4):
            continue
        delta = world[j] - world[i]
        matrix = np.stack([b - a, c - a, np.broadcast_to(-delta, a.shape)], axis=2)
        det = np.linalg.det(matrix)
        active = np.abs(det) > 1e-12
        coords = np.zeros_like(a, dtype=float)
        coords[active] = np.linalg.solve(matrix[active], (world[i] - a[active])[..., None])[..., 0]
        u, v, t = coords.T
        for k in np.flatnonzero((u > 0) & (v > 0) & (u + v < 1) & (t > 0) & (t < 1)):
            hits.append(
                dict(
                    edge=[i, j],
                    face=int(k),
                    nodes=faces[k].tolist(),
                    fraction=float(t[k]),
                    outward=bool(det[k] < 0),
                    xyz=(world[i] + t[k] * delta).tolist(),
                )
            )
    return hits


def rest_uv(points, faces):
    # Box mapping per triangle in the initial principal frame; indices stay fixed throughout.
    _, _, basis = np.linalg.svd(points - points.mean(0), full_matrices=False)
    p = ((points - points.mean(0)) @ basis.T)[faces]
    axis = np.argmax(abs(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])), axis=1)
    return np.stack([np.delete(tri, k, axis=1) for tri, k in zip(p, axis, strict=True)])


def paired(a, b):
    check(not a.rigid and b.rigid and "plate" in a.geoms and "plate" in b.geoms, "press pair")
    check(
        np.array_equal(a.t, b.t)
        and np.array_equal(a.z["stroke"], b.z["stroke"])
        and np.allclose(a.z["nodes"][0], b.z["nodes"][0], atol=1e-8, rtol=0)
        and np.array_equal(a.faces, b.faces)
        and a.radius == b.radius,
        "different setups",
    )
    for name in ("belt", "plate", "cargo"):
        check(
            np.array_equal(a.geoms[name][2], b.geoms[name][2])
            and all(
                np.allclose(x, y, atol=1e-8, rtol=0) for x, y in zip(a.pose(0, name), b.pose(0, name), strict=True)
            ),
            "initial pose",
        )
    loads = [a.metrics["mean_N"], b.metrics["mean_N"], 6]
    return max(loads) - min(loads) <= 0.1


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cases", nargs="+")
    ap.add_argument("--crossings", type=float, help="test cargo edges at nearest recorded time in seconds")
    args = ap.parse_args()
    for case in args.cases:
        r = read(case)
        if args.crossings is not None:
            i = r.frame(args.crossings)["frame"]
            r.metrics["probe_frame"] = i
            r.metrics["crossings"] = r.crossings(i)
        print(json.dumps({"case": case, "hashes": r.hashes, "dt": r.dt, **r.metrics}, allow_nan=False))
