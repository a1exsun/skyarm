"""Read-only finite triangle checks on n01. All distances in metres."""

import hashlib
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent / "out/nero_soft_grip"


def dot(a, b):
    return np.sum(a * b, axis=-1)


def closest(t, p):
    """Compare the plane projection (if inside) with all three closed edges."""
    a, b, c = t.transpose(1, 0, 2)
    n = np.cross(b - a, c - a)
    if np.any(dot(n, n) == 0):
        raise ValueError("degenerate face")
    affine = (
        np.stack([dot(n, np.cross(u - p, v - p)) for u, v in ((b, c), (c, a), (a, b))], axis=1) / dot(n, n)[:, None]
    )
    weights = affine.copy()
    best = np.where(affine.min(1) >= 0, dot(n, p - a) ** 2 / dot(n, n), np.inf)
    for i in range(3):
        j = (i + 1) % 3
        e = t[:, j] - t[:, i]
        w = p - t[:, i]
        r = np.clip(dot(e, w) / dot(e, e), 0, 1)
        d = w - r[:, None] * e
        take = dot(d, d) < best
        best[take] = dot(d, d)[take]
        weights[take] = 0
        weights[take, i] = 1 - r[take]
        weights[take, j] = r[take]
    return np.sqrt(best), weights, affine


def separation(a, b):
    """Vertex/face and edge/edge candidates. Require a matching separating-plane certificate."""
    pairs = []
    for x, y in ((a, b), (b, a)):
        _, w, _ = closest(np.repeat(y[None], 3, axis=0), x)
        pairs.extend((p, q) if x is a else (q, p) for p, q in zip(x, w @ y, strict=True))
    for p, u in zip(a, np.roll(a, -1, axis=0) - a, strict=True):
        for q, v in zip(b, np.roll(b, -1, axis=0) - b, strict=True):
            r, s = np.linalg.lstsq(np.stack([u, -v], axis=1), q - p, rcond=None)[0]
            if 0 <= r <= 1 and 0 <= s <= 1:
                pairs.append((p + r * u, q + s * v))
    p, q = min(pairs, key=lambda pair: np.linalg.norm(pair[1] - pair[0]))
    distance = np.linalg.norm(q - p)
    if distance <= 1e-12 or (b @ (q - p)).min() - (a @ (q - p)).max() < distance * (distance - 1e-11):
        raise ValueError("separation not certified")
    return distance, p, q


def read(path, digest, keys):
    with (ROOT / path).open("rb") as f:
        if hashlib.file_digest(f, "sha256").hexdigest() != digest:
            raise ValueError(path)
        f.seek(0)
        with np.load(f, allow_pickle=False) as z:
            return [z[k] for k in keys.split()]


def audit():
    faces, radii = read(
        "s01/press/model.npz",
        "4b239ea92b5129adfe2997f9934fe89c72a8b0a4a1bdffd7799a36a231aa23db",
        "flex_elem flex_radius",
    )
    nodes, count, flex, elem, pos, frame, dist, force, jac = read(
        "n01/native.npz",
        "05f251353738479c7ba90bad97f7d053e8d291c2fc1808d47ce79d17e881f714",
        "flexvert_xpos ncon contact_flex contact_elem contact_pos contact_frame contact_dist contact_force jac_485",
    )
    tables = (faces.reshape(-1, 3)[:136], faces.reshape(-1, 3)[136:] + 70)
    offsets = np.r_[0, count].cumsum()
    step = np.repeat(np.arange(len(count)), count)
    err = np.zeros(len(step))
    for side in (0, 1):
        for layer, table in enumerate(tables):
            ix = np.flatnonzero(flex[:, side] == layer)
            if not len(ix):
                continue
            if np.any(elem[ix, side] < 0):
                raise ValueError("unexpected vertex")
            d, _, _ = closest(nodes[step[ix, None], table[elem[ix, side]]], pos[ix])
            err[ix] = np.maximum(err[ix], abs(d - abs(radii[layer] + dist[ix] / 2)))
    bad = np.flatnonzero(err > 0.001)
    print("bad, loaded", len(bad), sum(force[bad, 0] > 0))
    for i in (bad[0], err.argmax()):
        k = step[i]
        print(k, i - offsets[k], elem[i], pos[i] * 1000, dist[i] * 1000, err[i] * 1000, force[i])
        if tuple(flex[i]) != (0, 1):
            raise ValueError("unexpected witness pair")
        triangles = []
        for s, table in enumerate(tables):
            ids = table[elem[i, s]]
            t = nodes[k, ids]
            triangles.append(t)
            projected = pos[i] + (2 * s - 1) * frame[i, :3] * (radii[s] + dist[i] / 2)
            d, w, aff = closest(t[None], pos[i, None])
            ds = closest(nodes[k, table], projected[None])[0]
            print(
                ids,
                "mm",
                d * 1000,
                "weights",
                w,
                "affine",
                aff,
                "projected mm",
                ds[elem[i, s]] * 1000,
                ds.argmin(),
                ds.min() * 1000,
            )
            surface = pos[i] + (2 * s - 1) * frame[i, :3] * dist[i] / 2
            print("surface excess mm", (closest(t[None], surface[None])[0][0] - radii[s]) * 1000)
            if k == 33 and i - offsets[k] == 485:
                load = (force[i, : len(jac)] @ jac)[:315].reshape(-1, 3)
                print("weight error", abs(load[ids, 2] / load[ids, 2].sum() - w[0]).max())
        d, p, q = separation(*triangles)
        print("nearest mm", p * 1000, q * 1000, "gap mm", (d - radii.sum()) * 1000)
        n = (q - p) / d
        midpoint = (p + q + (radii[0] - radii[1]) * n) / 2
        print("static reference mm", midpoint * 1000, "shift mm", np.linalg.norm(midpoint - pos[i]) * 1000)
        for t, r in zip(triangles, radii, strict=True):
            check = closest(t[None], midpoint[None])[0][0]
            print("reference error mm", abs(check - abs(r + (d - radii.sum()) / 2)) * 1000)


if __name__ == "__main__":
    audit()
