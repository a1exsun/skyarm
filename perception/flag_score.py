"""Post-seal P04 audit. No runtime, fixture construction or recognition imports."""

import hashlib
import json
from pathlib import Path

import numpy as np

from perception import outline_score, paper_score

ROOT = Path("perception/out/paper_pair/p04")
BASE = "9b053db9195c77343120e824c6aa9ee31e1edb0997de3deb9baadb99980b8dc6"
AXES = {f"offset_{i}": (0.1, y) for i, y in enumerate((0, -0.16, 0.16, -0.28, 0.28))}
A, B = "SA18572643", "SA28371564"
EXPECTED = ([], [A], [B], [A, B]) * 3
FLAGS = (None, 0.09150, 0.09365)
checked = outline_score.checked


def shadow(depth, f, cam, q, x):
    """Intersect native centre rays with the active QR plane and the opaque flag top."""
    h, w = depth.shape
    origin = np.array([*cam, 1.4])
    center = q.mean(axis=0)
    a, b = (q[1] - q[0]) / 0.028, (q[3] - q[0]) / 0.028
    n = np.cross(a, b)
    uv = (q[:, :2] - cam) * [f, -f] / (1.4 - q[:, 2:]) + [(w - 1) / 2, (h - 1) / 2]
    lo = np.maximum(0, np.floor(uv.min(axis=0)).astype(int))
    hi = np.minimum([w, h], np.ceil(uv.max(axis=0)).astype(int) + 1)
    v, u = np.mgrid[lo[1] : hi[1], lo[0] : hi[0]]
    rays = np.stack([(u - (w - 1) / 2) / f, ((h - 1) / 2 - v) / f, -np.ones_like(u)], axis=-1)
    d = ((center - origin) @ n) / (rays @ n)
    local = origin + rays * d[..., None] - center
    active = np.maximum(abs(local @ a), abs(local @ b)) <= 0.0091875
    flag = origin + rays * 0.0995
    blocked = np.zeros_like(active)
    if x is not None:
        blocked = active & (d > 0.0995) & (abs(flag[..., 0] - x) <= 0.00095) & (abs(flag[..., 1] + 0.028) <= 0.032)
    near = active & (abs(depth[v, u] - 0.0995) <= 0.002)
    seen = near & blocked
    valid = active.any() and np.isfinite(depth[v, u][active]).all() and (depth[v, u][active] > 0).all()
    return dict(
        active=int(active.sum()),
        projected=int(blocked.sum()),
        near=int(near.sum()),
        confirmed=int(seen.sum()),
        hit=bool(valid and seen.sum() >= 0.95 * active.sum()),
        clear=bool(valid and not blocked.any() and not near.any()),
    )


def assess(expected, pred, sources, slots, side):
    read = pred["read"]
    if side is None:
        verdict = outline_score.assess(expected, pred, sources, None)
        verdict["accepted"] &= all(s["clear"] for s in slots)
        return verdict | dict(slots=slots, visible=expected)
    visible = [text for text in expected if text != (A, B)[side]]
    correct = (
        sorted(c["text"] for c in read["codes"]) == visible == read["texts"]
        and not read["errors"]
        and read["status"] == ("ok" if visible else "none")
    )
    local = correct and sources == [True] * len(visible)
    hit = slots[side]["hit"] and slots[1 - side]["clear"]
    wrong = bool(pred["associated"])
    accepted = hit and local and not wrong and not pred["full"] and pred["reasons"] == ["foreground_or_invalid"]
    return dict(
        slots=slots,
        visible=visible,
        correct=correct,
        local=local,
        full=pred["full"],
        misassigned=wrong,
        accepted=accepted,
        sources=sources,
        shadow=hit,
    )


def wide_pair(folder, info, i, seals):
    first = ROOT / f"{i % 4:02}"
    ref = checked(first / "sealed.json", seals[i % 4])
    control = checked(first / "prediction.json", ref["predicted"])
    if "wide" not in control:
        return False, False

    def arrays(directory, metadata):
        path = directory / "public/800_1.npz"
        if hashlib.sha256(path.read_bytes()).hexdigest() != metadata["sha256"]:
            raise ValueError("changed wide frame")
        with np.load(path, allow_pickle=False) as data:
            return data["depth"], data["rgb"]

    a, b = arrays(first, control["wide"])
    c, d = arrays(folder, info)
    return np.array_equal(a, c), np.array_equal(b, d)


def audit(i, seals, baseline):
    side = None if i < 4 else i // 4 - 1
    folder = ROOT / f"{i:02}"
    ref = checked(folder / "sealed.json", seals[i])
    row = checked(folder / "prediction.json", ref["predicted"])
    trace = ref["trace"]
    path = folder / "clearance.npy"
    if hashlib.sha256(path.read_bytes()).hexdigest() != ref["clearance"]:
        raise ValueError("changed clearance")
    gaps = np.load(path, allow_pickle=False)
    if gaps.shape != (trace["steps"], 4 if i >= 4 else 2) or not np.isfinite(gaps).all() or np.min(gaps) <= 0:
        raise ValueError("missing clearance")
    match = trace == baseline[i % 4]["trace"]
    request = row["request"]
    lens = request["lens"]
    if row["step"] + 1 != trace["steps"] or len(row["scans"]) != 2 * int(lens is not None):
        raise ValueError("incomplete pair")
    center = np.asarray(ref["center"])
    r = np.asarray(ref["rotation"]).reshape(3, 3)
    quads = np.asarray(ref["vertices"]) @ r.T + center
    errors = paper_score.measure(request["pose"], center, r)
    located = bool(
        row["receipt"]["status"] == "stopped"
        and request.get("wide", {}).get("matched")
        and errors
        and max(errors[:4]) <= 2
        and errors[4] <= 1
    )
    expected = EXPECTED[i]
    result = dict(
        index=i,
        expected=expected,
        trace=trace,
        p03_match=match,
        errors=errors,
        located=located,
        minimum_mm=(1000 * gaps.min(axis=0)).tolist(),
        worst_step=gaps.argmin(axis=0).tolist(),
        prediction=ref["predicted"],
        status=row["receipt"]["status"],
        upstream=request["reasons"],
        scans=[],
    )
    t = trace["steps"] * 0.002

    def inspect(info, h, shot, name, cam, read):
        depth, f = paper_score.packet(folder / "public", info, h, shot, t, name)
        sources = [paper_score.on_paper(c, expected, quads, depth, f, cam) for c in read["codes"]]
        if not abs(info["near_m"] - (0.223324 if shot == 1 else 0.066997)) < 1e-6:
            raise ValueError("near plane mismatch")
        return sources, [shadow(depth, f, cam, q, FLAGS[i // 4]) for q in quads]

    wide_ok = False
    wide_sources = []
    if "wide" in row:
        wide_sources, hit = inspect(
            row["wide"], 800, 1, "feed_top", (0, 0), request.get("wide", {}).get("read", {"codes": []})
        )
        same_depth, same_rgb = wide_pair(folder, row["wide"], i, seals)
        wide_ok = same_depth and all(v["clear"] for v in hit) and all(wide_sources)
        result.update(wide_sources=wide_sources, wide_shadow=hit, same_depth=same_depth, same_rgb=same_rgb)
    elif lens is not None:
        raise ValueError("missing wide frame")
    for j, h in enumerate((800, 1000)):
        if lens is None:
            result["scans"].append(dict(height=h, tested=False, passed=False))
            continue
        scan = row["scans"][j]
        if scan["height"] != h or request["reasons"]:
            raise ValueError("unrequested exposure")
        pred = scan["result"]
        sources, hit = inspect(scan["info"], h, j + 2, lens, AXES[lens], pred["read"])
        verdict = assess(expected, pred, sources, hit, side)
        result["scans"].append(
            dict(
                height=h,
                tested=True,
                **verdict,
                prediction=pred,
                passed=match and located and wide_ok and lens == "offset_0" and verdict["accepted"],
            )
        )
    return result


def main(seal_digest):
    baseline = checked(Path("perception/outline_scores.json"), BASE)
    seals = checked(ROOT / "seal.json", seal_digest)
    if len(seals) != 12:
        raise ValueError("incomplete batches")
    rows = [audit(i, seals, baseline) for i in range(12)]
    raw = json.dumps(rows, allow_nan=False, indent=2).encode()
    if sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file()) + len(raw) > 144 * 2**20:
        raise ValueError("p04 capacity")
    with (ROOT / "audit.json").open("x") as stream:
        json.dump(rows, stream, allow_nan=False, indent=2)
