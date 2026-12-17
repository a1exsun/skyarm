"""Post-seal P03 audit. No runtime, fixture construction or recognition imports."""

import hashlib
import json
from pathlib import Path

import numpy as np

from perception import paper_score

ROOT = Path("perception/out/paper_pair/p03")
BASE = "e10914d2544b0396a68072dc641797653617eb9dcf68654c36c386cc8a854fa0"
AXES = {f"offset_{i}": (0.1, y) for i, y in enumerate((0, -0.16, 0.16, -0.28, 0.28))}
A, B = "SA18572643", "SA28371564"
EXPECTED = ([], [A], [B], [A, B]) * 2 + ([A, B], [A], [A, B], [B])


def checked(path, digest):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError("changed evidence")
    return json.loads(raw)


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
    flag = origin + rays * 1.279
    blocked = active & (d > 1.279) & (abs(flag[..., 0] - x) <= 0.006) & (abs(flag[..., 1] + 0.2) <= 0.24)
    seen = blocked & (abs(depth[v, u] - 1.279) <= 0.002)
    return dict(active=int(active.sum()), projected=int(blocked.sum()), confirmed=int(seen.sum()), hit=bool(seen.any()))


def assess(expected, result, sources, occlusion):
    read = result["read"]
    correct = (
        sorted(c["text"] for c in read["codes"]) == expected == read["texts"]
        and read["status"] == ("none", "ok", "conflict")[len(expected)]
        and not read["errors"]
    )
    full = "outline" in result and not {"unknown_edge", "interior_gap"}.intersection(result["reasons"])
    if full != result["full"]:
        raise ValueError("inconsistent contour")
    local = sources == [True] * len(expected) and correct
    associated = result["associated"]
    wrong = bool(
        associated and (not local or not full or len(expected) != 1 or associated != expected or occlusion is not None)
    )
    passed = (
        local
        and full
        and result["support"] == [True] * len(expected)
        and associated == (expected if len(expected) == 1 else [])
        and result["reasons"] == ([] if len(expected) == 1 else ["unsupported_or_not_single"])
    )
    if occlusion is not None:
        passed = (
            occlusion["hit"]
            and not associated
            and not full
            and "foreground_or_invalid" in result["reasons"]
            and len(sources) == len(read["codes"])
            and all(sources)
        )
    return dict(
        correct=correct, local=local, full=full, misassigned=wrong, accepted=passed, shadow=occlusion, sources=sources
    )


def audit(i, seal, baseline):
    folder = ROOT / f"{i:02}"
    ref = checked(folder / "sealed.json", seal)
    row = checked(folder / "prediction.json", ref["predicted"])
    trace = ref["trace"]
    path = folder / "clearance.npy"
    if hashlib.sha256(path.read_bytes()).hexdigest() != ref["clearance"]:
        raise ValueError("changed clearance")
    gaps = np.load(path, allow_pickle=False)
    if gaps.shape != (trace["steps"], 4 if i >= 10 else 2) or not np.isfinite(gaps).all() or np.min(gaps) <= 0:
        raise ValueError("missing clearance")
    match = i >= 8 or trace == baseline[i]["trace"]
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
        p01_match=match if i < 8 else None,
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
        hit = shadow(depth, f, cam, quads[i - 10], (-0.010, 0.019)[i - 10]) if i >= 10 else None
        return sources, hit

    wide_sources = []
    if "wide" in row:
        wide_sources, hit = inspect(
            row["wide"], 800, 1, "feed_top", (0, 0), request.get("wide", {}).get("read", {"codes": []})
        )
        result.update(wide_sources=wide_sources, wide_shadow=hit)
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
        verdict = assess(expected, pred, sources, hit)
        result["scans"].append(
            dict(
                height=h,
                tested=True,
                **verdict,
                prediction=pred,
                passed=match and located and all(wide_sources) and verdict["accepted"],
            )
        )
    return result


def main(seal_digest):
    baseline = checked(Path("perception/paper_pair_scores.json"), BASE)
    seals = checked(ROOT / "seal.json", seal_digest)
    if len(seals) != 12:
        raise ValueError("incomplete batches")
    rows = [audit(i, s, baseline) for i, s in enumerate(seals)]
    raw = json.dumps(rows, allow_nan=False, indent=2).encode()
    if sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file()) + len(raw) > 144 * 2**20:
        raise ValueError("p03 capacity")
    with (ROOT / "audit.json").open("x") as stream:
        json.dump(rows, stream, allow_nan=False, indent=2)
