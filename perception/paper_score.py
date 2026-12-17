"""Post-seal audit only. No controller, assembly or decoder imports."""

import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path("perception/out/paper_pair/p01")
A, B = "SA18572643", "SA28371564"
EXPECTED = ([], [A], [B], [A, B])


def assess(expected, result, sources):
    read = result["read"]
    status = ("none", "ok", "conflict")[len(expected)]
    complete = (
        sorted(c["text"] for c in read["codes"]) == expected == read["texts"]
        and read["status"] == status
        and not read["errors"]
    )
    ownership = (
        complete
        and result["inside"] == [True] * len(expected)
        and sources == [True] * len(expected)
        and result["associated"] == (expected if len(expected) == 1 else [])
        and result["reasons"] == ([] if len(expected) == 1 else [status])
    )
    return dict(
        complete=complete,
        ownership=ownership,
        partial=len(expected) == 2 and len(read["texts"]) == 1,
        texts=read["texts"],
        associated=result["associated"],
        sources=sources,
        reasons=result["reasons"],
    )


def measure(pose, center, r):
    if pose is None:
        return None
    col = np.argmax(np.linalg.norm(r[:2], axis=0))
    yaw = np.degrees(np.arctan2(r[1, col], r[0, col]))
    return [
        float(x)
        for x in (
            1000 * np.linalg.norm(center[:2] - [pose["x"], pose["y"]]),
            abs(1000 * (pose["height"] - center[2]) - 30),
            abs(1000 * pose["length"] - 60),
            abs(1000 * pose["width"] - 60),
            abs((pose["yaw"] - yaw + 45) % 90 - 45),
        )
    ]


def on_paper(code, expected, quads, depth, focal, cam):
    xy = np.asarray(code["corners"])
    if (
        code["text"] not in expected
        or xy.shape != (4, 2)
        or not np.isfinite(xy).all()
        or len(np.unique(xy, axis=0)) != 4
    ):
        return False
    h, w = depth.shape
    u, v = np.rint(xy).astype(int).T
    if not ((u >= 0) & (v >= 0) & (u < w) & (v < h)).all():
        return False
    d = depth[v, u]
    xyz = np.column_stack((cam[0] + (u - (w - 1) / 2) * d / focal, cam[1] + ((h - 1) / 2 - v) * d / focal, 1.4 - d))
    q = quads[int(code["text"] == B)]
    a, b = (q[1] - q[0]) / 0.028, (q[3] - q[0]) / 0.028
    local = xyz - q.mean(axis=0)
    return bool(np.max(abs(local @ np.stack([a, b]).T)) <= 0.014 and max(abs(local @ np.cross(a, b))) <= 0.001)


def packet(folder, info, h, shot, t, camera):
    path = folder / f"{h}_{shot}.npz"
    if (
        hashlib.sha256(path.read_bytes()).hexdigest() != info["sha256"]
        or info["shot"] != shot
        or info["camera"] != camera
        or not abs(info["t"] - t) < 1e-8
    ):
        raise ValueError("frame mismatch")
    with np.load(path, allow_pickle=False) as data:
        f = float(data["focal"])
        d = data["depth"]
        rgb = data["rgb"]
        if rgb.shape != (h, h * 8 // 5, 3) or rgb.dtype != np.uint8 or d.dtype != np.float32:
            raise ValueError("invalid packet")
        if (
            d.shape != (h, h * 8 // 5)
            or f != info["focal"]
            or not abs(f - h / 2 / np.tan(np.radians((45 if shot == 1 else 11.5) / 2))) < 1e-6
        ):
            raise ValueError("calibration")
    return d, f


def score(i, ref, matched):
    folder = ROOT / f"{i:02}"
    raw = (folder / "prediction.json").read_bytes()
    if hashlib.sha256(raw).hexdigest() != ref["predicted"]:
        raise ValueError("prediction changed")
    row = json.loads(raw)
    request = row["request"]
    center = np.array(ref["center"])
    rotation = np.array(ref["rotation"]).reshape(3, 3)
    quads = np.array(ref["vertices"]) @ rotation.T + center
    e = measure(request["pose"], center, rotation)
    t = ref["trace"]["steps"] * 0.002
    expected = EXPECTED[i % 4]
    depth, f = packet(folder, row["wide"], 800, 1, t, "feed_top")
    wide = request.get("wide", {})
    loc = bool(wide.get("matched") and e and max(e[:4]) <= 2 and e[4] <= 1)
    wide_read = wide.get("read")
    wide_sources = [on_paper(c, expected, quads, depth, f, (0, 0)) for c in wide_read["codes"]] if wide_read else []
    lens = request["lens"]
    if len(row["scans"]) != 2 * int(lens is not None) or row["step"] + 1 != ref["trace"]["steps"]:
        raise ValueError("incomplete pair")
    scans = []
    for j, scan in enumerate(row["scans"]):
        h = (800, 1000)[j]
        depth, f = packet(folder, scan["info"], h, j + 2, t, lens)
        cam = ((0.0, -0.30)[int(lens[5])], (0.0, -0.18, 0.18)[int(lens[7])])
        result = scan["result"]
        if (
            scan["height"] != h
            or result["shot"] != j + 2
            or result["lens"] != lens
            or result["pose"] != request["pose"]
        ):
            raise ValueError("scan pairing")
        sources = [on_paper(c, expected, quads, depth, f, cam) for c in result["read"]["codes"]]
        uv = (quads[:, :, :2] - cam) * f / (1.4 - quads[:, :, 2:])
        margin = np.min(np.array([0.8 * h, 0.5 * h]) - abs(uv), axis=(1, 2))
        audit = assess(expected, result, sources)
        scans.append(
            dict(
                **audit,
                height=h,
                margin_px=margin.tolist(),
                passed=matched and loc and all(wide_sources) and audit["ownership"],
                codes=result["read"]["codes"],
                errors=result["read"]["errors"],
                frame=scan["info"],
                infer_ms=scan["infer_ms"],
            )
        )
    return dict(
        index=i,
        trace=ref["trace"],
        prediction=ref["predicted"],
        matched=matched,
        expected=expected,
        status=row["receipt"]["status"],
        pose=request["pose"],
        errors=e,
        located=loc,
        wide=row["wide"],
        locate_ms=row["locate_ms"],
        wide_read=wide_read,
        wide_sources=wide_sources,
        reasons=request["reasons"],
        scans=scans,
    )


def main():
    refs = [json.loads((ROOT / f"{i:02}" / "sealed.json").read_bytes()) for i in range(8)]
    rows = []
    for start in (0, 4):
        group = refs[start : start + 4]
        matched = all(ref["trace"] == group[0]["trace"] for ref in group)
        rows.extend(score(start + i, ref, matched) for i, ref in enumerate(group))
    print(json.dumps(rows, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
