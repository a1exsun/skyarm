"""Offline reference and print audit after all public predictions have been sealed."""

import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path("perception/out/f01_read")
A, B = "SA18572643", "SA28371564"
EXPECTED = ([A], [B], [A, B], [B], [A], [])
STATUS = ("stopped",) * 6 + ("height", "edge", "incomplete", "section", "height", "incomplete")


def measure(pose, center, r, half):
    if not pose:
        return None
    up = np.argmax(abs(r[2]))
    long, short = sorted((i for i in range(3) if i != up), key=lambda i: -half[i])
    period = 90 if half[long] == half[short] else 180
    angle = np.degrees(np.arctan2(r[1, long], r[0, long]))
    return dict(
        center_mm=1000 * np.linalg.norm(center[:2] - [pose["x"], pose["y"]]),
        height_mm=1000 * abs(pose["height"] - center[2] - abs(r[2]) @ half),
        length_mm=1000 * abs(pose["length"] - 2 * half[long]),
        width_mm=1000 * abs(pose["width"] - 2 * half[short]),
        angle_deg=abs((pose["yaw"] - angle + period / 2) % period - period / 2),
    )


def source(i, code, data, lens, center, r, half):
    x, y = (0.0, 0.0) if lens is None else ((0.0, -0.30)[int(lens[5])], (0.0, -0.18, 0.18)[int(lens[7])])
    corners = np.asarray(code.get("corners"))
    if corners.shape != (4, 2) or not np.isfinite(corners).all() or len(np.unique(corners, axis=0)) != 4:
        return False
    u, v = np.rint(corners).astype(int).T
    if not ((u >= 0) & (v >= 0) & (u < 1280) & (v < 800)).all() or code["text"] not in EXPECTED[i]:
        return False
    d = data["depth"][v, u]
    f = float(data["focal"])
    world = np.column_stack((x + (u - 639.5) * d / f, y + (399.5 - v) * d / f, 1.4 - d))
    local = (world - center) @ r
    axis = (1, 2, 2, 0, 2, 2)[i]
    sign = (-1, 1, 1, 1, -1, -1)[i]
    if i == 2:
        local[:, 0] -= -0.036 if code["text"] == A else 0.036
    return bool(
        max(abs(local[:, axis] - sign * (half[axis] + 0.0001))) <= 0.001
        and np.max(abs(np.delete(local, axis, axis=1))) <= (0.0275 if i in (0, 3) else 0.035)
    )


def score(i):
    folder = ROOT / f"{i:02}"
    ref = json.loads((folder / "sealed.json").read_bytes())
    raw = (folder / "prediction.json").read_bytes()
    if hashlib.sha256(raw).hexdigest() != ref["prediction"]:
        raise ValueError("prediction changed")
    row = json.loads(raw)
    result = row["result"]
    lens = result["lens"]
    if (
        len(row["frames"]) != 1 + int(lens is not None)
        or row["receipt"]["status"] != STATUS[i]
        or row["step"] + 1 != ref["steps"]
        or not abs(row["t"] - ref["steps"] * 0.002) < 1e-8
    ):
        raise ValueError("wrong exposure")
    center = np.array(ref["center"])
    r = np.array(ref["rotation"]).reshape(3, 3)
    half = np.array(ref["half"])
    support = []
    for j, digest in enumerate(row["frames"]):
        path = folder / f"{j}.npz"
        if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError("frame changed")
        read = result.get("wide", {}).get("read") if not j else result["read"]
        if read:
            with np.load(path, allow_pickle=False) as data:
                support.extend(source(i, code, data, lens if j else None, center, r, half) for code in read["codes"])
    row.update(contacts=ref["contacts"], prediction=ref["prediction"], support=support)
    if i >= 6:
        row.update(passed=lens is None and not result["associated"] and result["reasons"] == ["arrival_unconfirmed"])
        return row
    e = measure(result["pose"], center, r, half)
    pose_ok = e is not None and all(v <= (1 if k == "angle_deg" else 2) for k, v in e.items())
    expected = EXPECTED[i]
    read = result.get("read", {})
    unique = expected if len(expected) == 1 else []
    status = "ok" if unique else ("conflict" if expected else "none")
    ok = (
        read.get("texts") == expected
        and read.get("status") == status
        and not read.get("errors")
        and sorted(code["text"] for code in read["codes"]) == expected
        and result.get("inside") == [True] * len(expected)
        and len(support) >= len(expected)
        and result["associated"] == unique
        and all(support)
    )
    row.update(errors=e, pose_ok=pose_ok, read_ok=ok, passed=ok and pose_ok)
    return row


if __name__ == "__main__":
    rows = [score(i) for i in range(12)]
    with (ROOT / "scores.json").open("x") as stream:
        print(json.dumps(rows, indent=2, allow_nan=False), file=stream)
