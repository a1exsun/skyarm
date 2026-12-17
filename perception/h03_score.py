"""Post-seal pose and decoded-corner audit. No prediction or plant imports."""

import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path("perception/out/h03_read")


def errors(pose, center, rotation):
    if not pose:
        return None
    yaw = np.degrees(np.arctan2(rotation[1, 1], rotation[0, 1]))
    height = center[2] + abs(rotation[2]) @ [0.03, 0.05, 0.04]
    return dict(
        center_mm=1000 * np.hypot(pose["x"] - center[0], pose["y"] - center[1]),
        yaw_deg=abs((pose["yaw"] - yaw + 90) % 180 - 90),
        height_mm=1000 * abs(pose["height"] - height),
        length_mm=abs(1000 * pose["length"] - 100),
        width_mm=abs(1000 * pose["width"] - 60),
    )


def on_print(corners, depth, focal, center, rotation):
    u, v = np.rint(corners).astype(int).T
    if np.any((u < 0) | (u >= 1280) | (v < 0) | (v >= 800)):
        return False
    d = depth[v, u]
    world = np.column_stack(((u - 639.5) * d / focal, (399.5 - v) * d / focal, 1.4 - d))
    local = (world - center) @ rotation
    return bool(np.max(abs(local[:, :2])) <= 0.0275 and np.max(abs(local[:, 2] + 0.0401)) <= 0.001)


def main():
    sealed = json.loads((ROOT / "sealed.json").read_text())
    raw = (ROOT / "predictions.jsonl").read_bytes()
    predictions = list(map(json.loads, raw.splitlines()))
    if sealed["counts"] != [117350, 117350] or len(predictions) != 8:
        raise ValueError("incomplete evidence")
    rows = []
    for i, (ref, pred) in enumerate(zip(sealed["frames"], reversed(predictions), strict=True)):
        path = ROOT / "public" / f"{i:02}.npz"
        camera = ("feed_top", "read_top")[i % 2]
        step = (0, 15999)[(i // 2) % 2]
        if (
            not hashlib.sha256(path.read_bytes()).hexdigest() == pred["sha256"] == ref["sha256"]
            or ref["camera"] != camera
            or ref["step"] != step
            or abs(ref["t"] - (step + 1) * 0.002) > 1e-8
        ):
            raise ValueError("unpaired exposure")
        result = pred["result"]
        rotation = np.array(ref["rotation"]).reshape(3, 3)
        center = np.array(ref["center"])
        e = errors(result["pose"], center, rotation)
        within = e is not None and all(value <= (1 if key == "yaw_deg" else 2) for key, value in e.items())
        read = result["read"]
        expected = ["SA18572643"] if i in (2, 3) else []
        with np.load(path, allow_pickle=False) as a:
            depth = a["depth"]
            source = [on_print(code["corners"], depth, float(a["focal"]), center, rotation) for code in read["codes"]]
        ok = (
            read["texts"] == expected
            and read["status"] == ("ok" if expected else "none")
            and result["associated"] == expected
            and all(source)
        )
        rows.append(
            dict(
                **pred,
                camera=camera,
                step=step,
                expected=expected,
                on_print=source,
                errors=e,
                within=within,
                read_pass=ok,
                passed=ok and (step == 0 or within),
            )
        )
    with (ROOT / "scores.json").open("x") as stream:
        print(
            json.dumps(dict(predictions=hashlib.sha256(raw).hexdigest(), rows=rows), indent=2, allow_nan=False),
            file=stream,
        )


if __name__ == "__main__":
    main()
