"""Post-seal scoring in millimetres and degrees. No inference or simulator imports."""

import hashlib
import json
import math
from pathlib import Path

import numpy as np

ROOT = Path("perception/out/arrival")


def compare(item, pose):
    x, y, z = item["center"]
    rotation = np.array(item["rotation"]).reshape(3, 3)
    sizes = np.array(item["size"])
    if sizes[2] == 0:
        axis = 2
        length, width = 2 * sizes[1], 2 * sizes[0]
        height = z + abs(rotation[2, 2]) * sizes[1] + np.linalg.norm(rotation[2, :2]) * sizes[0]
    else:
        top = np.argmax(abs(rotation[2]))
        axis, other = sorted((i for i in range(3) if i != top), key=lambda i: -sizes[i])
        length, width = 2 * sizes[axis], 2 * sizes[other]
        height = z + abs(rotation[2]) @ sizes
    angle = math.degrees(math.atan2(rotation[1, axis], rotation[0, axis]))
    period = 90 if length == width else 180
    errors = dict(
        center=1000 * math.hypot(x - pose["x"], y - pose["y"]),
        height=1000 * abs(height - pose["height"]),
        length=1000 * abs(length - pose["length"]),
        width=1000 * abs(width - pose["width"]),
        yaw=abs((angle - pose["yaw"] + period / 2) % period - period / 2),
    )
    ok = all(value <= 2 for key, value in errors.items() if key != "yaw") and errors["yaw"] <= (
        1 if period == 90 else 0.5
    )
    return dict(errors=errors, within=ok)


def main():
    predictions = ROOT / "predictions.jsonl"
    rows = list(map(json.loads, predictions.read_text().splitlines()))
    fixtures = json.loads((ROOT / "sealed.json").read_text())
    output = []
    for i, (row, fixture) in enumerate(zip(reversed(rows), fixtures, strict=True)):
        packet = ROOT / "public" / f"{i:02}.npz"
        raw = packet.with_suffix(".json").read_bytes()
        header = json.loads(raw)
        if (
            not row["meta"] == fixture["meta"] == hashlib.sha256(raw).hexdigest()
            or hashlib.sha256(packet.read_bytes()).hexdigest() != header["sha256"]
        ):
            raise ValueError("stale frame")
        picks = row["picks"]
        items = sorted(fixture["items"], key=lambda item: -item["center"][0])
        ordered = sorted(picks[:-1], key=lambda p: -(p["pose"] or {}).get("x", -1))
        for pick, item in zip(ordered, items, strict=False):
            if pick["pose"] and "x" in pick["pose"]:
                pick.update(compare(item, pick["pose"]))
        output.append(
            dict(
                name=fixture["name"],
                status=header["receipt"]["status"],
                meta=row["meta"],
                stop=fixture["stop"],
                step=fixture["step"],
                count_delta=len(ordered) - len(items),
                picks=ordered,
                blank=picks[-1],
            )
        )
    report = dict(predictions=hashlib.sha256(predictions.read_bytes()).hexdigest(), cases=output)
    with (ROOT / "scores.json").open("x") as f:
        print(json.dumps(report, indent=2, allow_nan=False), file=f)


if __name__ == "__main__":
    main()
