"""Independent reference in millimetres and degrees from the registered fixture table."""

import hashlib
import json
import math
from pathlib import Path

ROOT = Path("perception/out/belt_pose")
# Expected visible major axis: +x-up large carton has its 290 mm side along rotated +y.
REFERENCE = (
    ("b7", 300, 0, 0, 350, 250, 200),
    ("square", -14, 33, 37, 60, 60, 60),
    ("large", 281, 48, -27, 400, 290, 140),
    ("letter", 18, 205, 61, 230, 155, 12),
    ("drum", 0, -65, -32, 420, 60, 60),
    ("bag", 0, 0, 0, 315, 225, 20),
    ("edge", 309, 181, 17, 350, 250, 200),
    ("upright", 300, 0, 119, 290, 140, 400),
    ("pair", 0, 0, 0, 126, 60, 60),
    ("b7", 316, -53, 73, 350, 250, 200),
)


def score(p, ref):
    kind, x, y, angle, length, width, height = ref
    result = dict(kind=kind, pose=p)
    if "x" in p:
        period = 90 if kind == "square" else 180
        errors = dict(
            center=math.hypot(x - p["x"] * 1000, y - p["y"] * 1000),
            yaw=abs((angle - p["yaw"] + period / 2) % period - period / 2),
            length=abs(p["length"] * 1000 - length),
            width=abs(p["width"] * 1000 - width),
            height=abs(p["height"] * 1000 - height - 0.2),
        )
        result["errors"] = errors
    if kind in ("edge", "upright", "pair"):
        result["pass"] = bool(p["reasons"])
    elif kind in ("b7", "large", "square"):
        result["pass"] = (
            not p["reasons"]
            and "errors" in result
            and all(
                value <= ((1 if kind == "square" else 0.5) if name == "yaw" else 2) for name, value in errors.items()
            )
        )
    return result


def main():
    fixtures = json.loads((ROOT / "fixtures.json").read_text())
    predictions = [json.loads(line) for line in (ROOT / "predictions.jsonl").read_text().splitlines()]
    rows = []
    for i, (fixture, prediction, ref) in enumerate(zip(fixtures, reversed(predictions), REFERENCE, strict=True)):
        digest = hashlib.sha256((ROOT / "public" / f"{i:02}.npz").read_bytes()).hexdigest()
        if not digest == fixture["sha256"] == prediction["sha256"]:
            raise ValueError("unpaired observation")
        rows.append(dict(sha256=digest, **score(prediction["pose"], ref)))
    with (ROOT / "scores.json").open("x") as stream:
        print(json.dumps(rows, indent=2, allow_nan=False), file=stream)


if __name__ == "__main__":
    main()
