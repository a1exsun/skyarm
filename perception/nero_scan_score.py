"""Join a sealed prediction stream with the fixed six-case reference."""

import hashlib
import json
from pathlib import Path

ROOT = Path("perception/out/nero_scan")
EXPECTED = [["SA18572643"], ["SA28371564"], ["SA75298143"], [], ["SA18572643", "SA28371564"], []]


def main():
    frames = json.loads((ROOT / "frames.json").read_text())
    predictions = list(map(json.loads, (ROOT / "predictions.jsonl").read_text().splitlines()))
    rows = []
    for i, (feed, scan, read, expected) in enumerate(
        zip(frames[::2], frames[1::2], reversed(predictions), EXPECTED, strict=True)
    ):
        for shot, (frame, camera, path) in enumerate(
            ((feed, "feed_top", ROOT / f"feed_{i:02}.png"), (scan, "scan_top", ROOT / "public" / f"{i:02}.png")), 1
        ):
            if (
                frame["shot"] != shot
                or frame["camera"] != camera
                or frame["t"] != 0
                or frame["geometry_t"] != 0
                or hashlib.sha256(path.read_bytes()).hexdigest() != frame["sha256"]
            ):
                raise ValueError("unsynchronised frame")
        if read["sha256"] != scan["sha256"]:
            raise ValueError("unpaired read")
        status = ("none", "ok", "conflict")[len(expected)]
        rows.append(
            dict(
                feed=feed,
                scan=scan,
                read=read,
                expected=expected,
                passed=read["texts"] == expected and read["status"] == status,
            )
        )
    with (ROOT / "scores.json").open("x") as stream:
        print(json.dumps(rows, indent=2), file=stream)


if __name__ == "__main__":
    main()
