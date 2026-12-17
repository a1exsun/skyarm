"""Independent reference check after all native camera predictions have been sealed."""

import hashlib
import json
from pathlib import Path

ROOT = Path("perception/out/under_scan")
EXPECTED = ("SA18572643", "SA75298143", "SA75298143", None, None)


def main():
    checks = list(map(json.loads, (ROOT / "checks.jsonl").read_text().splitlines()))
    reads = list(map(json.loads, (ROOT / "predictions.jsonl").read_text().splitlines()))
    rows = []
    for i, (check, read, text) in enumerate(zip(checks, reversed(reads), EXPECTED, strict=True)):
        digest = hashlib.sha256((ROOT / "public" / f"{i:02}.png").read_bytes()).hexdigest()
        if not digest == check["sha256"] == read["sha256"] or check["steps"] != 15250 or check["exposure"] != 8750:
            raise ValueError("unpaired frame")
        clear = all(check[key] > 0 for key in ("margin_px", "arm_gap_mm", "support_gap_mm", "belt_entry_mm"))
        ok = read["status"] == ("ok" if text else "none") and read["texts"] == ([text] if text else [])
        rows.append(dict(check=check, read=read, expected=text, visible=clear, correct=ok))
    with (ROOT / "scores.json").open("x") as stream:
        print(json.dumps(rows, indent=2), file=stream)


if __name__ == "__main__":
    main()
