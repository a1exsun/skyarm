"""Check ordered public inputs independently of inference. No answers or arrays are passed to the reader."""

import csv
import hashlib
import sys
from pathlib import Path

BASE = Path(__file__).resolve().parents[1] / "perception"
# SHA-256 of the 28 concatenated lowercase hex digests, in acquisition order.
FROZEN = "ebb05c32cc55357265daaac966242f0274eaef382d57e317a1b7e44399095d2c"


def verify(digests):
    if len(digests) != 28 or any(len(d) != 64 for d in digests):
        raise ValueError("expected 28 dual-view packet hashes")
    if hashlib.sha256("".join(digests).encode("ascii")).hexdigest() != FROZEN:
        raise ValueError("dual-view packet changed or reordered")


def check(inputs):
    if inputs:
        digests = []
        for i in range(28):
            path = BASE / "out/dual/input" / f"{i:02d}.npz"
            if path.resolve() != path or not path.is_file():
                raise ValueError(f"missing or redirected input {i}")
            with path.open("rb") as stream:
                digests.append(hashlib.file_digest(stream, "sha256").hexdigest())
    else:
        with (BASE / "dual_scores.csv").open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        if [int(r["index"]) for r in rows] != list(range(28)):
            raise ValueError("dual-view manifest order")
        digests = [r["input_sha256"] for r in rows]
    verify(digests)


if __name__ == "__main__":
    if sys.argv[1:] not in ([], ["--inputs"]):
        sys.exit("usage: check_packets.py [--inputs]")
    check(bool(sys.argv[1:]))
