"""Check ordered public inputs independently of inference. No answers or arrays are passed to the reader."""

import csv
import hashlib
import sys
from pathlib import Path

BASE = Path(__file__).resolve().parents[1] / "perception"
# SHA-256 of the 28 concatenated lowercase hex digests, in acquisition order.
FROZEN = "ebb05c32cc55357265daaac966242f0274eaef382d57e317a1b7e44399095d2c"


PREDICTION = {
    "unwrap.py": "e11b0c5cc2fc166a131028302c2890fc72cd31f2f34681e0ed48f6c94efb873c",
    "instances.py": "6976de16de7d07e813bc7c20802b10842d7a5f94af9ef2300fea5944efcb10d7",
    "decoder.py": "1ac9ced16d1a3a64e83d0422612a212d72b1b0b8684d63d15070af23d80610ae",
    "v3_frozen.sha256": "969791c109e21c3d72f6ef731966e18086bc4bc7a97c2192f89aace453652090",
}


def check_file(path, digest):
    if path.resolve() != path or not path.is_file():
        raise ValueError(f"missing or redirected frozen file: {path}")
    with path.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != digest:
            raise ValueError(f"changed v3 evidence: {path}")


def check_predictions(inputs):
    for name, digest in PREDICTION.items():
        check_file(BASE / name, digest)
    pending = {f"unwrap/{i:02d}.{ext}" for i in range(28) for ext in ("json", "npz")}
    pending.update(f"audit/cells_{seed}_{i}.png" for seed in (47, 101) for i in range(4))
    for line in (BASE / "v3_frozen.sha256").read_text().splitlines():
        digest, name = line.split()
        if name not in pending:
            raise ValueError(f"duplicate or unregistered v3 file: {name}")
        pending.remove(name)
        if inputs:
            check_file(BASE / "out/dual" / name, digest)
    if pending:
        raise ValueError(f"missing v3 evidence: {sorted(pending)}")


def verify(digests):
    if len(digests) != 28 or any(len(d) != 64 for d in digests):
        raise ValueError("expected 28 dual-view packet hashes")
    if hashlib.sha256("".join(digests).encode("ascii")).hexdigest() != FROZEN:
        raise ValueError("dual-view packet changed or reordered")


def check(inputs):
    check_predictions(inputs)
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
