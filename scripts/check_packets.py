"""Check ordered public inputs independently of inference. No answers or arrays are passed to the reader."""

import csv
import hashlib
import json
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


def file_digest(path):
    if path.resolve() != path or not path.is_file():
        raise ValueError(f"missing or redirected frozen file: {path}")
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").digest()


def check_file(path, digest):
    if file_digest(path).hex() != digest:
        raise ValueError(f"changed frozen evidence: {path}")


CALIBRATION = "db07c1fe32bb3ee8bf52a2080ecb55d542ce525211e78e00fe80aa1104d074c3"
READINGS = "c3e55cd78156e4a6138d821faaf58adae10e32493041d94da13799ffc1a0e1c5"


def check_pairs(original, paired, candidates):
    """Recompute inclusion from provenance without using the expected text."""
    remaining = list(candidates)
    for old, new in zip(original, paired, strict=True):
        fields = ("frame", "kind", "angle", "focal")
        if any(old[k] != new[k] for k in fields) or (old["status"], old["texts"]) != (
            new["native"],
            new["native_texts"],
        ):
            raise ValueError("changed native pair")
        for method, key in (("native", "texts"), ("strip", "raw_texts")):
            matches = [r for r in remaining if r["frame"] == old["frame"] and r["method"] == method]
            remaining = [r for r in remaining if r not in matches]
            texts = (old if method == "native" else new)[key].split()
            if [r["text"] for r in matches] != texts:
                raise ValueError("missing candidate evidence")
            if method == "strip":
                accepted = [r["text"] for r in matches if int(r["missing"]) == 0]
                if new["accepted"].split() != accepted or new["combined"].split() != sorted(
                    set(old["texts"].split() + accepted)
                ):
                    raise ValueError("unsupported or dropped candidate")
    if remaining:
        raise ValueError("unexpected candidate evidence")


def check_drum(inputs):
    table = BASE / "drum_calibration.csv"
    check_file(table, CALIBRATION)
    with table.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    expected = [[f, a, "marked"] for f in (1600, 4096) for a in (0, 10, -10, 20, -20, 30, -30, 40, -40, 60, -60)]
    expected.extend([f, a, k] for f in (1600, 4096) for a, k in ((0, "blank"), (180, "back")))
    if [[int(r["focal"]), int(r["angle"]), r["kind"]] for r in rows] != expected or [
        int(r["frame"]) for r in rows
    ] != list(range(26)):
        raise ValueError("changed calibration jobs")
    table = BASE / "drum_pair.csv"
    sources = BASE / "drum_sources.csv"
    with table.open(newline="") as a, sources.open(newline="") as b:
        paired = list(csv.DictReader(a))
        check_pairs(rows, paired, list(csv.DictReader(b)))
    check_file(table, "62a0aa10f6c6c62bea9f57a3399915ee153836365ba6d04baeb865b9d471d7c7")
    check_file(sources, "4806a970a11cabaadafc747ab26c1255b76e273835965f47820ae4884aade83f")
    if inputs:
        root = BASE / "out/drum_calibration"
        check_file(root / "results.csv", CALIBRATION)
        plan = root / "plan.json"
        if plan.resolve() != plan or json.loads(plan.read_text()) != expected:
            raise ValueError("changed calibration plan")
        readings = hashlib.sha256()
        for i, row in enumerate(rows):
            check_file(root / f"{i:02d}.png", row["png_sha256"])
            check_file(BASE / "out/drum_pair/input" / f"{i:02d}.npz", paired[i]["packet_sha256"])
            readings.update(file_digest(root / f"{i:02d}.json"))
        if readings.hexdigest() != READINGS:
            raise ValueError("changed calibration readings or corners")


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
    check_drum(inputs)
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
