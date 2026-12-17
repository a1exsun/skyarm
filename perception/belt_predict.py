"""Reverse-order batch adapter. No scene or scoring imports."""

import hashlib
import json
from pathlib import Path

import numpy as np

from perception.belt_pose import estimate

ROOT = Path("perception/out/belt_pose")


def read_packet(path):
    if path.resolve() != path.absolute():
        raise ValueError("redirected input")
    with np.load(path, allow_pickle=False) as data:
        if (
            sorted(data.files) != ["depth", "focal", "rgb"]
            or data["focal"].shape != ()
            or data["focal"].dtype != np.float64
        ):
            raise ValueError("invalid observation")
        return data["rgb"], data["depth"], float(data["focal"])


def main():
    with (ROOT / "predictions.jsonl").open("x") as stream:
        for index in reversed(range(10)):
            path = ROOT / "public" / f"{index:02}.npz"
            pose = estimate(*read_packet(path))
            record = dict(sha256=hashlib.sha256(path.read_bytes()).hexdigest(), pose=pose)
            print(json.dumps(record, allow_nan=False), file=stream)


if __name__ == "__main__":
    main()
