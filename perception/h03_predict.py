"""Anonymous input adapter. No labels, plant state, receipts or scoring imports."""

import hashlib
import json
from pathlib import Path

import numpy as np

from perception.top_read import inspect_frame

ROOT = Path("perception/out/h03_read")


def main():
    with (ROOT / "predictions.jsonl").open("x") as stream:
        for i in reversed(range(8)):
            path = ROOT / "public" / f"{i:02}.npz"
            if path.resolve() != path.absolute():
                raise ValueError("redirected input")
            with np.load(path, allow_pickle=False) as a:
                if (
                    sorted(a.files) != ["depth", "focal", "rgb"]
                    or a["focal"].shape != ()
                    or a["focal"].dtype != np.float64
                ):
                    raise ValueError("invalid observation")
                result = inspect_frame(a["rgb"], a["depth"], float(a["focal"]), [640, 400])
            print(
                json.dumps(dict(sha256=hashlib.sha256(path.read_bytes()).hexdigest(), result=result), allow_nan=False),
                file=stream,
            )


if __name__ == "__main__":
    main()
