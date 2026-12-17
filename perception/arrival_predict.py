"""Anonymous packet predictions. No scene, trajectory or scoring input."""

import hashlib
import json
from pathlib import Path

from perception.belt_predict import read_packet
from perception.belt_select import clicks, select, synchronized

ROOT = Path("perception/out/arrival")


def main():
    with (ROOT / "predictions.jsonl").open("x") as out:
        for i in reversed(range(7)):
            path = ROOT / "public" / f"{i:02}.npz"
            meta = path.with_suffix(".json")
            if meta.resolve() != meta.absolute():
                raise ValueError("redirected receipt")
            raw = meta.read_bytes()
            header = json.loads(raw)
            if (
                set(header) != {"sha256", "shot", "t", "geometry_t", "receipt"}
                or hashlib.sha256(path.read_bytes()).hexdigest() != header["sha256"]
                or header["shot"] != 1
                or not synchronized(header["t"], header["geometry_t"])
            ):
                raise ValueError("unpaired trigger")
            rgb, d, focal = read_packet(path)
            picks = [select(rgb, d, focal, p, header["receipt"]) for p in clicks(d) + [[0, 0]]]
            print(json.dumps(dict(meta=hashlib.sha256(raw).hexdigest(), picks=picks), allow_nan=False), file=out)


if __name__ == "__main__":
    main()
