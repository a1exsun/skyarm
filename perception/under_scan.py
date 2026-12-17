"""Decode only complete native RGB camera arrays."""

import hashlib
import io
import json
from pathlib import Path

import numpy as np
from PIL import Image

from perception import decoder

ROOT = Path("perception/out/under_scan")


def decode_pixels(rgb):
    if type(rgb) is not np.ndarray or rgb.shape != (1024, 2880, 3) or rgb.dtype != np.uint8:
        raise ValueError("expected native under RGB")
    read = decoder.decode(rgb, 0, "under")
    return {key: read[key] for key in ("status", "codes", "texts", "errors", "ms")}


def main():
    with (ROOT / "predictions.jsonl").open("x") as stream:
        for i in reversed(range(5)):
            path = ROOT / "public" / f"{i:02}.png"
            if path.resolve() != path.absolute():
                raise ValueError("redirected frame")
            raw = path.read_bytes()
            with Image.open(io.BytesIO(raw)) as image:
                rgb = np.array(image)
            read = decode_pixels(rgb)
            print(json.dumps(dict(sha256=hashlib.sha256(raw).hexdigest(), **read)), file=stream)


if __name__ == "__main__":
    main()
