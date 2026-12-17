"""Barcode reader for camera frames. Input is raw pixels only.

This module must not import mujoco, labels, router or any scene/truth source; test_perception checks its imports.
It never guesses: a symbol that fails its checksum is reported as an error, not as a code.
"""

import re
import time

import numpy as np
import zxingcpp
from PIL import Image

ID = re.compile(r"SA\d{8}")
FORMATS = zxingcpp.BarcodeFormat.QRCode | zxingcpp.BarcodeFormat.Code128
# zxing's 1D reader scans rows and columns only, so a Code128 near 45 deg in-plane is never crossed end to end.
# A second pass on the frame rotated by this angle closes that gap. It always runs, so a second (old) label
# at 45 deg still raises a conflict even when an upright label was already read.
DIAG = 45.0


def _corners(p, back=None):
    pts = [[p.top_left.x, p.top_left.y], [p.top_right.x, p.top_right.y],
           [p.bottom_right.x, p.bottom_right.y], [p.bottom_left.x, p.bottom_left.y]]  # fmt: skip
    return pts if back is None else [[round(c, 1) for c in back(x, y)] for x, y in pts]


def _passes(gray):
    """(image, formats, map back to original pixel coords) for the upright and the 45 deg rotated pass."""
    yield gray, FORMATS, None
    w, h = gray.size
    rot = gray.rotate(DIAG, Image.BILINEAR, expand=True, fillcolor=255)
    c, s = np.cos(np.radians(DIAG)), np.sin(np.radians(DIAG))
    cx, cy, rx, ry = w / 2, h / 2, rot.width / 2, rot.height / 2
    # PIL turns the picture counter-clockwise on screen (y down); undo that rotation about the centres
    yield (
        rot,
        zxingcpp.BarcodeFormat.Code128,
        lambda x, y: (cx + (x - rx) * c - (y - ry) * s, cy + (x - rx) * s + (y - ry) * c),
    )


def _inside(pt, quad):
    xs, ys = zip(*quad, strict=True)
    return min(xs) <= pt[0] <= max(xs) and min(ys) <= pt[1] <= max(ys)


def status_of(texts, errors=0):
    """ok: one distinct parcel number; conflict: two or more distinct texts; unknown: one text off-grammar;
    damaged: a symbol was found but failed to decode; none: nothing found."""
    texts = set(texts)
    if len(texts) > 1:
        return "conflict"
    if texts:
        return "ok" if ID.fullmatch(next(iter(texts))) else "unknown"
    return "damaged" if errors else "none"


def decode(rgb, frame_id, camera):
    """Decode one H x W x 3 RGB (or H x W gray) uint8 frame."""
    t = time.perf_counter()
    # zxing reads 3-channel arrays as BGR; MuJoCo gives RGB, so convert to ITU-R 601 luma once here.
    gray = Image.fromarray(np.ascontiguousarray(rgb)).convert("L")
    codes, errors = [], []
    for img, formats, back in _passes(gray):  # QR is rotation invariant, so the diagonal pass reads Code128 only
        for b in zxingcpp.read_barcodes(img, formats=formats, return_errors=True):
            item = {"format": b.format.name, "corners": _corners(b.position, back), "pass": "diag" if back else "0"}
            if not b.valid:
                errors.append({**item, "error": str(b.error)})
            elif all((c["text"], c["format"]) != (b.text, item["format"]) for c in codes):
                codes.append({"text": b.text, **item})
    # drop failed detections that sit on a symbol another pass did read
    errors = [e for e in errors if not any(_inside(np.mean(e["corners"], 0), c["corners"]) for c in codes)]
    texts = [c["text"] for c in codes]
    return {
        "frame_id": frame_id,
        "camera": camera,
        "status": status_of(texts, len(errors)),
        "texts": sorted(set(texts)),
        "codes": codes,
        "errors": errors,
        "ms": round((time.perf_counter() - t) * 1e3, 2),
    }


def merge(reads):
    """Combine the reads of one parcel across frames/faces. A different number on any face is a conflict."""
    texts = {t for r in reads for t in r["texts"]}
    errors = sum(len(r["errors"]) for r in reads)
    return {
        "status": status_of(texts, errors),
        "texts": sorted(texts),
        "errors": errors,
        "frames": [r["frame_id"] for r in reads],
    }
