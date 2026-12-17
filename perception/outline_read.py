"""P03 public trigger and recognition. No fixture or evaluator dependencies."""

import numpy as np

from perception import decoder, feed_read, paper_outline


def aim(frame, receipt, step):
    request = feed_read.locate(frame, receipt, step)
    if not request["lens"]:
        return request
    pose = request["pose"]
    if abs(pose["x"]) > 0.020 or abs(pose["y"]) > 0.290:
        return request | dict(lens=None, reasons=["outside_domain"])
    axis, _ = paper_outline.choose(pose, 800)
    return request | dict(lens=f"offset_{paper_outline.AXES.index(axis)}")


def scan(request, frame):
    wide = request["wide"]
    h = len(frame["depth"])
    if h not in (800, 1000) or request["reasons"] or not request["lens"]:
        raise ValueError("no calibrated request")
    axis, _ = paper_outline.choose(request["pose"], 800)
    rgb = frame["rgb"]
    if (
        request["lens"] != f"offset_{paper_outline.AXES.index(axis)}"
        or frame["camera"] != request["lens"]
        or frame["shot"] != wide["shot"] + (1 if h == 800 else 2)
        or not abs(frame["t"] - (wide["geometry_step"] + 1) * 0.002) < 1e-8
        or not abs(frame["focal"] - h / 2 / np.tan(np.radians(5.75))) < 1e-6
        or type(rgb) is not np.ndarray
        or rgb.dtype != np.uint8
        or rgb.shape != (h, h * 8 // 5, 3)
    ):
        raise ValueError("unpaired narrow frame")
    read = decoder.decode(rgb, 0, "top")
    result = paper_outline.inspect(request["pose"], axis, frame["depth"], read, wide["read"]["texts"])
    full = "outline" in result and not {"unknown_edge", "interior_gap"}.intersection(result["reasons"])
    return result | dict(read=read, full=full)
