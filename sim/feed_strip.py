"""Offline fixed support matrix. No scene or controller access."""

import numpy as np

LANES = "ABCDQ"
CASES = tuple((s, 0.05) for s in ("", *LANES, "AB", "BC", "CD", "DQ")) + (("C", 0.50), ("C", 1.10))
WEIGHT = 0.18 * 9.81


def expected(case):
    if case not in CASES:
        raise ValueError("unregistered probe")
    loaded, x = case
    mask = np.zeros((5, 5), bool)
    for lane in loaded:
        mask[LANES.index(lane), 2:] = (x < 0.1, x < 0.86, True)
    return mask


def assess(case, values):
    mask = expected(case)
    if values.shape != (500, 5, 5) or not np.isfinite(values).all() or (values < 0).any():
        raise ValueError("invalid channels")
    false_load = (values > 0.01) & ~mask
    mismatch = (abs(values[-250:] - WEIGHT) > 0.05) & mask
    return dict(
        clean=not (false_load.any() or mismatch.any()),
        first_stray=np.argwhere(false_load)[:1].tolist(),
        first_mismatch=(np.argwhere(mismatch)[:1] + [250, 0, 0]).tolist(),
    )


def projected(point, normal, centers, half):
    """Nonnegative half-ray through axis-aligned fixed site boxes, including parallel rays."""
    if not all(np.isfinite(v).all() for v in (point, normal, centers, half)) or not np.any(normal) or (half <= 0).any():
        raise ValueError("ray")
    parallel = normal == 0
    direction = np.where(parallel, 1, normal)
    a = (centers - half - point) / direction
    b = (centers + half - point) / direction
    inside = np.all(~parallel | (abs(point - centers) <= half), axis=-1)
    near = np.where(parallel, -np.inf, np.minimum(a, b)).max(axis=-1)
    far = np.where(parallel, np.inf, np.maximum(a, b)).min(axis=-1)
    return inside & (far >= np.maximum(near, 0))
