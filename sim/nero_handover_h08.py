"""H08 offline SI diagnostics and a fixed schedule. No state or measurement inputs to planning."""

import numpy as np


def decompose(rates, wrist_center, box_rotation, axis):
    """Local box center and orientation in the wrist frame. Rates are sampled before each step."""
    if rates.shape != (len(wrist_center), 2) or len(rates) == 0:
        raise ValueError("two signed rail rates required")
    if wrist_center.shape != (len(rates), 3) or box_rotation.shape != (len(rates), 3, 3):
        raise ValueError("unaligned wrist measurements")
    if not all(np.isfinite(x).all() for x in (rates, wrist_center, box_rotation, axis)):
        raise ValueError("invalid measurements")
    if not np.isclose(np.linalg.norm(axis), 1):
        raise ValueError("invalid closing axis")
    # Semi-implicit integration: displacement into row i uses row i velocity.
    delta = np.vstack((np.zeros(2), np.cumsum(rates[1:], axis=0) * 0.002))
    gap = delta[:, 0] - delta[:, 1]
    midpoint = delta.mean(axis=1)[:, None] * axis
    wrist = wrist_center - wrist_center[0]
    relative = box_rotation[0].T @ box_rotation
    angle = np.rad2deg(np.arccos(np.clip((relative.trace(axis1=1, axis2=2) - 1) / 2, -1, 1)))
    return gap, midpoint, wrist, wrist - midpoint, angle


def sliding(center, rotation, point, step, pressure):
    """Per-finger box motion at each sampled contact in finger coordinates, local z normal.

    Return loaded step, pressure-weighted mean tangential travel and signed tangent vector.
    A missing next pose cannot supply an increment. Unloaded rows contribute no evidence.
    """
    if center.shape != (len(rotation), 3) or rotation.shape != (len(center), 3, 3):
        raise ValueError("unaligned relative poses")
    if point.shape != (len(step), 3) or pressure.shape != step.shape or step.ndim != 1:
        raise ValueError("unaligned contacts")
    if not all(np.isfinite(x).all() for x in (center, rotation, point, step, pressure)):
        raise ValueError("invalid contact data")
    if step.dtype.kind not in "iu" or np.any(step < 0) or np.any(step >= len(center)) or np.any(pressure < 0):
        raise ValueError("invalid pressure or step")
    keep = (step < len(center) - 1) & (pressure > 0)
    t = step[keep]
    local = np.einsum("nji,nj->ni", rotation[t], point[keep] - center[t])
    next_point = center[t + 1] + np.einsum("nij,nj->ni", rotation[t + 1], local)
    tangent = (next_point - point[keep])[:, :2]
    rows, index = np.unique(t, return_inverse=True)
    weight = pressure[keep] / np.bincount(index, weights=pressure[keep])[index]
    travel = np.bincount(index, weights=weight * np.linalg.norm(tangent, axis=1))
    vector = np.column_stack([np.bincount(index, weights=weight * v) for v in tangent.T])
    return rows, travel, vector


def plan(rows):
    """One H07 contrast. Change only the two 500-tick closing commands."""
    if rows.shape != (17250, 16) or not np.isfinite(rows).all():
        raise ValueError("unexpected H07 schedule")
    result = rows.astype(float, copy=True)
    for start, column in ((3950, 7), (7300, 15)):
        if not np.allclose(rows[[start - 1, start + 499], column], [0.045, 0.021], rtol=0, atol=1e-12):
            raise ValueError("unexpected opening")
        cursor = start
        for count, ramp, initial, final in ((165, 55, 45, 33), (160, 40, 33, 27), (115, 45, 27, 21)):
            # Symmetric cubic velocity ramps sampled at each interval midpoint.
            tick = np.arange(count) + 0.5
            u = np.minimum(1, np.minimum(tick, count - tick) / ramp)
            progress = np.cumsum(u**2 * (3 - 2 * u))
            result[cursor : cursor + count, column] = (initial + (final - initial) * progress / progress[-1]) / 1000
            cursor += count
        result[cursor : start + 500, column] = rows[start + 499, column]
    return result
