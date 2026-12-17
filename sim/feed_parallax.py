"""K07 public beam diagnostics. A label never cancels the stop latch."""

import math

import numpy as np

# speed (m/s), quintic ramp duration (2 ms samples)
PROFILES = {
    "slow": (0.075, 250),
    "reference": (0.15, 250),
    "slow_fast_ramp": (0.075, 125),
    "fast_slow_ramp": (0.15, 500),
}
FAN = np.arange(-100, 101) * 0.00001
INSET = np.array([0.008, 0.018, 0.028, 0.038])


def peak_acceleration(profile):
    speed, steps = PROFILES[profile]
    return 1.875 * speed / (steps * 0.002)


def valid(r):
    return bool(np.isfinite(r).all() and (r > 0).all() and (r <= 0.556).all())


def edge(line):
    """Locate a single partial end column and two complete inward neighbours."""
    if line.shape != (273, 2) or not valid(line):
        raise ValueError("invalid curtain")
    hit = line < 0.554
    cols = np.flatnonzero(hit.any(axis=1))
    partial = np.flatnonzero(hit[:, 0] != hit[:, 1])
    if len(cols) not in (3, 4) or len(partial) != 1 or (np.diff(cols) != 1).any():
        raise ValueError("ambiguous outline")
    c = int(partial[0])
    if c not in (cols[0], cols[-1]) or cols[0] == 0 or cols[-1] >= 271:
        raise ValueError("not isolated")
    inward = 1 if c == cols[0] else -1
    if np.ptp(line[hit]) > 0.0002 or line[hit].min() < 0.025:
        raise ValueError("side discontinuity")
    return c, inward


def origins(line, grid):
    """Rack-local survey points. Directions are +Y and -Z, respectively."""
    c, d = edge(line)
    if grid.shape != (273, 2, 3) or not np.isfinite(grid).all():
        raise ValueError("invalid calibration")
    side = np.repeat(grid[c][None, :, :], len(FAN), axis=0)
    side[:, :, 0] += FAN[:, None]
    roof = np.empty((4, 2, 3))
    roof[:, :, 0] = grid[c, 0, 0] + d * INSET[:, None]
    roof[:, :, 1] = [-0.608, -0.592]
    roof[:, :, 2] = 0.15
    return side, roof


def classify(line, previous, side, roof):
    """Synchronous observations only. No interpolation over an invalid sample."""
    if previous.shape != (273, 2) or not valid(previous) or side.shape != (201, 2) or roof.shape != (4, 2):
        return "invalid"
    if not valid(side) or not valid(roof):
        return "invalid"
    try:
        c, d = edge(line)
    except ValueError:
        return "ambiguous"
    if not np.all((previous[c] < 0.554) == (d == 1)):
        return "history"
    if not (previous[c + d] < 0.554).all() or (previous[c - d] < 0.554).any():
        return "history"
    hit = side < 0.554
    if not np.array_equal(hit[100], line[c] < 0.554) or np.max(abs(side[100] - line[c])) > 0.00002:
        return "beam disagreement"
    if np.ptp(np.r_[line[line < 0.554], side[hit]]) > 0.0002:
        return "intrusion"
    if not hit[100 + d * 100].all() or hit[100 - d * 100].any() or (np.diff(hit.astype(int), axis=0) * d < 0).any():
        return "multiple edges"
    # A single planar face must explain both independent vertical profiles.
    slope = (roof[-1] - roof[0]) / (d * (INSET[-1] - INSET[0]))
    residual = roof - roof[0] - d * (INSET - INSET[0])[:, None] * slope
    if np.max(abs(residual)) > 0.00001 or np.max(abs(roof[:, 1] - roof[:, 0])) > 0.00002:
        return "top discontinuity"
    shear = d * (int(hit[:, 0].sum()) - int(hit[:, 1].sum())) * 0.00001
    predicted = 0.008 * float(slope.mean())
    if not 0.00004 <= predicted <= 0.00085 or abs(shear - predicted) > 0.00002:
        return "unresolved tilt"
    return "tilt compatible"


class Latch:
    def __init__(self):
        self.first = None
        self.last = -1

    def observe(self, k, load, ranges=None):
        if k != self.last + 1 or not math.isfinite(load) or load < 0:
            reason = "invalid"
        elif load < 0.10:
            reason = "low deck load"
        elif (k % 10 == 0) != (ranges is not None):
            reason = "missing or stale curtain"
        elif ranges is None:
            reason = None
        elif ranges.shape != (5, 444, 2) or not valid(ranges):
            reason = "invalid curtain"
        elif (ranges[[0, 2, 3, 4]] < 0.554).any() or (ranges[1, 273:] < 0.554).any():
            reason = "other occupancy"
        else:
            hit = ranges[1, :273] < 0.554
            cols = np.flatnonzero(hit.any(axis=1))
            reason = None
            if not len(cols) or (np.diff(cols) != 1).any() or not hit[cols].all():
                reason = "lost silhouette"
            elif cols[-1] - cols[0] > 3:
                reason = "ambiguous"
        if self.first is None and reason is not None:
            self.first = (k, reason)
        self.last = k
        return self.first
