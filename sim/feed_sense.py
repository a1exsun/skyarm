"""Fixed opposed photoelectric range curtains. All units SI, samples every 10 ms."""

import numpy as np

X = np.arange(-110, 51) * 0.005
Y = 0.359
Z = 0.005
PERIOD = 0.01
MOVING = ("waiting", "tracking")


class StopGate:
    """One arrival per latch. No classifications or plant handles."""

    def __init__(self):
        self.status = "waiting"
        self.ticks = 0
        self.previous = None
        self.count = 0

    def update(self, distances):
        if self.status in MOVING:
            self.ticks += 1
            self.status = self._observe(distances) if self.ticks <= 600 else "timeout"
        return self.status

    def _observe(self, distances):
        d = np.asarray(distances, dtype=float)
        if d.shape != (2, len(X)) or not np.isfinite(d).all() or ((d != -1) & ((d < 0) | (d > 2 * Y))).any():
            return "invalid"
        seen = d >= 0
        if (seen[0] != seen[1]).any():
            return "occluded"
        hit = np.flatnonzero(seen[0])
        if not len(hit):
            return "lost" if self.previous is not None else "waiting"
        # Only the downstream component may trigger. Demand a resolved empty gap.
        cuts = np.flatnonzero(np.diff(hit) > 1)
        if len(cuts):
            j = cuts[-1]
            if hit[j + 1] - hit[j] < 4:
                return "ambiguous"
            hit = hit[j + 1 :]
        a, b = hit[0], hit[-1]
        if b == len(X) - 1:
            return "overrun"
        if a == 0 or len(hit) < 5:
            if self.previous is not None:
                return "lost"
            return "waiting" if X[b] < -0.03 else "ambiguous"
        width = 2 * Y - d[:, hit].sum(axis=0)
        if width.min() < -1e-6 or width.max() > 0.501 or width.max() < 0.012 or X[b] - X[a] > 0.5:
            return "ambiguous"
        # Opposed first returns of a convex footprint have convex distance profiles.
        # A deep inward notch can indicate touching pieces or occlusion.
        for side in d[:, hit]:
            if (side - np.maximum(np.minimum.accumulate(side), np.minimum.accumulate(side[::-1])[::-1]) > 0.01).any():
                return "ambiguous"
        center = (X[a] + X[b]) / 2
        if self.previous is None:
            if center > -0.03:
                return "untracked"
        elif not -0.006 <= center - self.previous <= 0.012:
            return "jump"
        self.previous = center
        self.count += 1
        if center >= -0.005:
            return "stopped" if self.count >= 3 else "untracked"
        return "tracking"
