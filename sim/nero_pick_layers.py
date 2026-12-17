"""Public first-return observations. A silhouette cannot establish identity."""

import numpy as np

X = np.arange(-3, 4) * 0.008
Y = 0.359
Z = np.append(np.arange(2, 150, 5), 150) * 0.001


def bottom(ranges, center):
    if ranges.shape != (2, len(Z), len(X)) or not np.isfinite(ranges).all():
        return None
    if np.any((ranges != -1) & ((ranges < 0) | (ranges > 2 * Y))):
        return None
    left, right = ranges
    span = 2 * Y - left - right
    mid = (left - right) / 2
    good = (left >= 0) & (right >= 0) & (span >= 0.025) & (span <= 0.105) & (abs(mid - center[1]) <= 0.020)
    rows, cols = np.nonzero(good[:, :-2] & good[:, 1:-1] & good[:, 2:])
    if not rows.size:
        return None
    i = rows[0]
    j = cols[rows == i] + 1
    if np.any(np.diff(j) > 1):
        return None
    return [float(X[j].mean()), float(np.median(mid[i, j])), float(Z[i])]


class Watch:
    def __init__(self, center, width):
        self.center = center
        self.width = width
        self.events = {}
        self.rest = []
        self.high = None
        self.last = None
        self.empty = None
        self.back = None
        self.opened = False
        self.latch = None
        self.retired = False

    def sample(self, k, phase, speed, status, curtain, ranges, gap):
        point = bottom(ranges, self.center)

        def flag(reason):
            self.events.setdefault(reason, dict(step=k, delivery=k + 1, point=point))

        if self.last is not None and k != self.last + 5:
            flag("clock")
        self.last = k
        if speed != 0:
            flag("moving")
        if self.latch is not None and self.latch["status"] != status:
            flag("latch_changed")
        if status != "stopped":
            if self.latch is None:
                self.latch = dict(step=k, status=status)
                if phase != "raise" or status not in ("lost", "unstable", "jump"):
                    flag("arrival")
        if (
            curtain.shape != (2, 231)
            or not np.isfinite(curtain).all()
            or np.any((curtain != -1) & ((curtain < 0) | (curtain > 2 * Y)))
            or np.any((curtain[0] >= 0) != (curtain[1] >= 0))
        ):
            flag("invalid_curtain")
        elif np.all(curtain == -1):
            if self.empty is None:
                self.empty = k
                if phase != "raise" or not self.latch or k - self.latch["step"] > 5:
                    flag("unexpected_loss")
            elif self.back is not None:
                flag("second_loss")
        elif self.empty is not None and self.back is None:
            self.back = k
            if phase != "lower":
                flag("early_return")
        if phase == "release" and gap >= self.width + 0.005:
            self.opened = True
        if phase == "retreat" and self.opened:
            self.retired = True
        if point is None:
            flag("unseen")
            return None
        if phase in ("hold", "observe"):
            if self.high is None:
                self.high = point[2]
                if self.high < 0.022:
                    flag("low")
            if self.high - point[2] >= 0.015 - 1e-9:
                flag("drop")
        if phase == "rest":
            self.rest.append(point)
        return point

    def review(self, centers):
        return bool(
            not self.events
            and self.empty is not None
            and self.back is not None
            and self.retired
            and self.high is not None
            and len(self.rest) >= 16
            and np.max(np.array(self.rest)[:, 2]) <= 0.007
            and np.ptp(self.rest, axis=0).max() <= 0.005 + 1e-9
            and len(centers) == 1
            and np.linalg.norm(np.subtract(self.rest[-1][:2], centers[0])) <= 0.010
        )
