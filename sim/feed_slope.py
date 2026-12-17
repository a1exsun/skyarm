"""K06 short B entry. Public sensors only, SI units."""

import math

import numpy as np

from sim import feed_dock as dock
from sim import feed_pair as pair
from sim import feed_tail as tail

# surface speed, easement length, chord pitch
CASES = {"reference": (0.15, 0.8, 0.1), "slow": (0.075, 0.8, 0.1), "ease": (0.15, 1.2, 0.1), "fine": (0.15, 0.8, 0.05)}
START = 500
LIMIT = 10000
STOP = 250
HOLD = 1000


def height(case, x):
    _, ease, _ = CASES[case]
    if ease == tail.EASE:
        return tail.profile("B", x)[0]
    if not 0.11 <= x <= tail.DOCK:
        raise ValueError("outside deck")
    s = min(tail.RUN, max(0.0, x - tail.START))
    m = tail.level("B") / (tail.RUN - ease)
    if s < ease:
        return m * s**2 / (2 * ease)
    if s > tail.RUN - ease:
        return tail.level("B") - m * (tail.RUN - s) ** 2 / (2 * ease)
    return m * (s - ease / 2)


def spans(case):
    _, ease, pitch = CASES[case]
    if (ease, pitch) == (0.8, 0.1):
        yield from dock.spans("B")
        return
    n = round(ease / pitch)
    edges = [round(start + i * pitch, 8) for start in (tail.START, tail.START + tail.RUN - ease) for i in range(n + 1)]
    edges.append(tail.DOCK)
    for a, b in zip(edges[:-1], edges[1:], strict=True):
        h, j = height(case, a), height(case, b)
        yield (a + b) / 2, (h + j) / 2, math.hypot(b - a, j - h), math.atan2(j - h, b - a)


def curtain(ranges):
    hits = dock.occupied(ranges)
    if hits[[0, 2, 3, 4]].any() or hits[1, pair.SPLIT :].any():
        raise ValueError("other occupancy")
    line = hits[1, : pair.SPLIT]
    cols = np.flatnonzero(line.any(axis=1))
    if not len(cols) or not line[cols].all() or (np.diff(cols) != 1).any():
        return "lost silhouette", None
    if dock.RACK[cols[-1]] - dock.RACK[cols[0]] > 0.09:
        return "ambiguous", None
    return "", float(dock.RACK[cols].mean())


class Watch:
    def __init__(self, case):
        self.limit = CASES[case][0]
        self.speed = 0.0
        self.step = 0
        self.stable = 0
        self.zero = None
        self.first = None
        self.alarms = []
        self.done = False

    def update(self, k, enc, ranges):
        if self.done or k != self.step or (ranges is not None) != (k % 10 == 0):
            raise ValueError("clock")
        self.done = True
        if enc.shape != (55,) or not np.isfinite(enc).all() or (enc[30:] < 0).any():
            raise ValueError("invalid sensors")
        dock.parked(enc[:30])
        if abs(enc[0]) > 0.001 or abs(enc[1]) > 0.002:
            raise ValueError("unlocked")
        load = enc[35]
        if enc[30:].reshape(5, 5)[[0, 2, 3, 4]].max() > pair.EMPTY or enc[36:40].max() > pair.EMPTY:
            raise ValueError("unexpected load")
        self.stable = self.stable + 1 if load >= pair.LOAD else 0
        if k == START - 1 and self.stable < 125:
            raise ValueError("unsettled")
        alarms = []
        if k >= START and load < 0.10:
            alarms.append("low deck load")
        center = None
        if ranges is not None:
            reason, center = curtain(ranges)
            if reason:
                alarms.append(reason)
        if alarms:
            self.alarms.append([k, alarms])
            if self.first is None:
                self.first = [k, alarms[0]]
        if self.zero is None and (alarms or (center is not None and center >= 2.0725) or k >= LIMIT - STOP - HOLD - 1):
            if not alarms and k >= LIMIT - STOP - HOLD - 1:
                self.first = [k, "timeout"]
            self.zero = k + STOP
            self.initial = self.speed
        self.step += 1
        if self.zero is None:
            self.speed = self.limit * dock.ramp((self.step - START) / 250)
        else:
            self.speed = self.initial * dock.ramp((self.zero - self.step) / STOP)
        self.done = self.zero is not None and k >= self.zero + HOLD
